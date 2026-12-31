import copy

from opendbc.can.parser import CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mg.values import CAR, DBC, NON_EV_CAR, MgFlags
from opendbc.car.common.conversions import Conversions as CV

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# MG HS cruise switches in GW_HSC2_FrP04, one bit each
CRUISE_BUTTONS = {
  "CCSwStsSetSwA_h2HSC2": ButtonType.setCruise,
  "CCSwStsRsmSwA_h2HSC2": ButtonType.resumeCruise,
  "CCSwStsCanclSwA_h2HSC2": ButtonType.cancel,
  "CCSwStsSpdIncSwA_h2HSC2": ButtonType.accelCruise,
  "CCSwStsSpdDecSwA_h2HSC2": ButtonType.decelCruise,
  "CCSwStsDistIncSwA_h2HSC2": ButtonType.gapAdjustCruise,
  "CCSwStsDistDecSwA_h2HSC2": ButtonType.gapAdjustCruise,
}

GEAR_MAP = {
  0: GearShifter.unknown,
  15: GearShifter.park,
  14: GearShifter.reverse,
  13: GearShifter.neutral,
  **{i: GearShifter.drive for i in range(1, 9)},
}

# TrShftLvrPos_h1HSC2 (shift lever position), used by ICE/PHEV
GEAR_MAP_NON_EV = {
  1: GearShifter.park,
  2: GearShifter.reverse,
  3: GearShifter.neutral,
  **{i: GearShifter.drive for i in range(4, 12)},
}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.cruise_buttons_msg = None
    self.cruise_buttons = dict.fromkeys(CRUISE_BUTTONS, 0)
    self.acc_go_notifier = False
    self.lka_sys_status = 0
    self.eps_ctrl_sts = 0
    self.acc_state = 0
    self.stock_distance_level = 0
    # Bus-0 0x16C receive time. 0 means the stock power frame has not been seen.
    self.stock_power_nanos = 0
    # Set when startup silence saw 0x16C stop before the control loop began.
    self.stock_power_cleared = False
    self.fvcm_hud_raw = None
    self.fvcm_hud_updated_nanos = 0
    self.fvcm_hud_raws: list[tuple[bytes, int]] = []

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()
    non_ev = self.CP.carFingerprint in NON_EV_CAR

    # Vehicle speed
    ret.vEgoRaw = cp.vl["SCS_HSC2_FrP19"]["VehSpdAvgHSC2"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    if non_ev:
      ret.standstill = ret.vEgoRaw < 0.01
    else:
      ret.standstill = cp.vl["SCS_HSC2_FrP24"]["VehSdslStsHSC2"] == 1

    # Gas pedal
    if non_ev:
      ret.gasPressed = cp.vl["Tester_HSC2_ECM_FrP00"]["AccelActuPosHSC2"] > 0
    else:
      ret.gasPressed = cp.vl["GW_HSC2_HCU_FrP00"]["EPTAccelActuPosHSC2"] > 0

    # Brake pedal
    if non_ev:
      # driver applied brake pressure, 75 kPa per bit; keep in sync with safety (raw > 1)
      ret.brakePressed = cp.vl["SCS_HSC2_FrP09"]["BrkPdlDrvrAppdPrsHSC2"] > 100
      if self.CP.flags & MgFlags.PHEV:
        # or the brake switch: a light touch (75 kPa) closes it and cancels the stock ACC (HS route 26, three times),
        # which the pressure alone missed. Only on the PHEV's HCU frame, the MG HS 1.5 ICE doesn't send it
        ret.brakePressed = ret.brakePressed or cp.vl["GW_HSC2_HCU_FrP00"]["EPTBrkPdlDscrtInptStsHSC2"] == 1
    else:
      ret.brakePressed = cp.vl["EHBS_HSC2_FrP00"]["BrkPdlAppdHSC2"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["SAS_HSC2_FrP00"]["StrgWhlAngHSC2"]
    ret.steeringRateDeg = cp.vl["SAS_HSC2_FrP00"]["StrgWhlAngGrdHSC2"]
    ret.steeringTorque = cp.vl["EPS_HSC2_FrP03"]["DrvrStrgDlvrdToqHSC2"]
    ret.steeringTorqueEps = cp.vl["EPS_HSC2_FrP03"]["ChLKARespToqHSC2"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 1.0, 5)

    ret.steerFaultTemporary = cp_cam.vl["FVCM_HSC2_FrP02"]["LDWSysFltStsHSC2"] != 0
    if non_ev:
      hud_state = cp_cam.message_states[0x167]
      self.fvcm_hud_raw = hud_state.raw
      self.fvcm_hud_updated_nanos = hud_state.raw_updated_nanos
      self.fvcm_hud_raws = list(hud_state.raws)
      # EPS LKA control status: 0 idle, 1 following the torque request, 4 locked out after the driver steers against
      # the request (MG HS ~3.4 Nm, MG ZS from ~0.7-2.5 Nm): no torque until the request is dropped and sent again,
      # which carcontroller does (EPS_LOCKOUT), so it isn't a fault; 3 latched fault: seen after requesting over
      # 3 Nm, the EPS ignored all requests until the end of the drive
      ret.steerFaultPermanent = cp.vl["EPS_HSC2_FrP03"]["ChLKACtrlStsHSC2"] == 3
      self.eps_ctrl_sts = int(cp.vl["EPS_HSC2_FrP03"]["ChLKACtrlStsHSC2"])

    # Cruise state. Preserve only the driver's last factory gap selection across radar handover.
    # Bus 0 excludes our TX echoes. A missing frame is not a new selection.
    if non_ev and self.CP.openpilotLongitudinalControl:
      levels = cp.vl_all["RADAR_HSC2_FrP02"]["ACCDrvrSeldTrgtDistLvl_RadarHSC2"]
      for (data, _), level in zip(cp.message_states[0x246].raws, levels, strict=True):
        if len(data) == 8 and 0 <= level <= 5:  # 0 = no gap set, 6 and 7 reserved
          self.stock_distance_level = int(level)
      acc_state = 0
      self.acc_state = 0
    else:
      acc_state = cp.vl["RADAR_HSC2_FrP00"]["ACCSysSts_RadarHSC2"]
      self.acc_state = int(acc_state)
      ret.cruiseState.speed = cp.vl["RADAR_HSC2_FrP02"]["ACCDrvrSelTrgtSpd_RadarHSC2"] * CV.KPH_TO_MS
    if non_ev and self.CP.openpilotLongitudinalControl:
      # Radar is silenced, so its ACC state is not the cruise state. The gateway On bit is the
      # main switch seen with the stock ACC. pcmCruise is false, so enabled stays false and
      # SET/RES engage openpilot through buttonEnable.
      self.cruise_buttons_msg = copy.copy(cp.vl["GW_HSC2_FrP04"])
      ret.cruiseState.available = self.cruise_buttons_msg["CCSwStsOnSwA_h2HSC2"] == 1
      ret.cruiseState.enabled = False
      # longcontrol stays in stopping while cruise standstill is true, even after
      # the lead leaves and shouldStop clears. Route 156 held -2.0 m/s^2 with
      # resume set until the driver pressed the accelerator. This car auto-resumes,
      # so leave cruise standstill false and let shouldStop hold the stop.
      ret.cruiseState.standstill = False
      # vCruise is written by card after this update, and cruiseState.speed is m/s.
      # card fills the openpilot set speed once vCruise is known.
      ret.cruiseState.speed = 0.0
      self.acc_go_notifier = False
      prev_cruise_buttons = self.cruise_buttons
      self.cruise_buttons = {sig: int(self.cruise_buttons_msg[sig]) for sig in CRUISE_BUTTONS}
      ret.buttonEvents = [ev for sig, btn in CRUISE_BUTTONS.items()
                          for ev in create_button_events(self.cruise_buttons[sig], prev_cruise_buttons[sig], {1: btn})]
      ret.accFaulted = cp_cam.vl["FVCM_HSC2_FrP02"]["TJAICASysFltStsHSC2"] != 0
      self.lka_sys_status = int(cp_cam.vl["FVCM_HSC2_FrP03"]["LKASysStsHSC2"])
      ret.stockFcw = False
      ret.stockAeb = False
      ret.stockRadarValid = False
    elif non_ev:
      # MG HS (ZS-family ADAS): as in the original hs branch
      # stopping behind a lead goes Active -> 5 (Standstill Active) -> 6 (Standstill Wait, ~3 s later);
      # stay engaged there so openpilot can resume (keep in sync with safety)
      ret.cruiseState.enabled = acc_state in (2, 3, 5, 6)  # Active, Override, Standstill Active/Wait
      ret.cruiseState.available = acc_state != 0  # Off, otherwise Standby (1) or engaged
      ret.cruiseState.standstill = acc_state == 6  # Standstill Wait: needs RES or gas to go
      # the radar's own "lead has left, press RES to go" prompt
      self.acc_go_notifier = cp.vl["RADAR_HSC2_FrP02"]["ACCGoNotfr_RadarHSC2"] == 1
      self.cruise_buttons_msg = copy.copy(cp.vl["GW_HSC2_FrP04"])

      # CCSwStsOnSwA_h2HSC2 is not a button but the ACC main state: it went to 0 together with ACC state 0 (Off)
      # when ACC was switched off with Cancel, and back to 1 with RES, so available above already follows it
      prev_cruise_buttons = self.cruise_buttons
      self.cruise_buttons = {sig: int(self.cruise_buttons_msg[sig]) for sig in CRUISE_BUTTONS}
      ret.buttonEvents = [ev for sig, btn in CRUISE_BUTTONS.items()
                          for ev in create_button_events(self.cruise_buttons[sig], prev_cruise_buttons[sig], {1: btn})]
      ret.accFaulted = cp_cam.vl["FVCM_HSC2_FrP02"]["TJAICASysFltStsHSC2"] != 0
      # the stock camera's own LKA status, from its steering frame that openpilot blocks (0 until received)
      self.lka_sys_status = int(cp_cam.vl["FVCM_HSC2_FrP03"]["LKASysStsHSC2"])
    else:
      ret.cruiseState.enabled = acc_state in (2, 3)  # Active, Override
      ret.cruiseState.available = acc_state != 0
      ret.cruiseState.standstill = False
      ret.accFaulted = cp.vl["RADAR_HSC2_FrP00"]["ACCSysFltSts_SCSHSC2"] != 0

    # Gear
    if non_ev:
      ret.gearShifter = GEAR_MAP_NON_EV.get(int(cp.vl["GW_HSC2_ECM_FrP04"]["TrShftLvrPos_h1HSC2"]), GearShifter.unknown)
    else:
      ret.gearShifter = GEAR_MAP.get(int(cp.vl["GW_HSC2_ECM_FrP04"]["TrEstdGearHSC2"]), GearShifter.unknown)

    # Doors: on the MG HS each door was opened and closed while parked, and each of these signals followed it
    ret.doorOpen = any([cp.vl["GW_HSC2_BCM_FrP04"]["DrvrDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["FrtPsngDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["RLDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["RRDoorOpenStsHSC2"]])

    # Blinkers
    left_stalk = cp.vl["GW_HSC2_BCM_FrP04"]["DircnIndLampSwStsHSC2"] == 1
    right_stalk = cp.vl["GW_HSC2_BCM_FrP04"]["DircnIndLampSwStsHSC2"] == 2
    if non_ev:
      # a short "comfort" tap only shows on the stalk switch for a moment: hold it 1 s (100 frames)
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(100, left_stalk, right_stalk)
    else:
      ret.leftBlinker, ret.rightBlinker = left_stalk, right_stalk

    # Seatbelt
    ret.seatbeltUnlatched = cp.vl["GW_HSC2_SDM_FrP00"]["DrvrSbltAtcHSC2"] != 1

    if non_ev:
      # Blindspot (RDA_HSC1_P02, only in the mg_hs DBC)
      ret.leftBlindspot = cp.vl["RDA_HSC1_P02"]["LBSDAndLCAWrnng_HS"] > 0
      ret.rightBlindspot = cp.vl["RDA_HSC1_P02"]["RBSDAndLCAWrnng_HS"] > 0

      if self.CP.openpilotLongitudinalControl:
        # Radar frames are ours or absent. Do not treat a stale stock AEB/FCW sample as a live warning.
        ret.stockFcw = False
        ret.stockAeb = False
        ret.stockRadarValid = False
        ret.stockRadarLead = False
        ret.stockAccelRequest = float('nan')
      else:
        # Stock FCW / AEB. Seen while driving: AEB, pedestrian AEB and FCW display on (2), FCW sensitivity level 2,
        # AEBMsgReq 1 ("unable to active AEB") for <1 s at ~48 km/h; 1/4/5 are only status messages, not AEB braking.
        # In the car settings menu, FCW sensitivity 1/2/3 shows in FCWSnstvtLvl and turning AEB off sets
        # AEBPedtrnDspCmd to 1; neither changes the warning or braking signals below
        ret.stockFcw = cp.vl["RADAR_HSC2_FrP02"]["FCWrnngSts_RadarHSC2"] != 0  # warning level 1-3
        ret.stockAeb = bool(cp.vl["RADAR_HSC2_FrP02"]["AEBMsgReqHSC2"] == 2 or  # radar: AEB active
                            cp.vl["SCS_HSC2_FrP24"]["ChAEBDclReqRespHSC2"] == 1)  # ABS: AEB decel request honored

        # fork: the stock radar's lead and the ACC's acceleration request, for openpilot's warning when the radar misses
        # a lead the camera sees. The lead flag followed openpilot's lead on both cars (HS route 23: 146 of 152 samples,
        # ZS routes 06/08: 347 of 357). The request matched the HS's acceleration; on the ZS 0x242 is all zeros and no
        # bus 0 signal follows the car's acceleration (the radar likely talks to the ABS on a bus the harness can't
        # see), so it is NaN there and openpilot uses the measured acceleration instead
        ret.stockRadarValid = True
        ret.stockRadarLead = cp.vl["RADAR_HSC2_FrP02"]["ACCObjDet_RadarHSC2"] == 1
        if self.CP.carFingerprint == CAR.MG_HS:
          ret.stockAccelRequest = float(cp.vl["RADAR_HSC2_FrP00"]["ACCAccReqValHSC2"])
        else:
          ret.stockAccelRequest = float('nan')

    return ret

  def update_button_enable(self, buttonEvents):
    # MG HS engages the stock ACC with SET or RES, not with the speed switches
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        if b.type in (ButtonType.setCruise, ButtonType.resumeCruise) and not b.pressed:
          return True
      return False
    return super().update_button_enable(buttonEvents)

  @staticmethod
  def get_can_parsers(CP):
    # the stock camera's HUD frame is read for faults and to replace the HUD; the steering frame is only for the LKA lamp
    cam_messages = [("FVCM_HSC2_FrP02", 0), ("FVCM_HSC2_FrP03", float('nan'))] if CP.carFingerprint in NON_EV_CAR else []
    # Only listen for the original HUD before handover. It must never become a required message.
    pt_messages = [("RADAR_HSC2_FrP02", float('nan'))] if CP.carFingerprint in NON_EV_CAR and CP.openpilotLongitudinalControl else []
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
    }
