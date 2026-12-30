from opendbc.car import get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mg.carcontroller import CarController
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.values import CAR, NON_EV_CAR, MgFlags, MgSafetyFlags

# Front radar diagnostic request. HS fingerprint response is 0x73C. Bus 0 is the ADAS CAN at the harness.
RADAR_ADDR = 0x734


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mg"
    ret.dashcamOnly = candidate not in NON_EV_CAR

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mg)]
    if candidate in NON_EV_CAR:
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.NON_EV.value
    # MG HS PHEV or 1.5 ICE: only the PHEV has the HCU, whose brake switch frame (0xAF) the ICE doesn't send
    if candidate == CAR.MG_HS and 0xaf in fingerprint[0]:
      ret.flags |= MgFlags.PHEV.value
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.PHEV.value

    ret.steerActuatorDelay = 0.3
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.radarUnavailable = True
    # Experimental: MG HS only. Default off, so stock ACC and stock AEB stay in place.
    ret.alphaLongitudinalAvailable = candidate == CAR.MG_HS
    ret.openpilotLongitudinalControl = bool(alpha_long) and ret.alphaLongitudinalAvailable
    if ret.openpilotLongitudinalControl:
      # Stock ACC is gone with the radar, so SET/RES engage openpilot and it can resume from a stop.
      ret.pcmCruise = False
      ret.autoResumeSng = True
      ret.minEnableSpeed = -1.
      ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.LONG.value

    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    if CP.carFingerprint == CAR.MG_HS and CP.openpilotLongitudinalControl:
      # Same communication-control payload as Honda Bosch / Hyundai. Not yet confirmed on this radar.
      # WARNING: this disables stock AEB.
      if communication_control is None:
        communication_control = b"\x28\x83\x01"
      if not disable_ecu(can_recv, can_send, bus=0, addr=RADAR_ADDR, com_cont_req=communication_control):
        carlog.error("MG HS radar disable failed; not starting openpilot longitudinal")
        raise RuntimeError("MG HS radar UDS disable failed")

  def update(self, can_packets):
    # 0x16C is not in the MG DBC. Route 165 kept receiving the stock frame on bus 0
    # after radar silence, and transmitting another 0x16C drove the bus off.
    if self.CP.carFingerprint == CAR.MG_HS and self.CP.openpilotLongitudinalControl:
      for nanos, frames in can_packets:
        for address, _dat, src in frames:
          if address == 0x16C and src == 0:
            self.CS.stock_power_nanos = nanos
    return super().update(can_packets)
