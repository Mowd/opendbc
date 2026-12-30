from opendbc.car.crc import CRC8J1850


def calc_checksum(values):
  lka_req_toq = values['LKAReqToqHSC2'] + 0x400
  lka_req_toq_sts = values['LKAReqToqStsHSC2']
  lka_req_toq_v = values['LKAReqToqVHSC2']
  lka_alv_rc = values['LKAAlvRCHSC2']

  combined = ((lka_req_toq << 1) | (lka_req_toq_sts << 12) | lka_req_toq_v) & 0x3FFF
  with_counter = (combined + lka_alv_rc) & 0x3FFF
  checksum = ((~with_counter) + 1) & 0x3FFF

  return checksum


def create_lka_steering(packer, counter, apply_torque, active, lka_status=0):
  # lka_status (LKASysStsHSC2): 0 Off, 1 Standby, 2 Active, 3 Override. Not in the checksum. The gateway shows it
  # as the dashboard LKA lamp: sending 0 turned the lamp off while the stock camera sends 1 (Standby)
  values = {
    "LKAReqToqHSC2": apply_torque,
    "LKAReqToqVHSC2": 0,
    "LKAAlvRCHSC2": counter,
    "LDWLKAVbnLvlReqHSC2": 0,  # TODO: vibration level?
    "LKASysStsHSC2": lka_status,
    "LKAReqToqStsHSC2": active,
    "LKASysFltStsHSC2": 0,
    "LKADrvrTkovReqHSC2": 0,
    "LKAReqToqPVHSC2": 0
  }

  values["LKAReqToqPVHSC2"] = calc_checksum(values)
  return packer.make_can_msg("FVCM_HSC2_FrP03", 0, values)


def create_cruise_buttons(packer, buttons_msg, counter, button):
  # MG HS: copy of the gateway's cruise switch frame (GW_HSC2_FrP04) with only one switch pressed
  values = {s: buttons_msg[s] for s in ("CCSwStsSwDataIntgty_h2HSC2", "CCSwStsOnSwA_h2HSC2")}
  values.update({
    button: 1,
    "CCSwStsAlvRC_h2HSC2": counter,
    "CCSwStsPV_h2HSC2": 0,
  })
  # PV: all 7 bytes sum to 0 (mod 256), checked against captured frames
  dat = packer.make_can_msg("GW_HSC2_FrP04", 0, values)[1]
  values["CCSwStsPV_h2HSC2"] = -sum(dat) & 0xFF
  return packer.make_can_msg("GW_HSC2_FrP04", 0, values)


def create_lkas_hud(stock_dat: bytes, force_hands_off: bool = True):
  # FVCM_HSC2_FrP02: optionally force HandOffStrgWhlDetnStaHSC2 to 1.
  # Preserve every other bit, including signals not named in the DBC.
  dat = bytearray(stock_dat)
  if force_hands_off:
    dat[5] = (dat[5] & 0xE7) | 0x08
  return 0x167, bytes(dat), 0


def create_acc_command(packer, accel, acc_state, long_active, standstill, go_req=False):
  # RADAR_HSC2_FrP00 (0x242). Scale and flags follow HS route 140:
  # Positive accel used ACCAccReqSts 0. Braking used ACCAccReqSts 1. Route 154 sent sts 1
  # with positive accel, and the car decelerated while openpilot asked to speed up.
  # Tolerance stayed 3.175 on every stock frame. Standstill held -2.0 m/s^2 with ACCSdslReq 1.
  # ACCMinBrkReqSts and ACCReqBrkPrfrd stayed 1, ChACCShtdwnMd stayed 3.
  requesting = long_active or standstill
  accel_cmd = accel if requesting else 0.0
  values = {
    "ACCAccReqValHSC2": accel_cmd,
    "ACCMinBrkReqStsHSC2": 1,
    "ACCReqBrkPrfrdHSC2": 1,
    "ACCAccReqStsHSC2": 1 if requesting and accel_cmd < 0.0 else 0,
    "ACCGoReqHSC2": 1 if go_req else 0,
    "ACCSysFltSts_SCSHSC2": 0,
    "ACCSysSts_RadarHSC2": acc_state,
    "ChACCShtdwnMdHSC2": 3,
    "ACCAccReqValTolMaxHSC2": 3.175,
    "ACCAccReqValTolMinHSC2": 3.175,
    "ACCSdslReq_RadarHSC2": 1 if standstill else 0,
  }
  addr, dat, bus = packer.make_can_msg("RADAR_HSC2_FrP00", 0, values)
  # Route 140, all 87055 frames: byte 4 is 0xFF, and byte 3 keeps 0x8F set.
  # Those bits are unnamed in the DBC, so the packer sends 0. Route 156 still
  # slowed from 21.5 to 17.4 km/h with no lead while requesting +0.26 and +0.49.
  dat = bytearray(dat)
  dat[3] |= 0x8F
  dat[4] = 0xFF
  dat[7] = mg_checksum(0x242, None, dat)
  return addr, bytes(dat), bus


def create_radar_hud(packer, enabled, set_speed_kph, stock_distance_level=0):
  # RADAR_HSC2_FrP02 (0x246). Route 140 byte 7 was 0xFF on every frame; the DBC names no checksum.
  # AEB is reported off: silencing the radar removes stock AEB.
  values = {
    "ACCDrvrSelTrgtSpd_RadarHSC2": set_speed_kph if enabled else 0.0,
    "ACCObjDet_RadarHSC2": 0,
    "AEBMsgReqHSC2": 5,  # AEB is switched off
    "ACCMsgReqHSC2": 3 if enabled else 0,
    "ACCDetObjDistLvl_RadarHSC2": 0,
    "ACCDrvrSeldTrgtDistLvl_RadarHSC2": stock_distance_level,
    "ACCSysCanclReq_RadarHSC2": 0,
    "RdrCalPrgsReqHSC2": 0,
    "ACCGoNotfr_RadarHSC2": 0,
    "ACCSysFltSts_RadarHSC2": 0,
    "ACCDrvrTkovReqHSC2": 0,
    "FCWSysFltSts_RadarHSC2": 0,
    "FCWSnstvtLvl_RadarHSC2": 0,
    "AEBPedtrnDspCmdHSC2": 1,
    "FCWrnngSts_RadarHSC2": 0,
    "FCWDspCmd_RadarHSC2": 0,
    "AEBDspCmd_RadarHSC2": 1,
  }
  addr, dat, bus = packer.make_can_msg("RADAR_HSC2_FrP02", 0, values)
  dat = bytearray(dat)
  dat[7] = 0xFF
  return addr, bytes(dat), bus


def create_radar_heartbeat(counter):
  # 0x244 is not in mg.dbc. On HS route 140 it matched 0x242/0x246 in rate and buses,
  # CRC-8 J1850, counter in the low nibble of byte 4, and this otherwise constant payload.
  dat = bytearray(bytes.fromhex("7f7f23048c1fff00"))
  dat[4] = 0x80 | (counter & 0x0F)
  dat[7] = mg_checksum(0x244, None, dat)
  return 0x244, bytes(dat), 0


def mg_checksum(address: int, sig, d: bytearray) -> int:
  if address in (0xC9, 0xAF):
    # MG HS ECM gas and HCU frames: byte 7 is the XOR of bytes 0-6
    xor = 0
    for byte in d[:7]:
      xor ^= byte
    return xor

  if address == 0x1EC:
    torque = ((d[0] & 0x7) << 8) | d[1]
    valid = (d[0] >> 3) & 1
    status = (d[6] >> 4) & 0x7
    counter = d[0] >> 4
    return -((torque << 1) + (status << 12) + valid + counter) & 0x7FFF

  crc = 0xFF
  for byte in d[:-1]:
    crc = CRC8J1850[crc ^ byte]
  return crc ^ 0xFF
