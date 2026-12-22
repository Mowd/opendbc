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
