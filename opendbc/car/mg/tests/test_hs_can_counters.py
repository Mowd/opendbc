from opendbc.can import CANParser
from opendbc.can.dbc import DBC, SignalType

DBC_NAME = "mg_hs_generated"
HCU = "GW_HSC2_HCU_FrP00"  # 0xAF, 100 Hz
SPEED = "SCS_HSC2_FrP19"  # 0x23C


def hcu_frame(counter: int) -> bytes:
  # the counter is the high nibble of byte 5, byte 7 is the XOR of bytes 0-6 (HS route de, seg 18)
  dat = bytearray(bytes.fromhex("00000019ba000000"))
  dat[5] = counter << 4
  x = 0
  for b in dat[:7]:
    x ^= b
  dat[7] = x
  return bytes(dat)


class TestMgHsCanCounters:
  def test_hcu_counter_not_checked(self):
    sigs = DBC(DBC_NAME).name_to_msg[HCU].sigs
    assert sigs["EPTAccelActuPosAlvRCHSC2"].type != SignalType.COUNTER
    assert sigs["EPTXorHSC2"].type == SignalType.MG_CHECKSUM

  def test_other_counters_still_checked(self):
    assert DBC(DBC_NAME).name_to_msg[SPEED].sigs["VehSpdAvgAlvRCHSC2"].type == SignalType.COUNTER

  def test_gateway_repeats_and_skips_keep_can_valid(self):
    # HS route 3e, seg 1 while starting up: the gateway repeats one value and skips the next, a third of the frames
    counters = [3, 3, 4, 5, 6, 8, 8, 9, 11, 11, 12, 13, 15, 0, 1, 1, 3, 4, 4, 5, 7, 7, 9, 9, 10]
    parser = CANParser(DBC_NAME, [(HCU, 100)], 0)
    t = 0
    for _ in range(4):
      for c in counters:
        t += 10_000_000
        parser.update([(t, [(0xAF, hcu_frame(c), 0)])])
        assert parser.can_valid
    assert parser.message_states[0xAF].counter_fail == 0

  def test_bad_xor_still_rejected(self):
    parser = CANParser(DBC_NAME, [(HCU, 100)], 0)
    dat = bytearray(hcu_frame(1))
    dat[7] ^= 0xFF
    assert 0xAF not in parser.update([(10_000_000, [(0xAF, bytes(dat), 0)])])
