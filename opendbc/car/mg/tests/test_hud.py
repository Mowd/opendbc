import unittest

from opendbc.car.mg.mgcan import create_lkas_hud


class TestLkasHud(unittest.TestCase):
  def test_handoff_state_is_one_and_other_bits_are_preserved(self):
    for value in range(256):
      stock = bytearray(8)
      stock[5] = value
      addr, dat, bus = create_lkas_hud(bytes(stock))

      self.assertEqual(addr, 0x167)
      self.assertEqual(bus, 0)
      self.assertEqual(dat[:5], bytes(stock[:5]))
      self.assertEqual(dat[6:], bytes(stock[6:]))
      self.assertEqual((dat[5] >> 3) & 0x3, 1)
      self.assertEqual(dat[5] & 0xE7, value & 0xE7)


if __name__ == "__main__":
  unittest.main()
