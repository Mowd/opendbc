import unittest
from types import SimpleNamespace

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.mgcan import create_acc_command, create_radar_hud, mg_checksum
from opendbc.car.mg.values import CAR, DBC


def parsers(openpilot_long: bool):
  cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=openpilot_long, flags=0)
  state = CarState(cp)
  return state, state.get_can_parsers(cp)


class TestOpenpilotLongCan(unittest.TestCase):
  def test_silenced_radar_messages_are_not_required(self):
    state, can_parsers = parsers(True)
    state.update(can_parsers)
    addresses = can_parsers[Bus.pt].addresses | can_parsers[Bus.cam].addresses
    self.assertNotIn(0x242, addresses)
    self.assertNotIn(0x246, addresses)

  def test_stock_longitudinal_still_reads_radar(self):
    state, can_parsers = parsers(False)
    state.update(can_parsers)
    self.assertIn(0x242, can_parsers[Bus.pt].addresses)
    self.assertIn(0x246, can_parsers[Bus.pt].addresses)

  def test_openpilot_long_leaves_set_speed_for_card(self):
    state, can_parsers = parsers(True)
    cs = state.update(can_parsers)
    self.assertEqual(cs.cruiseState.speed, 0.0)

  def test_cluster_set_speed_uses_kmh(self):
    packer = CANPacker(DBC[CAR.MG_HS]["pt"])
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP02", 10)], 0)
    addr, dat, bus = create_radar_hud(packer, True, 40.0)
    parser.update([(0, [(addr, dat, bus)])])
    self.assertAlmostEqual(parser.vl["RADAR_HSC2_FrP02"]["ACCDrvrSelTrgtSpd_RadarHSC2"], 40.0, places=1)

  def test_accel_and_brake_request_flags_match_stock(self):
    packer = CANPacker(DBC[CAR.MG_HS]["pt"])
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP00", 50)], 0)

    addr, dat, bus = create_acc_command(packer, 0.4, 2, True, False)
    parser.update([(0, [(addr, dat, bus)])])
    accel = parser.vl["RADAR_HSC2_FrP00"]
    self.assertAlmostEqual(accel["ACCAccReqValHSC2"], 0.4, places=2)
    self.assertEqual(accel["ACCAccReqStsHSC2"], 0)
    self.assertAlmostEqual(accel["ACCAccReqValTolMaxHSC2"], 3.175, places=3)

    addr, dat, bus = create_acc_command(packer, -1.0, 2, True, False)
    parser.update([(0, [(addr, dat, bus)])])
    brake = parser.vl["RADAR_HSC2_FrP00"]
    self.assertAlmostEqual(brake["ACCAccReqValHSC2"], -1.0, places=2)
    self.assertEqual(brake["ACCAccReqStsHSC2"], 1)

  def test_acc_command_keeps_stock_constant_bits(self):
    # Route 140 never sent byte 3 without 0x8F, and byte 4 was 0xFF on every frame.
    packer = CANPacker(DBC[CAR.MG_HS]["pt"])
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP00", 50)], 0)

    addr, dat, bus = create_acc_command(packer, 0.4, 2, True, False)
    self.assertEqual(dat[3], 0x8F)
    self.assertEqual(dat[4], 0xFF)
    self.assertEqual(dat[7], mg_checksum(0x242, None, bytearray(dat)))
    parser.update([(0, [(addr, dat, bus)])])
    self.assertAlmostEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqValHSC2"], 0.4, places=2)
    self.assertEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqStsHSC2"], 0)
    self.assertEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCSysSts_RadarHSC2"], 2)

    addr, dat, bus = create_acc_command(packer, -1.0, 2, True, False)
    self.assertEqual(dat[3], 0x9F)
    self.assertEqual(dat[4], 0xFF)
    self.assertEqual(dat[7], mg_checksum(0x242, None, bytearray(dat)))
    parser.update([(0, [(addr, dat, bus)])])
    self.assertAlmostEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqValHSC2"], -1.0, places=2)
    self.assertEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqStsHSC2"], 1)

    addr, dat, bus = create_acc_command(packer, 0.0, 1, False, False)
    self.assertEqual(dat[3], 0x8F)
    self.assertEqual(dat[4], 0xFF)
    self.assertEqual(dat[5], 0xC8)
