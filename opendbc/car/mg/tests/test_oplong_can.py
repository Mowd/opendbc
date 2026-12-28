import unittest
from types import SimpleNamespace

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.mgcan import create_radar_hud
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
