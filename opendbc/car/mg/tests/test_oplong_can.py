import unittest
from types import SimpleNamespace

from opendbc.car import Bus
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.values import CAR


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
