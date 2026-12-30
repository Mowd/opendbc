import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus
from opendbc.car.structs import CarControl
from opendbc.car.mg.carcontroller import EPS_RELEASED, CarController
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.interface import CarInterface
from opendbc.car.mg.mgcan import create_acc_command, create_radar_hud, mg_checksum
from opendbc.car.mg.values import CAR, DBC, MgFlags, MgSafetyFlags


def parsers(openpilot_long: bool):
  cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=openpilot_long, flags=0)
  state = CarState(cp)
  return state, state.get_can_parsers(cp)


class TestOpenpilotLongCan(unittest.TestCase):
  def test_phev_keeps_factory_radar_with_either_toggle(self):
    for alpha in (False, True):
      with self.subTest(alpha=alpha):
        cp = CarInterface.get_params(CAR.MG_HS, {0: {0xAF: 8}}, [], alpha, False, False)
        self.assertTrue(cp.flags & MgFlags.PHEV)
        self.assertFalse(cp.alphaLongitudinalAvailable)
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertTrue(cp.pcmCruise)
        self.assertEqual(cp.safetyConfigs[0].safetyParam, MgSafetyFlags.NON_EV | MgSafetyFlags.PHEV)
        ci = CarInterface(cp)
        with patch("opendbc.car.mg.interface.disable_ecu") as disable:
          ci.init(cp, None, None)
          disable.assert_not_called()
        ci.CS.out = ci.CS.update(ci.can_parsers)
        self.assertTrue({0x242, 0x246} <= ci.can_parsers[Bus.pt].addresses)
        for i in range(100):
          cc = CarControl(enabled=i >= 20, longActive=i >= 20)
          cc.actuators.accel = -1.0 if i < 60 else 0.5
          _, sends = ci.apply(cc.as_reader(), i * 10_000_000)
          self.assertFalse({addr for addr, _, _ in sends} & {0x734, 0x242, 0x244, 0x246})

  def test_missing_hcu_frame_does_not_silence_radar(self):
    cp = CarInterface.get_params(CAR.MG_HS, {0: {}}, [], True, False, False)
    self.assertFalse(cp.openpilotLongitudinalControl)
    self.assertTrue(cp.pcmCruise)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, MgSafetyFlags.NON_EV)
    with patch("opendbc.car.mg.interface.disable_ecu") as disable:
      CarInterface.init(cp, None, None)
      disable.assert_not_called()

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
    # longcontrol cannot leave stopping while cruise standstill is true
    self.assertTrue(cs.standstill)
    self.assertFalse(cs.cruiseState.standstill)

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

  def test_go_request_matches_stock_launch_frame(self):
    # Route 140 leaves standstill with ACCGoReq 1, state 2, and byte 3 0xCF.
    packer = CANPacker(DBC[CAR.MG_HS]["pt"])
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP00", 50)], 0)
    addr, dat, bus = create_acc_command(packer, 0.4, 2, True, False, go_req=True)
    self.assertEqual(dat[3], 0xCF)
    self.assertEqual(dat[4], 0xFF)
    self.assertEqual(dat[7], mg_checksum(0x242, None, bytearray(dat)))
    parser.update([(0, [(addr, dat, bus)])])
    accel = parser.vl["RADAR_HSC2_FrP00"]
    self.assertEqual(accel["ACCGoReqHSC2"], 1)
    self.assertEqual(accel["ACCSysSts_RadarHSC2"], 2)
    self.assertEqual(accel["ACCSdslReq_RadarHSC2"], 0)
    self.assertAlmostEqual(accel["ACCAccReqValHSC2"], 0.4, places=2)

  def test_controller_leaves_standstill_when_accel_turns_positive(self):
    # Route 156 stayed in state 6 at -2.0 m/s^2 after the lead moved, until the driver pressed the accelerator.
    cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=True)
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=cp)
    cs = SimpleNamespace(
      out=SimpleNamespace(vEgoRaw=0.0, steeringTorque=0.0, steeringTorqueEps=0.0, brakePressed=False,
                          standstill=True, vCruise=40.0),
      eps_ctrl_sts=EPS_RELEASED,
      lka_sys_status=1,
      fvcm_hud_raw=None,
      fvcm_hud_updated_nanos=0,
      fvcm_hud_raws=None,
      cruise_buttons_msg=None,
    )
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP00", 50)], 0)

    hold = CarControl(enabled=True, longActive=True)
    hold.actuators.accel = -2.0
    hold = hold.as_reader()
    # ACC command is sent every other controller frame
    _, sends = cc.update(hold, cs, 0)
    acc = next(dat for addr, dat, _ in sends if addr == 0x242)
    parser.update([(0, [(0x242, acc, 0)])])
    self.assertEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCSysSts_RadarHSC2"], 6)
    self.assertAlmostEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqValHSC2"], -2.0, places=2)
    self.assertEqual(parser.vl["RADAR_HSC2_FrP00"]["ACCGoReqHSC2"], 0)

    go = CarControl(enabled=True, longActive=True)
    go.actuators.accel = 0.4
    go = go.as_reader()
    cc.update(go, cs, 0)
    _, sends = cc.update(go, cs, 0)
    acc = next(dat for addr, dat, _ in sends if addr == 0x242)
    # frame 1 sent nothing; the go command is on the next even frame
    if not any(addr == 0x242 for addr, _, _ in sends):
      _, sends = cc.update(go, cs, 0)
      acc = next(dat for addr, dat, _ in sends if addr == 0x242)
    parser.update([(0, [(0x242, acc, 0)])])
    launched = parser.vl["RADAR_HSC2_FrP00"]
    self.assertEqual(launched["ACCSysSts_RadarHSC2"], 2)
    self.assertEqual(launched["ACCGoReqHSC2"], 1)
    self.assertEqual(launched["ACCSdslReq_RadarHSC2"], 0)
    self.assertAlmostEqual(launched["ACCAccReqValHSC2"], 0.4, places=2)
    self.assertEqual(acc[3], 0xCF)
