import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarControl
from opendbc.car.mg.carcontroller import EPS_RELEASED, CarController
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.interface import CarInterface, silence_radar_for_longitudinal
from opendbc.car.mg.mgcan import (create_acc_command, create_acc_power_request, create_radar_hud, mg_checksum,
                                  power_candidate_from_accel)
from opendbc.car.mg.values import CAR, DBC, MgSafetyFlags


def parsers(openpilot_long: bool):
  cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=openpilot_long, flags=0)
  state = CarState(cp)
  return state, state.get_can_parsers(cp)


class TestOpenpilotLongCan(unittest.TestCase):
  def test_hs_phev_follows_experimental_toggle(self):
    for alpha in (False, True):
      with self.subTest(alpha=alpha):
        cp = CarInterface.get_params(CAR.MG_HS, {0: {0xAF: 8}}, [], alpha, False, False)
        self.assertTrue(cp.alphaLongitudinalAvailable)
        self.assertEqual(cp.openpilotLongitudinalControl, alpha)
        self.assertEqual(cp.pcmCruise, not alpha)
        self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & MgSafetyFlags.LONG), alpha)

  def test_report_last_encoded_accel_between_transmissions(self):
    cp = CarInterface.get_params(CAR.MG_HS, {0: {0xAF: 8}}, [], True, False, False)
    ci = CarInterface(cp)
    ci.CS.out = ci.CS.update(ci.can_parsers)
    parser = CANParser(DBC[CAR.MG_HS]["pt"], [("RADAR_HSC2_FrP00", 50)], 0)
    # Standstill hold, interleaved ticks, rounding, saturation, then inactive.
    cases = [(-0.1, -2.0), (0.6, -2.0), (0.403, 0.405), (0.1, 0.405), (2.2, 2.0), (0., 2.0), (0.2, 0.)]
    for frame, (requested, expected) in enumerate(cases):
      cc = CarControl(enabled=frame < 6, longActive=frame < 6)
      cc.actuators.accel = requested
      output, sends = ci.apply(cc.as_reader(), frame * 10_000_000)
      acc = [msg for msg in sends if msg[0] == 0x242]
      self.assertEqual(len(acc), int(frame % 2 == 0))
      if acc:
        parser.update([(frame * 10_000_000, acc)])
      self.assertAlmostEqual(output.accel, expected, places=5)
      self.assertAlmostEqual(output.accel, parser.vl["RADAR_HSC2_FrP00"]["ACCAccReqValHSC2"], places=5)
      self.assertAlmostEqual(cc.actuators.accel, requested, places=5)

  def test_silenced_radar_messages_are_not_required(self):
    state, can_parsers = parsers(True)
    state.update(can_parsers)
    addresses = can_parsers[Bus.pt].addresses | can_parsers[Bus.cam].addresses
    self.assertNotIn(0x242, addresses)
    self.assertTrue(can_parsers[Bus.pt].message_states[0x246].ignore_alive)
    self.assertNotIn(0x246, can_parsers[Bus.cam].addresses)

  def test_factory_distance_selection_survives_handover(self):
    state, can_parsers = parsers(True)
    parser = can_parsers[Bus.pt]
    packer = CANPacker(DBC[CAR.MG_HS][Bus.pt])
    signal = "ACCDrvrSeldTrgtDistLvl_RadarHSC2"

    def hud(level, src=0):
      return packer.make_can_msg("RADAR_HSC2_FrP02", src, {signal: level})

    def update(ts, frames, expected):
      parser.update([(ts, frames)])
      state.update(can_parsers)
      self.assertEqual(state.stock_distance_level, expected)

    update(1, [], 0)
    update(2, [hud(3), hud(1, 128), hud(2, 192), hud(5, 2)], 3)
    update(3, [hud(1), hud(2), hud(7), (0x246, bytes(3), 0)], 2)
    update(10_000_000_000, [], 2)
    update(10_010_000_000, [hud(5), hud(6)], 5)
    update(10_020_000_000, [hud(0)], 0)
    self.assertEqual(parsers(True)[0].stock_distance_level, 0)

  def test_controller_uses_factory_selection_not_personality(self):
    cp = CarInterface.get_params(CAR.MG_HS, {0: {0xAF: 8}}, [], True, False, False)
    ci = CarInterface(cp)
    packer = CANPacker(DBC[CAR.MG_HS][Bus.pt])
    signal = "ACCDrvrSeldTrgtDistLvl_RadarHSC2"
    factory = packer.make_can_msg("RADAR_HSC2_FrP02", 0, {signal: 3, "ACCDetObjDistLvl_RadarHSC2": 2})
    ci.can_parsers[Bus.pt].update([(1, [factory])])
    ci.CS.out = ci.CS.update(ci.can_parsers)
    control = CarControl(enabled=True, longActive=True)
    control.hudControl.leadDistanceBars = 2
    _, sends = ci.apply(control.as_reader(), 2)
    hud = next(msg for msg in sends if msg[0] == 0x246)
    self.assertEqual(hud, create_radar_hud(packer, True, 0., 3))

  def test_radar_hud_only_changes_selected_distance_bits(self):
    packer = CANPacker(DBC[CAR.MG_HS][Bus.pt])
    parser = CANParser(DBC[CAR.MG_HS][Bus.pt], [("RADAR_HSC2_FrP02", 50)], 0)
    for enabled in (False, True):
      for speed in (0., 40., 105.5):
        _, original, _ = create_radar_hud(packer, enabled, speed)
        for level in range(6):
          msg = create_radar_hud(packer, enabled, speed, level)
          self.assertEqual((msg[0], msg[2]), (0x246, 0))
          expected = bytearray(original)
          expected[3] = (expected[3] & ~0x38) | (level << 3)
          self.assertEqual(msg[1], bytes(expected))
          parser.update([(0, [msg])])
          self.assertEqual(parser.vl[0x246]["ACCDrvrSeldTrgtDistLvl_RadarHSC2"], level)
          self.assertEqual(parser.vl[0x246]["ACCDetObjDistLvl_RadarHSC2"], 0)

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
      stock_distance_level=0,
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

  def test_power_request_matches_stock_coast_and_checksum(self):
    # Route 164 froze on this coast frame. Counter 0, candidate 160, checksum included.
    self.assertEqual(create_acc_power_request(0, None)[1], bytes.fromhex("06a03960ffffffff"))
    # Even torque bytes use the alternate checksum. Route 140 frame f69e7952.
    self.assertEqual(create_acc_power_request(15, 158)[1], bytes.fromhex("f69e7952ffffffff"))
    # High torque uses flag 7 and byte 2 0x78. Candidate 260 is byte 1 = 4.
    high = create_acc_power_request(1, 260)[1]
    self.assertEqual(high[0] & 0x0F, 7)
    self.assertEqual(high[1], 4)
    self.assertEqual(high[2], 0x78)
    self.assertEqual(high[4:], bytes.fromhex("ffffffff"))

  def test_power_candidate_follows_stock_request_medians(self):
    self.assertIsNone(power_candidate_from_accel(-0.5))
    self.assertEqual(power_candidate_from_accel(0.0), 174)
    self.assertEqual(power_candidate_from_accel(0.5), 218)
    self.assertEqual(power_candidate_from_accel(1.5), 308)
    self.assertEqual(power_candidate_from_accel(2.0), 327)

  def test_controller_ramps_power_request_only_while_accelerating(self):
    cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=True)
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=cp)
    cs = SimpleNamespace(
      out=SimpleNamespace(vEgoRaw=10.0, steeringTorque=0.0, steeringTorqueEps=0.0, brakePressed=False,
                          standstill=False, vCruise=40.0),
      eps_ctrl_sts=EPS_RELEASED,
      lka_sys_status=1,
      fvcm_hud_raw=None,
      fvcm_hud_updated_nanos=0,
      fvcm_hud_raws=None,
      cruise_buttons_msg=None,
      stock_distance_level=0,
    )
    accel = CarControl(enabled=True, longActive=True)
    accel.actuators.accel = 0.5
    accel = accel.as_reader()
    # Route 165: stock 0x16C is still on bus 0, so openpilot must not add another frame.
    cs.stock_power_nanos = 1_000_000_000
    _, sends = cc.update(accel, cs, 1_010_000_000)
    self.assertFalse(any(addr == 0x16C for addr, _, _ in sends))

    # Route 166: one control update after radar silence still used the old receive
    # time. A single stale sample must not transmit.
    _, sends = cc.update(accel, cs, 1_100_000_000)
    self.assertFalse(any(addr == 0x16C for addr, _, _ in sends))

    last = None
    for i in range(30):
      now = 1_110_000_000 + i * 10_000_000
      _, sends = cc.update(accel, cs, now)
      last = next(dat for addr, dat, _ in sends if addr == 0x16C)
    self.assertEqual(last[2], 0x79)
    self.assertGreaterEqual(last[1], 174)

    brake = CarControl(enabled=True, longActive=True)
    brake.actuators.accel = -1.0
    _, sends = cc.update(brake.as_reader(), cs, 1_410_000_000)
    coast = next(dat for addr, dat, _ in sends if addr == 0x16C)
    self.assertEqual(coast[1], 0xA0)
    self.assertEqual(coast[2], 0x39)

  def test_interface_records_stock_power_frame(self):
    cp = CarInterface.get_params(CAR.MG_HS, {0: {0xAF: 8}}, [], True, False, False)
    ci = CarInterface(cp)
    coast = bytes.fromhex("06a03960ffffffff")
    ci.update([(5_000_000, [(0x16C, coast, 0), (0x16C, coast, 128)])])
    self.assertEqual(ci.CS.stock_power_nanos, 5_000_000)
    ci.update([(6_000_000, [(0x16C, coast, 128)])])
    self.assertEqual(ci.CS.stock_power_nanos, 5_000_000)

  def test_controller_sends_power_request_when_startup_already_cleared_frame(self):
    cp = SimpleNamespace(carFingerprint=CAR.MG_HS, openpilotLongitudinalControl=True)
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=cp)
    cs = SimpleNamespace(
      out=SimpleNamespace(vEgoRaw=10.0, steeringTorque=0.0, steeringTorqueEps=0.0, brakePressed=False,
                          standstill=False, vCruise=40.0),
      eps_ctrl_sts=EPS_RELEASED,
      lka_sys_status=1,
      fvcm_hud_raw=None,
      fvcm_hud_updated_nanos=0,
      fvcm_hud_raws=None,
      cruise_buttons_msg=None,
      stock_distance_level=0,
      stock_power_nanos=0,
      stock_power_cleared=True,
    )
    accel = CarControl(enabled=True, longActive=True)
    accel.actuators.accel = 0.5
    accel = accel.as_reader()
    _, sends = cc.update(accel, cs, 2_000_000_000)
    self.assertFalse(any(addr == 0x16C for addr, _, _ in sends))
    _, sends = cc.update(accel, cs, 2_010_000_000)
    self.assertTrue(any(addr == 0x16C for addr, _, _ in sends))

    # A stock frame that returns after startup must stop the replacement again.
    cs.stock_power_nanos = 2_020_000_000
    _, sends = cc.update(accel, cs, 2_030_000_000)
    self.assertFalse(any(addr == 0x16C for addr, _, _ in sends))

  def test_silence_retries_until_stock_power_frame_stops(self):
    coast = bytes.fromhex("06a03960ffffffff")
    radar = bytes.fromhex("0000000000000000")
    sent = []

    class BusState:
      def __init__(self):
        self.power = True
        self.radar = True
        self.commands = []
        self.reply = None

      def recv(self, wait_for_one=False):
        frames = []
        if self.reply is not None:
          frames.append(CanData(0x73C, self.reply, 0))
          self.reply = None
        if self.radar:
          frames.append(CanData(0x242, radar, 0))
        if self.power:
          frames.append(CanData(0x16C, coast, 0))
        return [frames]

      def send(self, msgs):
        sent.extend(msgs)
        for msg in msgs:
          # Subnet 1 is communication type 0x13. Stop 0x16C only after that command.
          if msg.address == 0x734 and msg.dat.startswith(b"\x03\x28\x03\x13"):
            self.reply = bytes.fromhex("026803aaaaaaaaaa")
            self.power = False

    state = BusState()

    def fake_disable(can_recv, can_send, bus=0, addr=0x734, sub_addr=None, com_cont_req=b"", timeout=0.1, retry=10):
      state.commands.append(com_cont_req)
      state.radar = False
      return True

    with patch("opendbc.car.mg.interface.disable_ecu", side_effect=fake_disable):
      counts = silence_radar_for_longitudinal(state.recv, state.send, observe_s=0.02)

    self.assertEqual(state.commands, [b"\x28\x83\x01", b"\x28\x83\x03"])
    self.assertTrue(any(msg.address == 0x734 and msg.dat.startswith(b"\x03\x28\x03\x13") for msg in sent))
    self.assertFalse(any(msg.dat.startswith(b"\x02\x10\x02") or msg.dat.startswith(b"\x02\x11\x01") for msg in sent))
    self.assertEqual(counts[0x242], 0)
    self.assertEqual(counts[0x16C], 0)

  def test_silence_stops_after_normal_command_when_power_frame_is_gone(self):
    class BusState:
      def recv(self, wait_for_one=False):
        return [[]]

      def send(self, msgs):
        raise AssertionError("subnet silence should not run when 0x16C already stopped")

    bus = BusState()
    commands = []

    def fake_disable(can_recv, can_send, bus=0, addr=0x734, sub_addr=None, com_cont_req=b"", timeout=0.1, retry=10):
      commands.append(com_cont_req)
      return True

    with patch("opendbc.car.mg.interface.disable_ecu", side_effect=fake_disable):
      counts = silence_radar_for_longitudinal(bus.recv, bus.send, observe_s=0.02)

    self.assertEqual(commands, [b"\x28\x83\x01"])
    self.assertEqual(counts[0x16C], 0)

  def test_silence_keeps_going_when_stock_power_frame_never_stops(self):
    coast = bytes.fromhex("06a03960ffffffff")

    class BusState:
      def __init__(self):
        self.reply = None

      def recv(self, wait_for_one=False):
        frames = [CanData(0x16C, coast, 0)]
        if self.reply is not None:
          frames.append(CanData(0x73C, self.reply, 0))
          self.reply = None
        return [frames]

      def send(self, msgs):
        for msg in msgs:
          if msg.address == 0x734 and msg.dat[1] in (0x10, 0x28):
            self.reply = bytes.fromhex("037f3131aaaaaaaa")

    state = BusState()

    def fake_disable(can_recv, can_send, bus=0, addr=0x734, sub_addr=None, com_cont_req=b"", timeout=0.1, retry=10):
      return True

    with patch("opendbc.car.mg.interface.disable_ecu", side_effect=fake_disable):
      counts = silence_radar_for_longitudinal(state.recv, state.send, observe_s=0.02)

    self.assertGreater(counts[0x16C], 0)
    self.assertEqual(counts[0x242], 0)

  def test_silence_fails_when_radar_frames_remain(self):
    class BusState:
      def recv(self, wait_for_one=False):
        return [[CanData(0x242, b"\x00" * 8, 0)]]

      def send(self, msgs):
        return None

    state = BusState()

    def fake_disable(can_recv, can_send, bus=0, addr=0x734, sub_addr=None, com_cont_req=b"", timeout=0.1, retry=10):
      return True

    with patch("opendbc.car.mg.interface.disable_ecu", side_effect=fake_disable):
      with self.assertRaises(RuntimeError):
        silence_radar_for_longitudinal(state.recv, state.send, observe_s=0.02)

  def test_silence_recounts_one_leftover_radar_frame(self):
    class BusState:
      def __init__(self):
        self.leftover = 1

      def recv(self, wait_for_one=False):
        if self.leftover:
          self.leftover -= 1
          return [[CanData(0x242, b"\x00" * 8, 0)]]
        return [[]]

      def send(self, msgs):
        return None

    state = BusState()

    def fake_disable(can_recv, can_send, bus=0, addr=0x734, sub_addr=None, com_cont_req=b"", timeout=0.1, retry=10):
      return True

    with patch("opendbc.car.mg.interface.disable_ecu", side_effect=fake_disable):
      counts = silence_radar_for_longitudinal(state.recv, state.send, observe_s=0.02)

    self.assertEqual(counts[0x242], 0)
    self.assertEqual(counts[0x16C], 0)

  def test_diagnostic_scan_records_tester_present_reply(self):
    from opendbc.car.mg.interface import scan_diagnostic_responders

    class BusState:
      def __init__(self):
        self.reply = None

      def recv(self, wait_for_one=False):
        if self.reply is None:
          return [[]]
        reply = self.reply
        self.reply = None
        return [[CanData(reply, bytes.fromhex("027e000000000000"), 0)]]

      def send(self, msgs):
        for msg in msgs:
          if msg.address == 0x734:
            self.reply = 0x73C

    state = BusState()
    responders = scan_diagnostic_responders(state.recv, state.send, 0.001)
    self.assertEqual(responders, [0x73C])
