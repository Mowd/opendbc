#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.mg.values import MgSafetyFlags
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py


class TestMGSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  DBC = "mg"
  SAFETY_MODEL = CarParams.SafetyModel.mg

  TX_MSGS = [[0x1fd, 0], ]
  RELAY_MALFUNCTION_ADDRS = {0: (0x1fd,)}
  FWD_BLACKLISTED_ADDRS = {2: [0x1fd,]}

  MAX_RATE_UP = 6
  MAX_RATE_DOWN = 10
  MAX_TORQUE_LOOKUP = [0], [300]
  MAX_RT_DELTA = 125

  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAReqToqHSC2": torque, "LKAReqToqStsHSC2": steer_req}
    return self.packer.make_can_msg_safety("FVCM_HSC2_FrP03", 0, values)

  def _speed_msg(self, speed):
    values = {"VehSpdAvgHSC2": speed * 3.6}
    return self.packer.make_can_msg_safety("SCS_HSC2_FrP19", 0, values)

  def _torque_driver_msg(self, torque):
    values = {"DrvrStrgDlvrdToqHSC2": torque * 0.01}
    return self.packer.make_can_msg_safety("EPS_HSC2_FrP03", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrkPdlAppdHSC2": 1 if brake else 0}
    return self.packer.make_can_msg_safety("EHBS_HSC2_FrP00", 0, values)

  def _user_gas_msg(self, gas):
    values = {"EPTAccelActuPosHSC2": 100 if gas else 0}
    return self.packer.make_can_msg_safety("GW_HSC2_HCU_FrP00", 0, values)

  def _pcm_status_msg(self, enable):
    return self._acc_state_msg(2 if enable else 1)

  def _acc_state_msg(self, state):
    # the packer counts ACCSysAlvRlngCtr_SCSHSC2
    values = {"ACCSysSts_RadarHSC2": state}
    return self.packer.make_can_msg_safety("RADAR_HSC2_FrP00", 0, values)

  ENGAGED_CRUISE_STATES = (2, 3)  # Active, Override; the MG 5 EV's standstill states aren't verified

  def test_cruise_states(self):
    for state in range(8):
      self._rx(self._pcm_status_msg(False))
      self._rx(self._acc_state_msg(state))
      self.assertEqual(state in self.ENGAGED_CRUISE_STATES, self.safety.get_controls_allowed(), state)

  def test_gas_counter(self):
    self._reset_safety_hooks()
    for _ in range(16):
      self.assertTrue(self._rx(self._user_gas_msg(0)))

    msg = self._user_gas_msg(0)
    for _ in range(common.MAX_WRONG_COUNTERS + 1):
      valid = self._rx(msg)
    self.assertFalse(valid)

  def test_eps_checksum_captured_frame(self):
    # a captured EPS frame: the packer computes its PV field 0x37f5, and the safety accepts it
    dat = bytes.fromhex("b40037f553f54000")
    values = {"ChLKAAlvRCHSC2": 11, "ChLKACtrlStsHSC2": 4, "ChLKARespToqHSC2": 0}
    packed = self.packer.make_can_msg_safety("EPS_HSC2_FrP03", 0, values)
    self.assertEqual(bytes(packed[0].data)[2:4], dat[2:4])
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x1ec, 0, dat)))


class TestMGNonEVSafety(TestMGSafety):
  # ICE/PHEV (MG HS PHEV): gas from ECM, brake from driver brake pressure or the HCU brake switch
  DBC = "mg_hs_generated"  # its packer computes the XOR checksums and counts the counters, like the car port's parser
  SAFETY_PARAM = MgSafetyFlags.NON_EV | MgSafetyFlags.PHEV

  TX_MSGS = [[0x1fd, 0], [0x1e1, 0], [0x167, 0]]
  FWD_BLACKLISTED_ADDRS = {2: [0x1fd, 0x167]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x1fd,)}

  MAX_RATE_UP = 7
  MAX_RATE_DOWN = 11
  MAX_TORQUE_LOOKUP = [1.39, 4.17], [160, 300]
  DYNAMIC_MAX_TORQUE = True

  # GW_HSC2_FrP04 frames captured on an MG HS PHEV: On switch held, counter 0
  BUTTONS_IDLE = bytes.fromhex("40c00000000000")
  BUTTONS_RESUME = bytes.fromhex("60a00000000000")
  BUTTONS_CANCEL = bytes.fromhex("c0400000000000")

  def _button_msg(self, dat):
    return libsafety_py.make_CANPacket(0x1e1, 0, dat)

  ENGAGED_CRUISE_STATES = (2, 3, 5, 6)  # MG HS: also Standstill Active, Standstill Wait

  def test_standstill_engaged(self):
    # Active -> Standstill Active -> Standstill Wait keeps controls allowed
    self.safety.set_controls_allowed(False)
    self._rx(self._acc_state_msg(1))
    self._rx(self._acc_state_msg(2))
    self.assertTrue(self.safety.get_controls_allowed())
    for state in (5, 6, 2):
      self._rx(self._acc_state_msg(state))
      self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._acc_state_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_hud_tx_does_not_block_steering(self):
    # 0x167 must not fall through into the steering checks. Those checks decode the HUD
    # bytes as torque and then reject the next real 0x1fd command.
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(0)
    torque = 0
    for i in range(20):
      self.safety.set_timer((i + 1) * 20000)
      if i % 2 == 0:
        self.assertTrue(self._tx(self._hud_tx()))
      torque = min(70, torque + 7)
      self.assertTrue(self._tx(self._torque_cmd_msg(torque)), torque)

  def test_hud_handoff_state_must_be_one(self):
    # FVCM_HSC2_FrP02: only when controls are allowed, HandOffStrgWhlDetnStaHSC2 must be 1;
    # otherwise controller TX is blocked and the stock frame passes through via fwd.
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for byte5 in range(256):
        dat = bytearray(8)
        dat[5] = byte5
        if controls_allowed:
          expected = ((byte5 >> 3) & 0x3) == 1
        else:
          expected = False
        self.assertEqual(expected, self._tx(libsafety_py.make_CANPacket(0x167, 0, bytes(dat))), (controls_allowed, byte5))

  def _hud_dat(self, handoff=1):
    dat = bytearray(8)
    dat[5] = (handoff & 0x3) << 3
    return bytes(dat)

  def _hud_tx(self, handoff=1):
    return libsafety_py.make_CANPacket(0x167, 0, self._hud_dat(handoff))

  def test_fwd_hook(self):
    # 0x167 forwarding is dynamic (fail-open): blocked while HUD TX is alive and controls allowed, forwarded otherwise.
    # Keep HUD alive so the generic check sees it as blocked.
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(0)
    self.assertTrue(self._tx(self._hud_tx()))
    super().test_fwd_hook()
    # Fail-open: when HUD is stale, 0x167 is forwarded even if steering is still alive.
    self.safety.set_timer(common.RT_INTERVAL + 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x167))
    # Other addrs still follow the blacklist.
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1fd))

  def test_hud_fwd_fail_open(self):
    # FVCM_HSC2_FrP02 on bus 2 is blocked while HUD TX is alive and controls are allowed,
    # and forwarded when HUD stops or controls are not allowed.
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(0)
    self.assertTrue(self._tx(self._hud_tx()))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x167))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1fd))

    # HUD TX keeps forwarding blocked
    self.safety.set_timer(common.RT_INTERVAL)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x167))

    # just past the window, forwarding is allowed
    self.safety.set_timer(common.RT_INTERVAL + 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x167))

    # Steering TX alone does not keep HUD forwarding blocked
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1000000)
    self.assertTrue(self._tx(self._torque_cmd_msg(0)))
    self.safety.set_timer(1000000 + common.RT_INTERVAL + 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x167))

    # When controls are not allowed, forwarding is always allowed
    self.safety.set_controls_allowed(False)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x167))

    # non-EV check only: EV mode never blocks HUD forwarding
    self.safety.set_safety_hooks(self.SAFETY_MODEL, 0)
    self.safety.init_tests()
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x167))

  def test_resume_button(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(controls_allowed, self._tx(self._button_msg(self.BUTTONS_RESUME)))
      self.assertFalse(self._tx(self._button_msg(self.BUTTONS_IDLE)))

  def test_speed_buttons(self):
    # fork: SpdDec / SpdInc alone while engaged (curve speed), never when not engaged
    for bit in (2, 3):
      dat = bytearray(self.BUTTONS_IDLE)
      dat[0] |= 1 << bit
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        self.assertEqual(controls_allowed, self._tx(self._button_msg(bytes(dat))), bit)
    # both at once is not a real press
    dat = bytearray(self.BUTTONS_IDLE)
    dat[0] |= 0x0C
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._button_msg(bytes(dat))))

  def test_cancel_button(self):
    # cancel is always allowed, so openpilot can stop the stock ACC after disengaging
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._button_msg(self.BUTTONS_CANCEL)))

  def test_other_buttons_blocked(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      # SpdDec, SpdInc, Set, Rsm, Cancel (byte 0) and DistDec, DistInc (byte 2), added to RES or Cancel
      for byte, bit in ((0, 2), (0, 3), (0, 4), (0, 5), (0, 7), (2, 2), (2, 3)):
        for base in (self.BUTTONS_RESUME, self.BUTTONS_CANCEL):
          dat = bytearray(base)
          if dat[byte] & (1 << bit):
            continue
          dat[byte] |= 1 << bit
          self.assertFalse(self._tx(self._button_msg(bytes(dat))), (byte, bit, base.hex()))
      # Set alone, distance switches alone
      for byte, bit in ((0, 4), (2, 2), (2, 3)):
        dat = bytearray(self.BUTTONS_IDLE)
        dat[byte] |= 1 << bit
        self.assertFalse(self._tx(self._button_msg(bytes(dat))), (byte, bit))
      # SpdDec / SpdInc with a distance switch
      for bit in (2, 3):
        dat = bytearray(self.BUTTONS_IDLE)
        dat[0] |= 1 << bit
        dat[2] |= 1 << 2
        self.assertFalse(self._tx(self._button_msg(bytes(dat))), bit)

  def setUp(self):
    super().setUp()
    self.brake_counter = 0

  def _user_brake_msg(self, brake):
    values = {"BrkPdlDrvrAppdPrsHSC2": 150 if brake else 0, "BrkPdlDrvrAppdPrsAlvRCHSC2": self.brake_counter}
    self.brake_counter = (self.brake_counter + 1) % 4
    return self.packer.make_can_msg_safety("SCS_HSC2_FrP09", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AccelActuPosHSC2": 100 if gas else 0}
    return self.packer.make_can_msg_safety("Tester_HSC2_ECM_FrP00", 0, values)

  def _brake_switch_msg(self, on):
    return self.packer.make_can_msg_safety("GW_HSC2_HCU_FrP00", 0, {"EPTBrkPdlDscrtInptStsHSC2": 1 if on else 0})

  def test_brake_switch(self):
    # a light touch closes the brake switch (and cancels the stock ACC) before the pressure reaches 100 kPa
    self.assertTrue(self._rx(self._brake_switch_msg(True)))
    self.assertTrue(self.safety.get_brake_pressed_prev())
    self.assertTrue(self._rx(self._user_brake_msg(False)))
    self.assertTrue(self.safety.get_brake_pressed_prev())  # still pressed: the switch is still closed
    self.assertTrue(self._rx(self._brake_switch_msg(False)))
    self.assertFalse(self.safety.get_brake_pressed_prev())
    # and pressure alone still counts
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertTrue(self.safety.get_brake_pressed_prev())

  def test_brake_switch_disengages(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(10))
    self._rx(self._brake_switch_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_threshold(self):
    # a single 75 kPa bit is noise, not a pressed pedal
    self._rx(self.packer.make_can_msg_safety("SCS_HSC2_FrP09", 0, {"BrkPdlDrvrAppdPrsHSC2": 75, "BrkPdlDrvrAppdPrsAlvRCHSC2": 0}))
    self.assertFalse(self.safety.get_brake_pressed_prev())
    self._rx(self.packer.make_can_msg_safety("SCS_HSC2_FrP09", 0, {"BrkPdlDrvrAppdPrsHSC2": 150, "BrkPdlDrvrAppdPrsAlvRCHSC2": 1}))
    self.assertTrue(self.safety.get_brake_pressed_prev())

  def test_ev_pedal_msgs_ignored(self):
    # EV gas/brake messages must not affect the NON_EV safety state
    self._rx(self.packer.make_can_msg_safety("GW_HSC2_HCU_FrP00", 0, {"EPTAccelActuPosHSC2": 100}))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self._rx(self.packer.make_can_msg_safety("EHBS_HSC2_FrP00", 0, {"BrkPdlAppdHSC2": 1}))
    self.assertFalse(self.safety.get_brake_pressed_prev())

  def test_gas_counter(self):
    # the ECM gas frame's counter skips on the car, so it isn't checked
    self._reset_safety_hooks()
    msg = self._user_gas_msg(0)
    for _ in range(common.MAX_WRONG_COUNTERS + 2):
      self.assertTrue(self._rx(msg))

  def test_rx_counters(self):
    # speed, EPS, radar (4 bit) and brake pressure (2 bit) counters are checked
    for make_msg in (self._speed_msg, self._torque_driver_msg, self._pcm_status_msg, self._user_brake_msg):
      self._reset_safety_hooks()
      for _ in range(8):
        self.assertTrue(self._rx(make_msg(0)))
      msg = make_msg(0)
      for _ in range(common.MAX_WRONG_COUNTERS + 1):
        valid = self._rx(msg)
      self.assertFalse(valid, make_msg.__name__)

  def test_rx_checksums(self):
    # MG HS: speed, radar (CRC-8 in byte 7), EPS (PV in bytes 2-3), ECM gas and HCU brake switch (XOR in byte 7)
    # checksums are checked
    for make_msg in (self._speed_msg, self._torque_driver_msg, self._user_gas_msg, self._pcm_status_msg, self._brake_switch_msg):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(make_msg(0)), make_msg.__name__)
      msg = make_msg(0)
      msg[0].data[3 if make_msg == self._torque_driver_msg else 7] ^= 0xff
      self.assertFalse(self._rx(msg), make_msg.__name__)


class TestMGHSICESafety(TestMGNonEVSafety):
  # MG HS 1.5 ICE: no HCU, so no brake switch frame (0xaf): brake from the pressure only
  SAFETY_PARAM = MgSafetyFlags.NON_EV

  def test_brake_switch(self):
    self._rx(self._brake_switch_msg(True))
    self.assertFalse(self.safety.get_brake_pressed_prev())
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertTrue(self.safety.get_brake_pressed_prev())

  def test_brake_switch_disengages(self):
    pass

  def test_rx_checksums(self):
    for make_msg in (self._speed_msg, self._torque_driver_msg, self._user_gas_msg, self._pcm_status_msg):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(make_msg(0)), make_msg.__name__)
      msg = make_msg(0)
      msg[0].data[3 if make_msg == self._torque_driver_msg else 7] ^= 0xff
      self.assertFalse(self._rx(msg), make_msg.__name__)


class TestMGLongSafety(TestMGNonEVSafety):
  # Experimental openpilot longitudinal on the MG HS PHEV. Lateral rules stay the same.
  SAFETY_PARAM = MgSafetyFlags.NON_EV | MgSafetyFlags.PHEV | MgSafetyFlags.LONG
  TX_MSGS = [[0x1fd, 0], [0x1e1, 0], [0x167, 0], [0x242, 0], [0x244, 0], [0x246, 0], [0x16c, 0], [0x734, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x1fd, 0x242, 0x244, 0x246)}
  FWD_BLACKLISTED_ADDRS = {2: [0x1fd, 0x167, 0x242, 0x244, 0x246]}

  BUTTONS_SET = bytes.fromhex("50c00000000000")

  def _button_rx(self, dat):
    return libsafety_py.make_CANPacket(0x1e1, 0, dat)

  def _pcm_status_msg(self, enable):
    # Engagement is the falling edge of SET, not the radar ACC state.
    if enable:
      self._rx(self._button_rx(self.BUTTONS_SET))
      return self._button_rx(self.BUTTONS_IDLE)
    return self._button_rx(self.BUTTONS_CANCEL)

  def _acc_cmd_msg(self, accel, request=True):
    values = {
      "ACCAccReqValHSC2": accel if request else 0.0,
      # Stock positive accel keeps ACCAccReqSts at 0. Braking sets it to 1.
      "ACCAccReqStsHSC2": 1 if request and accel < 0.0 else 0,
      "ACCSysSts_RadarHSC2": 2 if request else 1,
      "ACCMinBrkReqStsHSC2": 1,
      "ACCReqBrkPrfrdHSC2": 1,
      "ChACCShtdwnMdHSC2": 3,
      "ACCAccReqValTolMaxHSC2": 3.175,
      "ACCAccReqValTolMinHSC2": 3.175,
    }
    return self.packer.make_can_msg_safety("RADAR_HSC2_FrP00", 0, values)

  def test_cruise_states(self):
    # Radar ACC state must not engage openpilot longitudinal.
    self.safety.set_controls_allowed(False)
    for state in range(8):
      self._rx(self._acc_state_msg(state))
      self.assertFalse(self.safety.get_controls_allowed(), state)

  def test_standstill_engaged(self):
    pass

  def test_rx_counters(self):
    # 0x242 is transmitted by openpilot in this mode, so its counter is not an RX check
    for make_msg in (self._speed_msg, self._torque_driver_msg, self._user_brake_msg):
      self._reset_safety_hooks()
      for _ in range(8):
        self.assertTrue(self._rx(make_msg(0)))
      msg = make_msg(0)
      for _ in range(common.MAX_WRONG_COUNTERS + 1):
        valid = self._rx(msg)
      self.assertFalse(valid, make_msg.__name__)

  def test_rx_checksums(self):
    for make_msg in (self._speed_msg, self._torque_driver_msg, self._user_gas_msg):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(make_msg(0)), make_msg.__name__)
      msg = make_msg(0)
      msg[0].data[3 if make_msg == self._torque_driver_msg else 7] ^= 0xff
      self.assertFalse(self._rx(msg), make_msg.__name__)

  def test_set_release_engages(self):
    self.safety.set_controls_allowed(False)
    self._rx(self._button_rx(self.BUTTONS_SET))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_rx(self.BUTTONS_IDLE))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_cancel_and_brake_disengage(self):
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._button_rx(self.BUTTONS_CANCEL))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_accel_limits_and_inactive_request(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._acc_cmd_msg(0.0, request=False)))
    self.assertFalse(self._tx(self._acc_cmd_msg(1.0, request=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(-1.0, request=True)))

    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2.0, request=True)))
    self.assertTrue(self._tx(self._acc_cmd_msg(-3.5, request=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2.05, request=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(-3.55, request=True)))

    bad = self._acc_cmd_msg(0.0, request=False)
    bad[0].data[7] ^= 0xFF
    self.assertFalse(self._tx(bad))

  def test_heartbeat_and_hud_frames(self):
    heartbeat = bytearray(bytes.fromhex("7f7f23048c1fff00"))
    crc = 0xFF
    for b in heartbeat[:7]:
      crc ^= b
      for _ in range(8):
        crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    heartbeat[7] = crc ^ 0xFF
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x244, 0, bytes(heartbeat))))
    heartbeat[7] ^= 0xFF
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x244, 0, bytes(heartbeat))))

    hud = bytearray(8)
    hud[7] = 0xFF
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x246, 0, bytes(hud))))
    hud[7] = 0x00
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x246, 0, bytes(hud))))

  def _power_msg(self, counter, candidate):
    if candidate is None:
      flag, byte1, byte2 = 6, 0xA0, 0x39
    elif candidate >= 256:
      flag, byte1, byte2 = 7, candidate - 256, 0x78
    else:
      flag, byte1, byte2 = 6, candidate, 0x79
    checksum = (-(counter + byte1)) & 0xFF
    if byte2 in (0x78, 0x79) and (byte1 & 1) == 0:
      checksum = (checksum - 1) & 0xFF
    dat = bytes([(counter << 4) | flag, byte1, byte2, checksum, 0xFF, 0xFF, 0xFF, 0xFF])
    return libsafety_py.make_CANPacket(0x16C, 0, dat)

  def _stock_power_rx(self):
    return libsafety_py.make_CANPacket(0x16C, 0, bytes.fromhex("06a03960ffffffff"))

  def test_power_request_limits(self):
    # Route 165 kept the stock frame alive. A second 0x16C must stay blocked until it stops.
    self.safety.set_timer(1_000_000)
    self.assertTrue(self._rx(self._stock_power_rx()))
    # 0x16C is outside the DBC RX checks. The forward hook is what records it.
    self.safety.safety_fwd_hook(0, 0x16C)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._power_msg(0, None)))

    self.safety.set_timer(1_050_001)
    self.assertTrue(self._tx(self._power_msg(0, None)))
    self.assertFalse(self._tx(self._power_msg(1, 174)))

    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._power_msg(2, 163)))
    self.assertTrue(self._tx(self._power_msg(3, 166)))
    self.assertFalse(self._tx(self._power_msg(4, 200)))
    self.assertFalse(self._tx(self._power_msg(5, 328)))

    bad = bytearray(bytes(self._power_msg(6, None)[0].data)[:8])
    bad[3] ^= 0xFF
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x16C, 0, bytes(bad))))

  def test_tester_present_only(self):
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x734, 0, bytes.fromhex("023e800000000000"))))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x734, 0, bytes.fromhex("0328030100000000"))))

  def test_default_mode_blocks_longitudinal_tx(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, MgSafetyFlags.NON_EV | MgSafetyFlags.PHEV)
    self.safety.init_tests()
    self.assertFalse(self._tx(self._acc_cmd_msg(0.0, request=False)))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x16C, 0, bytes.fromhex("06a03960ffffffff"))))


class TestMGLongDefaultsBlockTx(TestMGNonEVSafety):
  def test_radar_frames_blocked_when_long_flag_off(self):
    values = {"ACCAccReqValHSC2": 0.0, "ACCSysSts_RadarHSC2": 1}
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("RADAR_HSC2_FrP00", 0, values)))


if __name__ == "__main__":
  unittest.main()
