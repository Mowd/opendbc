import unittest
from types import SimpleNamespace

from opendbc.car import Bus
from opendbc.car.structs import CarControl
from opendbc.car.mg.carcontroller import BRAKE_CANCEL_HOLD_FRAMES, EPS_RELEASED, CarController
from opendbc.car.mg.mgcan import create_lkas_hud
from opendbc.car.mg.speed_buttons import SpeedButtons
from opendbc.car.mg.values import CAR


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

  def test_resend_only_after_a_new_stock_frame(self):
    cc = CarController.__new__(CarController)
    cc.CP = SimpleNamespace(carFingerprint=CAR.MG_HS)
    cc.params = SimpleNamespace(STEER_STEP=2)
    cc.frame = 0
    cc.last_fvcm_hud_sent_nanos = 0
    cc.apply_torque_last = 0
    cc.steer_max = 300
    cc.eps_releasing = False
    cc.eps_release_frames = 0
    cc.eps_retry_frames = 0
    cc.eps_resp_last = 0.0
    cc.eps_frozen_frames = 0
    cc.eps_stuck_frames = 0
    cc.speed_buttons = SpeedButtons()
    cc.last_button_counter = -1
    cc.button_frames = 0
    cc.last_brake_frame = -BRAKE_CANCEL_HOLD_FRAMES

    cs = SimpleNamespace(
      fvcm_hud_raw=bytes.fromhex("0c90000000088480"),
      fvcm_hud_updated_nanos=100,
      out=SimpleNamespace(
        vEgoRaw=0.0,
        steeringTorque=0.0,
        steeringTorqueEps=0.0,
        brakePressed=False,
        cruiseState=SimpleNamespace(speed=0.0),
      ),
      eps_ctrl_sts=EPS_RELEASED,
      cruise_buttons_msg=None,
      acc_state=1,
      acc_go_notifier=False,
      lka_sys_status=1,
    )
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=SimpleNamespace(carFingerprint=CAR.MG_HS))
    cc.last_fvcm_hud_sent_nanos = 0

    cc_control = CarControl(enabled=True).as_reader()
    _, sends = cc.update(cc_control, cs, 100)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 1)

    _, sends = cc.update(cc_control, cs, 100)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 0)

    cs.fvcm_hud_updated_nanos = 200
    _, sends = cc.update(cc_control, cs, 200)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 1)

  def test_restart_does_not_resend_stale_frame(self):
    # Controller restart: last_fvcm_hud_sent_nanos is 0, but the buffered frame is old (>1 s).
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=SimpleNamespace(carFingerprint=CAR.MG_HS))
    cc.last_fvcm_hud_sent_nanos = 0
    cs = SimpleNamespace(
      fvcm_hud_raw=bytes.fromhex("0c90000000088480"),
      fvcm_hud_updated_nanos=100,
      out=SimpleNamespace(vEgoRaw=0.0, steeringTorque=0.0, steeringTorqueEps=0.0, brakePressed=False, cruiseState=SimpleNamespace(speed=0.0)),
      eps_ctrl_sts=EPS_RELEASED, cruise_buttons_msg=None, acc_state=1, acc_go_notifier=False, lka_sys_status=1,
    )
    cc_control = CarControl(enabled=True).as_reader()
    # now_nanos is 2 s after the frame: stale, must not send
    _, sends = cc.update(cc_control, cs, 2_000_000_100)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 0)
    # but a fresh frame at now_nanos is sent
    cs.fvcm_hud_updated_nanos = 2_000_000_100
    _, sends = cc.update(cc_control, cs, 2_000_000_100)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 1)

  def test_pause_resume_does_not_resend_stale_frame(self):
    # Controller pause/resume: last_fvcm_hud_sent_nanos is not 0, but the frame is stale (>1 s).
    cc = CarController(dbc_names={Bus.pt: "mg_hs_generated"}, CP=SimpleNamespace(carFingerprint=CAR.MG_HS))
    cc.last_fvcm_hud_sent_nanos = 1_000_000_000
    cs = SimpleNamespace(
      fvcm_hud_raw=bytes.fromhex("0c90000000088480"),
      fvcm_hud_updated_nanos=1_500_000_000,
      out=SimpleNamespace(vEgoRaw=0.0, steeringTorque=0.0, steeringTorqueEps=0.0, brakePressed=False, cruiseState=SimpleNamespace(speed=0.0)),
      eps_ctrl_sts=EPS_RELEASED, cruise_buttons_msg=None, acc_state=1, acc_go_notifier=False, lka_sys_status=1,
    )
    cc_control = CarControl(enabled=True).as_reader()
    # 502 ms stale
    _, sends = cc.update(cc_control, cs, 2_002_000_000)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 0)
    # 1501 ms stale
    cs.fvcm_hud_updated_nanos = 1_500_000_001
    _, sends = cc.update(cc_control, cs, 3_001_000_001)
    self.assertEqual(sum(addr == 0x167 for addr, _, _ in sends), 0)


if __name__ == "__main__":
  unittest.main()
