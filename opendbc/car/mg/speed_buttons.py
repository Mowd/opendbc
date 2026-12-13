"""
Fork feature (MG HS/ZS): move the stock ACC set speed with the cruise +/- switches.

openpilot doesn't control gas and brakes on these cars, the radar's ACC does. CC.cruiseControl.speedTarget asks
for a lower set speed (slowing down for a curve); this lowers the stock ACC set speed with -/+ taps and restores
the driver's own set speed afterwards. The radar keeps doing distance keeping and AEB.

Stock switch behavior (MG HS and ZS rlogs): a tap acts ~20-70 ms after it is released and moves the set speed
to the next multiple of 5 km/h (63 -> 60, 33 -> 35); holding a switch steps 1 km/h every 0.2 s after ~0.6 s,
so only taps are used. The switches do nothing in Standby, and the lowest set speed is 30 km/h.
On an MG ZS on-ramp the ACC also ignored three taps in a row with nothing else different (50 -> 45 km/h at 51 km/h,
Active), right after 16 accepted ones, so ignored taps only pause it for a moment.
With the gas pressed (Override) a tap moves it more than one step: MG ZS route 16, the driver pressed the gas during a
tap up and the set speed went 35 -> 40 -> 45 -> 50 within 0.1 s. Such a tap is not checked; before, it turned the taps
off for the rest of the drive, and two leads braking hard later on got no help (stock FCW, then stock AEB).
RES resumes the set speed the ACC had when it was cancelled, which is the lowered one if the driver braked while it
was lowered. MG HS route de: a lead braked hard at 100 km/h, the set speed was lowered 110 -> 45 with it, and the
driver braked (stock AEB). Resumed at 71 km/h, the ACC slowed down towards 45 until the driver raised it by hand;
3 of 9 resumes in that drive started from a lowered set speed (110 -> 45, 75 -> 30, 60 -> 30). So a set speed that
was lowered when the ACC was cancelled is restored to the driver's after RES, as the stock ACC would have resumed
it without the taps. SET at a new speed, or any other speed change, is the driver's new speed.
"""
import math

from opendbc.car.carlog import carlog

ACC_ACTIVE = 2
ACC_ENGAGED = (2, 3, 5, 6)  # Active, Override, Standstill Active/Wait

STEP_KPH = 5
MIN_SET_SPEED_KPH = 30

TAP_FRAMES = 4  # gateway cruise switch frames (~30 ms each) held per tap, like RES
TAP_TIMEOUT_FRAMES = 17  # ~0.5 s for the set speed to change before the next tap
MAX_IGNORED_TAPS = 3  # taps in a row that didn't change the set speed before pausing
# 100 Hz control frames:
DRIVER_HOLDOFF_FRAMES = 200  # 2 s after the driver touches a cruise switch
# pause after MAX_IGNORED_TAPS ignored taps. 10 s was too long: MG ZS route 41, three taps up after a curve were
# ignored and the set speed stayed at 45 km/h on the straight until the driver pressed the gas 7 s later. The MG ZS
# ignores ~14% of the taps (17 of 124 in 4 routes, the MG HS none of 120), in streaks, with the same frames the
# ACC accepts at other times and while it accepts the driver's own presses: keep retrying every couple of seconds
IGNORED_PAUSE_FRAMES = 200  # 2 s
# a noisy target near a 5 km/h step tapped -/+/- within 0.7 s through S-curves: wait before tapping back
UP_AFTER_DOWN_FRAMES = 300  # 3 s
DOWN_AFTER_UP_FRAMES = 100  # 1 s, lowering for a curve matters more
# hysteresis around the 5 km/h steps. MG HS route 23, curves one after another at ~40 km/h: a target around 44-53
# km/h moved the set speed 40 -> 45 -> 50 -> 45 -> 40 -> ... ten times in 17 s while the car went 36-42 km/h
# a target up to this much below a step keeps that step. 2 (44 -> 45, not 40) waited ~2.5 s in the MG HS route b0
# S-curve (v 39, set 40, target 40-41) until the target fell under 38, too late for the stock ACC's gentle braking.
# Going down right away, going back up keeps UP_MARGIN_KPH and UP_AFTER_DOWN_FRAMES
DOWN_MARGIN_KPH = 0
UP_MARGIN_KPH = 3  # while the target is still on, step up only once it is this much above the next step

SPEED_DOWN = "CCSwStsSpdDecSwA_h2HSC2"
SPEED_UP = "CCSwStsSpdIncSwA_h2HSC2"


def floor_step(kph: float) -> int:
  return int(math.floor(kph / STEP_KPH + 1e-6)) * STEP_KPH


class SpeedButtons:
  def __init__(self):
    self.driver_set_kph = 0  # the set speed the driver chose, restored after a curve
    self.lowered = False  # the set speed is currently below the driver's because of a target
    self.driver_override = False  # the driver changed the speed while it was lowered: leave it until the target clears
    self.resume_kph = None  # the lowered set speed the ACC was cancelled at: RES brings it back, restore after that
    self.last_driver_frame = -DRIVER_HOLDOFF_FRAMES
    self.want = None

    self.tap_button = None
    self.tap_frames = 0
    self.tap_start_kph = 0
    self.tap_driver_kph = 0  # the driver's speed when the tap started: a tap up never goes past it
    self.ignored_taps = 0
    self.paused_until = 0  # control frame
    self.disabled = False  # a wrong-way step, or one past the driver's speed: stop tapping for the rest of the drive
    self.frame = 0
    self.acc_state = 0
    self.last_tap_button = None
    self.last_tap_frame = -UP_AFTER_DOWN_FRAMES

  def update(self, frame: int, enabled: bool, acc_state: int, set_kph: float, target_kph: float, driver_pressing: bool,
             v_ego_kph: float):
    """Every control frame (100 Hz): decide which switch is wanted, if any."""
    self.acc_state = acc_state
    self._decide(frame, enabled, acc_state, round(set_kph), target_kph, driver_pressing, v_ego_kph)
    if self.want is None:
      return
    since_tap = frame - self.last_tap_frame
    if frame < self.paused_until:
      self.want = None
    elif self.want == SPEED_UP and self.last_tap_button == SPEED_DOWN and since_tap < UP_AFTER_DOWN_FRAMES:
      self.want = None
    elif self.want == SPEED_DOWN and self.last_tap_button == SPEED_UP and since_tap < DOWN_AFTER_UP_FRAMES:
      self.want = None

  def _decide(self, frame: int, enabled: bool, acc_state: int, set_kph: int, target_kph: float, driver_pressing: bool,
              v_ego_kph: float):
    self.frame = frame
    self.want = None
    if driver_pressing:
      self.last_driver_frame = frame

    if not enabled or acc_state not in ACC_ENGAGED:
      if self.lowered:
        # cancelled (brake, cancel switch) while lowered: keep the driver's speed for after RES
        self.resume_kph = set_kph
      self.lowered = False
      self.driver_override = False
      if self.resume_kph is None:
        self.driver_set_kph = set_kph
      return

    resumed = self.resume_kph is not None and set_kph == self.resume_kph
    if frame - self.last_driver_frame < DRIVER_HOLDOFF_FRAMES:
      if resumed:
        # RES brought back the lowered speed: still restore the driver's once the hold-off is over
        return
      # the driver is setting the speed: that is the new speed to go back to, and don't fight it in this curve
      if self.lowered:
        self.driver_override = True
      self.lowered = False
      self.resume_kph = None
      self.driver_set_kph = set_kph
      return

    if self.resume_kph is not None:
      # resumed at the lowered speed: back to the driver's (driver_set_kph still holds it); else SET at a new speed
      self.lowered = resumed
      self.resume_kph = None

    if not self.lowered:
      self.driver_set_kph = set_kph

    curve = 0 < target_kph < self.driver_set_kph
    if not curve:
      self.driver_override = False

    # only tap while the ACC is cruising (not with the gas pressed or stopped)
    if acc_state != ACC_ACTIVE:
      return

    if curve and not self.driver_override:
      desired = max(MIN_SET_SPEED_KPH, floor_step(target_kph))
      down_to = max(MIN_SET_SPEED_KPH, floor_step(target_kph + DOWN_MARGIN_KPH))
      up_to = max(MIN_SET_SPEED_KPH, floor_step(target_kph - UP_MARGIN_KPH))
      # start only when the car is faster than that: following a slower lead or crawling through a turn,
      # lowering the set speed changes nothing yet
      if down_to < set_kph and (self.lowered or v_ego_kph > desired):
        self.lowered = True
        self.want = SPEED_DOWN
      # (also when the car is still slower than the set speed: waiting for it made every 5 km/h step wait for the
      # ACC's gentle approach, so after a lead or a turn the car crawled back up from 30 km/h, HS route 2a)
      elif self.lowered and up_to > set_kph:
        self.want = SPEED_UP
    elif self.lowered:
      # back to the driver's speed; a tap only reaches multiples of 5, so stay at or below it
      restore = max(MIN_SET_SPEED_KPH, floor_step(self.driver_set_kph))
      if set_kph < restore:
        self.want = SPEED_UP
      else:
        self.lowered = False

  def reset_tap(self):
    self.tap_frames = 0

  def button(self, set_kph: float):
    """Every new gateway cruise switch frame (~33 Hz): the switch to send with it, or None."""
    set_kph = round(set_kph)
    if self.tap_frames and self.acc_state != ACC_ACTIVE:
      # the ACC left Active during the tap (gas, brake): the step it takes there isn't a cruising tap, don't judge it
      self.tap_frames = 0
      return None
    if self.tap_frames:
      self.tap_frames += 1
      if self.tap_frames <= TAP_FRAMES:
        return self.tap_button
      changed = set_kph != self.tap_start_kph
      if changed or self.tap_frames > TAP_FRAMES + TAP_TIMEOUT_FRAMES:
        self._check_tap(set_kph - self.tap_start_kph, set_kph)
        self.tap_frames = 0
      return None

    if self.want is not None and not self.disabled:
      self.tap_button = self.want
      self.tap_frames = 1
      self.tap_start_kph = set_kph
      self.tap_driver_kph = self.driver_set_kph
      self.last_tap_button = self.want
      self.last_tap_frame = self.frame
      return self.tap_button
    return None

  def _check_tap(self, step: int, set_kph: int):
    expected_sign = -1 if self.tap_button == SPEED_DOWN else 1
    if step == 0:
      self.ignored_taps += 1
      if self.ignored_taps >= MAX_IGNORED_TAPS:
        self.paused_until = self.frame + IGNORED_PAUSE_FRAMES
        carlog.warning(f"MG speed buttons: {self.ignored_taps} taps ignored by the ACC, pausing {IGNORED_PAUSE_FRAMES // 100} s")
        self.ignored_taps = 0
    elif step * expected_sign < 0 or (step > 0 and set_kph > self.tap_driver_kph):
      # the wrong way, or above the driver's own speed: the ACC doesn't do what the taps assume, stop for the drive
      self.disabled = True
      carlog.error(f"MG speed buttons: unexpected set speed change {step} km/h after {self.tap_button}, disabled for this drive")
    elif abs(step) > STEP_KPH:
      # the right way but more than one step: pause like ignored taps instead of giving up for the drive
      self.ignored_taps = 0
      self.paused_until = self.frame + IGNORED_PAUSE_FRAMES
      carlog.warning(f"MG speed buttons: set speed changed {step} km/h after {self.tap_button}, pausing {IGNORED_PAUSE_FRAMES // 100} s")
    else:
      self.ignored_taps = 0
