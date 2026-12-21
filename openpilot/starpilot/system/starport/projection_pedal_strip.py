"""What the driving model would do with the pedals, on a car whose gas and brake openpilot can't control.

Display only: it reads modelV2.action and commands nothing. It shows with the turn buttons (Automatic Turn Initiation).
The raw model output flips about 15 times a minute, so it is filtered, has separate on/off thresholds and a minimum hold.
At a standstill shouldStop stays set until the car is already rolling, so there the plan decides: ACCELERATE when the speed
it plans a few seconds ahead picks up. That means the model would pull away, not that anyone checked the way is clear.
"""
import math
import time

STOP, BRAKE, HOLD, ACCELERATE = 'STOP', 'BRAKE', 'HOLD', 'ACCELERATE'
URGENCY = {ACCELERATE: 0, HOLD: 0, BRAKE: 1, STOP: 2}
COLORS = {STOP: (200, 40, 45), BRAKE: (214, 120, 30), HOLD: (52, 58, 70), ACCELERATE: (38, 130, 84)}

FILTER_S = .2
BRAKE_ON, BRAKE_OFF = -.5, -.2         # m/s^2
ACCELERATE_ON, ACCELERATE_OFF = .4, .15
MIN_SHOW_S = 1.5                       # before a calmer label may replace BRAKE or STOP
SWAP_S = .3                            # between HOLD and ACCELERATE
GO_AHEAD_S = 3.                        # at a standstill, the planned speed this far ahead ...
GO_ON, GO_OFF = 1.5, .7                # m/s, ... means the model would pull away
GAP_S = .5                             # longer without data starts over

SIZE = (580, 80)
TOP = 344                              # just below the speed


def planned_speed(velocity) -> float:
  """The model's planned speed GO_AHEAD_S from now, or 0 without a usable plan."""
  t, x = list(velocity.t), list(velocity.x)
  if len(t) != len(x):
    return 0.
  return next((float(v) for at, v in zip(t, x, strict=True) if at >= GO_AHEAD_S), 0.)


class PedalHint:
  """Steady label from the model's 20 Hz wishes."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.label = None
    self.last_ns = None
    self.accel = 0.
    self.shown_s = 0.

  def target(self, should_stop, go):
    if go:
      return ACCELERATE
    if should_stop:
      return STOP
    if self.accel < (BRAKE_OFF if self.label in (BRAKE, STOP) else BRAKE_ON):
      return BRAKE
    if self.accel > (ACCELERATE_OFF if self.label == ACCELERATE else ACCELERATE_ON):
      return ACCELERATE
    return HOLD

  def update(self, now_ns, accel, should_stop, standstill=False, planned_speed=0.):
    if not math.isfinite(accel) or not math.isfinite(planned_speed):
      self.reset()
      return None
    dt = 0. if self.last_ns is None else (now_ns - self.last_ns) / 1e9
    if self.last_ns is None or not 0 <= dt <= GAP_S:
      self.reset()
      self.accel, dt = accel, 0.
    self.last_ns = now_ns
    self.accel += (accel - self.accel) * dt / (FILTER_S + dt)
    self.shown_s += dt
    go = standstill and planned_speed > (GO_OFF if self.label == ACCELERATE else GO_ON)
    label = self.target(should_stop, go)
    calmer = self.label is not None and URGENCY[label] <= URGENCY[self.label]
    held = calmer and self.shown_s < (MIN_SHOW_S if URGENCY[self.label] else SWAP_S)
    if label != self.label and not held:
      self.label, self.shown_s = label, 0.
    return self.label


class ProjectionPedalStrip:
  def __init__(self, rl, ui_state, viewport, message, *, clock=time.monotonic_ns):
    self.rl = rl
    self.ui = ui_state
    self.message = message
    self.clock = clock
    self.x = (viewport[0] - SIZE[0]) / 2
    self.hint = PedalHint()

  def label(self):
    """The label for this frame, or None without current model and car data."""
    now, sm, frame = self.clock(), self.ui.sm, self.ui.started_frame
    model = self.message(sm, 'modelV2', now, after_frame=frame)
    car = self.message(sm, 'carState', now, after_frame=frame)
    if model is None or car is None:
      self.hint.reset()
      return None
    action = model.action
    return self.hint.update(int(sm.logMonoTime['modelV2']), float(action.desiredAcceleration), bool(action.shouldStop),
                            bool(car.standstill), planned_speed(model.velocity))

  def render(self, visible, fonts, role) -> None:
    if not visible:
      self.hint.reset()
      return
    label = self.label()
    if label is None:
      return
    rl, y = self.rl, TOP
    rect = rl.Rectangle(self.x, y, *SIZE)
    rl.draw_rectangle_rounded(rect, .35, 8, rl.Color(*COLORS[label], 235))
    ink = rl.Color(255, 255, 255, 255)
    small, big = fonts.measure('MODEL', role, 30), fonts.measure(label, role, 56)
    fonts.draw('MODEL', role, 30, self.x + 28, y + (SIZE[1] - small.height) / 2, ink)
    left = self.x + 28 + small.width
    fonts.draw(label, role, 56, left + (self.x + SIZE[0] - left - big.width) / 2, y + (SIZE[1] - big.height) / 2, ink)
