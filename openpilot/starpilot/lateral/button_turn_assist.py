"""Turn assist for the LEFT / RIGHT buttons (turn_request.py): steer along the model's own planned path a little sooner.

After a tap the model usually plans the right turn, but the steering it asks for lags behind that plan. While a tap is
active this runs StarPilot's ModelTurnAssist with the button in place of the turn signal. It only ever adds steering
toward the tapped side, only along a path the model has planned, and never without a tap. The request itself is still
owned by modeld: it ends on a finished turn, takeover, steering off or timeout. Everything downstream is unchanged:
curvature and jerk limits, the car's angle cap and rate limits, and panda safety. Nothing here looks for traffic.

Off for now (ADD_STEERING): in a closed-loop simulation of 30 logged turns it turned in 0.1 s sooner but let go and grabbed again,
which stalled the wheel 50 times instead of 29. The buttons still tell the model which way the driver plans to go (modeld).
"""
import math
from types import SimpleNamespace

from opendbc.car.volvo.values import CarControllerParams
from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.lateral import turn_request
from openpilot.starpilot.lateral.model_turn_assist import ModelTurnAssist, TURN_LEAD_CAP, _plan_positions_are_finite

ADD_STEERING = False
LEAD_MIN_SPEED = .8         # m/s; tight turns are taken at 4-8 mph, below the assist's usual 7 mph start
LEAD_FULL_SPEED = 1.6
READ_FRAMES = 5             # look for a tap at 20 Hz
# Hands resting on a wheel that turns by itself read as a light push the other way (up to 5-6 in 17 logged turns, the wheel
# still turning in); real corrections went past 7. Same threshold as the car's own driver override.
OPPOSING_TORQUE = CarControllerParams.LCA_AUTH_OVERRIDE_ENTER
REFUSED_TORQUE = 6.        # above this it was a correction: stay off until the next tap instead of pulling back in
RELEASE_RATE = .3           # 1/m per second: when the assist lets go, its share fades instead of dropping in one frame


class ButtonTurnAssist:
  def __init__(self, cp, path=turn_request.PATH, add_steering=ADD_STEERING):
    self.enabled = add_steering and turn_request.eligible(cp)
    self.path = path
    self.assist = ModelTurnAssist(lead_min_speed=LEAD_MIN_SPEED, lead_full_speed=LEAD_FULL_SPEED)
    self.frame = 0
    self.request = None
    self.refused = None  # id of the tap the driver steered against
    self.extra = 0.  # what the assist adds to the model's curvature; right is positive

  def reset(self):
    self.assist.reset()
    self.request = None
    self.extra = 0.

  def update(self, CS, CC, model_v2, desired, curvature, *, allowed, stopping, drive, now_ns) -> float:
    """The curvature to ask for. `allowed` is every hard condition: setting on, fresh data, no fault, in drive."""
    if not self.enabled:
      return desired
    if not (allowed and CC.latActive and not CS.standstill and math.isfinite(desired) and math.isfinite(curvature) and
            math.isfinite(CS.vEgo) and math.isfinite(CS.aEgo) and _plan_positions_are_finite(model_v2)):
      self.reset()
      return desired
    if self.frame % READ_FRAMES == 0:
      request = turn_request.current(drive, now_ns, self.path)
      if request != self.request:
        self.assist.reset()
        self.request = request
    self.frame += 1

    active = self.request is not None and self.request.id != self.refused
    side = self.request.direction if active else turn_request.NONE
    # DRIVER_INPUT on this car is positive for a push to the right (torque and wheel direction disagreed with openpilot's
    # left-positive convention in every hard push of two drives), so flip it for the assist.
    torque = -CS.steeringTorque
    helping = side or (math.copysign(1., self.extra) if self.extra else 0.)
    if torque * helping > OPPOSING_TORQUE:
      # the driver steers the other way: let go at once, no fade
      if torque * helping > REFUSED_TORQUE and self.request is not None:
        self.refused = self.request.id
      self.assist.reset()
      self.extra = 0.
      return desired

    target = 0.
    if side:
      blocked = CS.leftBlindspot if side == turn_request.LEFT else CS.rightBlindspot
      admitted = not (stopping or CS.brakePressed or blocked)
      view = SimpleNamespace(vEgo=CS.vEgo, aEgo=CS.aEgo, steeringPressed=CS.steeringPressed, steeringTorque=torque,
                             leftBlinker=side == turn_request.LEFT, rightBlinker=side == turn_request.RIGHT)
      self.assist.curvature = curvature
      assisted = self.assist.update(view, model_v2, CC, desired, turn_admitted=admitted)
      target = side * min(max((assisted - desired) * side, 0.), TURN_LEAD_CAP)
    if target * self.extra < 0.:
      self.extra = 0.
    fade = RELEASE_RATE * DT_CTRL
    self.extra = target if abs(target) >= abs(self.extra) else math.copysign(max(abs(target), abs(self.extra) - fade), self.extra)
    return desired + self.extra
