"""When navigation would press a turn button: the car screen blinks it and the driver confirms with a tap.

A suggestion never reaches the model. It uses a tighter window than navigation's own turn window (35 to 90 m), because the
point is to blink when the driver would press. Blinks and taps are logged with the distance to the turn, to find out how
often that is true before navigation is ever allowed to start a turn without a tap.
"""
import math

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.lateral.turn_request import LEFT, MAX_SPEED, NONE, RIGHT
from openpilot.starpilot.navigation.intent import current_instruction

EVENT = "turnButton"
TYPES = ('turn', 'end of road')
DIRECTIONS = {'left': LEFT, 'sharpLeft': LEFT, 'right': RIGHT, 'sharpRight': RIGHT}
LEAD_S = 4.             # blink this long before the turn ...
MIN_WINDOW_M = 25.      # ... but at least this far out: GPS is off by several meters, and people wait at the line
STICKY_M = 10.          # keep blinking through GPS and speed jitter
STICKY_MPS = 1.
NEW_TURN_M = 20.        # the distance jumping up means navigation moved on to the next turn
TAP_RANGE_M = 90.       # a tap this close to the turn answers it
HOLD_NS = 500_000_000   # through a late message


class TurnSuggestion:
  def __init__(self, log=cloudlog.event):
    self.log = log
    self.request_id = None
    self.reset()

  def reset(self):
    self.key = None
    self.least_m = self.distance = math.inf
    self.speed = 0.
    self.direction = self.shown = NONE
    self.answered = False
    self.seen_ns = None

  def _show(self, direction, now_ns):
    if direction != self.shown:
      if self.shown != NONE:
        self.record('suggestEnd', self.shown, now_ns, answered=self.answered)
      self.shown = direction
      if direction != NONE:
        self.record('suggest', direction, now_ns)
    return self.shown

  def record(self, what, direction, now_ns, **extra):
    distance = round(self.distance, 1) if math.isfinite(self.distance) else None
    self.log(EVENT, what=what, direction='left' if direction == LEFT else 'right', distance=distance,
             speed=round(self.speed, 1), monoTime=now_ns, **extra)

  def update(self, sm, now_ns: int, request) -> int:
    """The button to blink now. request is the current button press, or None."""
    nav = current_instruction(sm, now_ns)
    if nav is None:
      if self.seen_ns is None or not 0 <= now_ns - self.seen_ns <= HOLD_NS:
        self._show(NONE, now_ns)
        self.reset()
        self.request_id = request.id if request is not None else None
      return self.shown if request is None else self._show(NONE, now_ns)
    self.seen_ns = now_ns
    turn, cs, cc = nav.instruction, sm['carState'], sm['carControl']
    raw, self.speed = float(turn.distanceMeters), float(cs.vEgo)
    direction = DIRECTIONS.get(str(turn.maneuverModifier), NONE) if str(turn.maneuverType) in TYPES else NONE
    if direction == NONE or not math.isfinite(raw) or raw < 0 or not math.isfinite(self.speed):
      self._show(NONE, now_ns)
      self.reset()
      self.request_id = request.id if request is not None else None
      return NONE
    key = nav.sessionId, nav.revision, str(turn.maneuverType), str(turn.maneuverModifier), str(turn.text)
    if key != self.key or raw > self.least_m + NEW_TURN_M:
      self._show(NONE, now_ns)
      self.key, self.least_m, self.answered = key, raw, False
    self.least_m = min(self.least_m, raw)
    self.direction = direction
    # The distance is from the last location fix, up to a second or two ago.
    self.distance = max(0., raw - max(0., self.speed) * (now_ns - nav.locationMonoTime) / 1e9)

    request_id = request.id if request is not None else None
    if request_id is not None and request_id != self.request_id and self.distance <= TAP_RANGE_M:
      self.answered = True  # a press made for the previous turn may still be active and doesn't count
    self.request_id = request_id

    on = self.shown != NONE
    window = max(MIN_WINDOW_M, LEAD_S * self.speed) + (STICKY_M if on else 0.)
    ready = (request is None and not self.answered and self.distance <= window and
             self.speed < MAX_SPEED + (STICKY_MPS if on else 0.) and (cc.latActive or cs.standstill))
    return self._show(direction if ready else NONE, now_ns)
