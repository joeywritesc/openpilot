"""LEFT / RIGHT buttons that stand in for the turn signal on a car whose blinker openpilot can't read.

The Polestar 2's turn signal is on FlexRay, so carState.leftBlinker/rightBlinker are always False and Automatic Turn
Initiation never fires. A tap on the car screen writes one request here; modeld's TurnIntent uses it exactly where it
would use the blinker, and nowhere else (never carState, so it can't arm a lane change). It only tells the model which way
the driver plans to go: steering limits, the angle cap and panda safety are unchanged, and nothing here looks for traffic.

The request file is the only state. One tap is one turn: modeld clears it when the turn is done, on takeover, when
steering stops, or on a timeout. /dev/shm is wiped on reboot and a request is only good for the drive it was made in.
"""
import json
import math
import os
import secrets
import tempfile
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog

PATH = "/dev/shm/starpilot_turn_request.json"
CARS = ("POLESTAR_2",)
LEFT, NONE, RIGHT = -1, 0, 1

MAX_BYTES = 256
MAX_AGE_NS = 45_000_000_000     # since the tap, waiting at a light included
MAX_TURN_S = 15.                # moving slowly enough to turn; the slowest real turns took 12
MAX_SPEED = 20 * CV.MPH_TO_MS   # TurnIntent ignores a signal above this too
TAKEOVER_S = 1.                 # driver torque held this long = took over
INACTIVE_S = .5
TURNED_DEG = 60.                # the wheel really turned ...
WIND_UP_DEG = 15.               # ... further than it was after the tap, so unwinding the previous turn doesn't count ...
STRAIGHT_DEG = 20.              # ... and came back


def eligible(cp) -> bool:
  return cp is not None and str(cp.carFingerprint) in CARS


@dataclass(frozen=True)
class Request:
  id: str
  direction: int
  drive: int
  pressed_ns: int


def read(path=PATH) -> Request | None:
  try:
    with open(path, "rb") as f:
      raw = f.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
      return None
    data = json.loads(raw)
    request = Request(data["id"], data["direction"], data["drive"], data["pressed_ns"])
  except (OSError, ValueError, KeyError, TypeError):
    return None
  if (type(request.id) is not str or type(request.direction) is not int or request.direction not in (LEFT, RIGHT) or
      type(request.drive) is not int or type(request.pressed_ns) is not int):
    return None
  return request


def write(direction: int, drive: int, now_ns: int, path=PATH) -> bool:
  data = json.dumps({"id": secrets.token_hex(8), "direction": direction, "drive": drive, "pressed_ns": now_ns})
  temporary = None
  try:
    fd, temporary = tempfile.mkstemp(dir=os.path.dirname(path), prefix=".turn-request-")
    with os.fdopen(fd, "w") as f:
      f.write(data)
    os.replace(temporary, path)
    return True
  except OSError:
    if temporary is not None:
      try:
        os.unlink(temporary)
      except OSError:
        pass
    return False


def clear(request: Request | None = None, path=PATH) -> None:
  """Remove the request; given one, only if it is still the current one (a newer tap must survive)."""
  if request is not None and read(path) != request:
    return
  try:
    os.unlink(path)
  except OSError:
    pass


def current(drive: int, now_ns: int, path=PATH) -> Request | None:
  request = read(path)
  if request is None or drive <= 0 or request.drive != drive or not 0 <= now_ns - request.pressed_ns < MAX_AGE_NS:
    return None
  return request


class TurnRequest:
  """modeld side: the direction to signal this frame, and when the turn is over."""

  def __init__(self, cp, path=PATH):
    self.path = path
    self.enabled = eligible(cp)
    self.reset()

  def reset(self, request=None):
    self.request = request
    self.last_ns = None
    self.turn_s = self.pressed_s = self.inactive_s = 0.
    self.turned = False
    self.least_deg = math.inf

  def ended(self, reason, now_ns):
    cloudlog.event("turnRequestEnd", reason=reason, direction='left' if self.request.direction == LEFT else 'right',
                   pressedMonoTime=self.request.pressed_ns, monoTime=now_ns)

  def update(self, sm, now_ns: int) -> int:
    if not self.enabled:
      return NONE
    try:
      cs, cc, drive = sm["carState"], sm["carControl"], int(sm["deviceState"].startedMonoTime)
      v, angle = float(cs.vEgo), float(cs.steeringAngleDeg)
      request = current(drive, now_ns, self.path)
      if request is None:
        if self.request is not None:
          clear(self.request, self.path)  # expired
          self.ended('cancelled or expired', now_ns)
        self.reset()
        return NONE
      if request != self.request:
        if self.request is not None:
          self.ended('replaced', now_ns)
        self.reset(request)
      dt = 0. if self.last_ns is None else min(max((now_ns - self.last_ns) / 1e9, 0.), .2)
      self.last_ns = now_ns
      if not math.isfinite(v) or not math.isfinite(angle):
        return NONE

      if not cs.standstill:  # steering can drop out and hands can rest on the wheel at a red light; the tap has to survive that
        self.turn_s += dt if v < MAX_SPEED else 0.
        self.pressed_s = self.pressed_s + dt if cs.steeringPressed else 0.
        self.inactive_s = 0. if cc.latActive else self.inactive_s + dt
      self.least_deg = min(self.least_deg, abs(angle))
      # either way: turning the other way also ends the request
      self.turned |= abs(angle) >= max(TURNED_DEG, self.least_deg + WIND_UP_DEG)
      reason = ('timeout' if self.turn_s >= MAX_TURN_S else 'takeover' if self.pressed_s >= TAKEOVER_S else
                'steering off' if self.inactive_s >= INACTIVE_S else 'turn done' if self.turned and abs(angle) < STRAIGHT_DEG else
                'blinker' if cs.leftBlinker or cs.rightBlinker else 'gear' if str(cs.gearShifter) != "drive" else None)
      if reason is not None:
        clear(request, self.path)
        self.ended(reason, now_ns)
        self.reset()
        return NONE
      return request.direction
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return NONE
