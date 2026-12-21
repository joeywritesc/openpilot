"""LEFT / RIGHT buttons on the car screen for a car whose turn signal openpilot can't read (see lateral/turn_request.py).

With a route running, the next turn's button blinks when it is time; a tap confirms it (see lateral/turn_suggestion.py).
"""
import time

from openpilot.starpilot.lateral import turn_request
from openpilot.starpilot.lateral.turn_initiation_preferences import saved
from openpilot.starpilot.lateral.turn_suggestion import TurnSuggestion

SIZE = (380, 170)
MARGIN = 30
BOTTOM = 450   # top edge above the bottom of the canvas, clear of the following distance and driver monitor
SLOP = 30
SETTING_NS = 1_000_000_000
REQUEST_NS = 100_000_000
BLINK_NS = 400_000_000


class ProjectionTurnButtons:
  def __init__(self, rl, ui_state, viewport, *, path=turn_request.PATH, clock=time.monotonic_ns):
    self.rl = rl
    self.ui = ui_state
    self.path = path
    self.clock = clock
    width, height = viewport
    self.rects = {turn_request.LEFT: (MARGIN, height - BOTTOM), turn_request.RIGHT: (width - MARGIN - SIZE[0], height - BOTTOM)}
    self._enabled = False
    self._enabled_ns = self._request_ns = None
    self._request = None
    self._press = None
    self.suggestion = TurnSuggestion()

  def drive(self) -> int:
    return int(self.ui.sm['deviceState'].startedMonoTime) if self.ui.started else 0

  def visible(self, state) -> bool:
    if state is None or not self.ui.started or not turn_request.eligible(self.ui.CP) or str(state.alert.size) == 'full':
      return False
    now = self.clock()
    if self._enabled_ns is None or now - self._enabled_ns >= SETTING_NS:
      raw, valid = saved(self.ui.params)
      self._enabled, self._enabled_ns = valid and raw == b"1", now
    return self._enabled

  def request(self, *, force=False):
    now = self.clock()
    if force or self._request_ns is None or now - self._request_ns >= REQUEST_NS:
      self._request, self._request_ns = turn_request.current(self.drive(), now, self.path), now
    return self._request

  def hit(self, x, y) -> int:
    for direction, (left, top) in self.rects.items():
      if left <= x < left + SIZE[0] and top <= y < top + SIZE[1]:
        return direction
    return turn_request.NONE

  def touch(self, kind, x, y, state) -> bool:
    """One pointer event; True while a button owns the gesture. Tapping the lit button cancels it."""
    if kind == 'cancel' or not self.visible(state):
      return self.cancel()
    if kind == 'down':
      direction = self.hit(x, y)
      self._press = (direction, x, y) if direction != turn_request.NONE else None
      return self._press is not None
    if self._press is None:
      return False
    direction, px, py = self._press
    if abs(x - px) > SLOP or abs(y - py) > SLOP or self.hit(x, y) != direction:
      self._press = None
    elif kind == 'up':
      self._press = None
      active = self.request(force=True)
      if active is not None and active.direction == direction:
        turn_request.clear(path=self.path)
        self.suggestion.record('cancel', direction, self.clock())
      elif self.drive() > 0:
        turn_request.write(direction, self.drive(), self.clock(), self.path)
        self.suggestion.record('tap', direction, self.clock(), suggested=self.suggestion.shown == direction)
      self.request(force=True)
    return True

  def cancel(self) -> bool:
    claimed, self._press = self._press is not None, None
    return claimed

  def render(self, state, fonts, role) -> None:
    if not self.visible(state):
      return
    rl = self.rl
    active, now = self.request(), self.clock()
    suggested = self.suggestion.update(self.ui.sm, now, active)
    bright = now // BLINK_NS % 2 == 0
    for direction, (x, y) in self.rects.items():
      lit = active is not None and active.direction == direction
      pressed = self._press is not None and self._press[0] == direction
      blink = suggested == direction and bright
      rect = rl.Rectangle(x, y, *SIZE)
      fill = (111, 207, 155, 235) if lit else (60, 50, 88, 220) if pressed else (240, 176, 64, 240) if blink else (15, 13, 23, 166)
      ink = rl.Color(12, 30, 20, 255) if lit or blink and not pressed else rl.Color(241, 244, 248, 255)
      rl.draw_rectangle_rounded(rect, .25, 8, rl.Color(*fill))
      rl.draw_rectangle_rounded_lines_ex(rect, .25, 8, 4, ink if lit else rl.Color(199, 174, 247, 200))
      left = direction == turn_request.LEFT
      tip, tail, mid = x + (40 if left else SIZE[0] - 40), x + (110 if left else SIZE[0] - 110), y + SIZE[1] / 2
      barb = 30 if left else -30
      for a, b in (((tail, mid), (tip, mid)), ((tip, mid), (tip + barb, mid - 30)), ((tip, mid), (tip + barb, mid + 30))):
        rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 9, ink)
      text = 'LEFT' if left else 'RIGHT'
      size = fonts.measure(text, role, 68)
      center = x + SIZE[0] / 2 + (45 if left else -45)
      fonts.draw(text, role, 68, center - size.width / 2, mid - size.height / 2, ink)
