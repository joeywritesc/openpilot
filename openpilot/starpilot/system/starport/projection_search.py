"""Search bar on the navigation screen: find a place and start a route without the phone.

Typing works only while the car stands still or is parked. While it moves the keyboard is gone and only
single taps on Home, Work, recent places or results already found remain. Any alert hides all of it.
Lookups use the owner's own map key through NavigationOwner, like Galaxy's Navigation page.
"""
import threading
import time
import uuid

from openpilot.starpilot.system.starport.projection_turn_buttons import BOTTOM as TURN_BUTTONS_BOTTOM
from openpilot.starpilot.system.starport.projection_nav_screen import CARD_WIDTH

CALLER = 'starport-search'
MARGIN, GAP = 40, 10
BAR_HEIGHT, ROW_HEIGHT, KEY_HEIGHT = 120, 124, 124
MAX_ROWS = 6                # a short list is quick to read
MAX_QUERY = 60
EXIT_CLEARANCE = 150        # the exit control's corner stays free below the keyboard
STOPPED_NS = 1_000_000_000  # standing still this long before the keyboard appears; it goes at once when the car moves
MOVING_IDLE_NS = 10_000_000_000
IDLE_NS = 60_000_000_000
TYPING_PAUSE_S = .4         # one lookup per pause, not per letter
SPACE, BACK, CLOSE, SEARCH = 'space', 'back', 'Close', 'Search'
KEYS = ('1234567890', 'qwertyuiop', "asdfghjkl'", 'zxcvbnm,.')
MOVING_TEXT = 'Stop the car to type'


def available(document) -> bool:
  return bool(document and document['enabled'] and document['token'])


def places(document) -> list[dict]:
  """Home, Work, then recent places, each once."""
  saved = {row.get('label'): row for row in document['favorites']}
  rows = [{**saved[label], 'name': label.title(), 'address': saved[label].get('address') or saved[label]['name'], 'saved': saved[label]}
          for label in ('home', 'work') if label in saved]
  seen = {row['id'] for row in rows}
  return rows + [row for row in document['recents'] if row['id'] not in seen]


def inside(rect, x, y) -> bool:
  return rect[0] <= x < rect[0] + rect[2] and rect[1] <= y < rect[1] + rect[3]


def arrange(width, height, driving, typing):
  """(bar, row places, {key: rect}, keyboard area or None) on this canvas."""
  bar = (MARGIN, MARGIN, CARD_WIDTH if driving else width - 2 * MARGIN, BAR_HEIGHT)
  keys, board = {}, None
  bottom = height - (TURN_BUTTONS_BOTTOM if driving else EXIT_CLEARANCE) - GAP
  if typing:
    lines = len(KEYS) + 1
    tall = min(KEY_HEIGHT, int(height * .38 / lines))
    top = height - EXIT_CLEARANCE - lines * (tall + GAP)
    board = (MARGIN - GAP, top - GAP, width - 2 * (MARGIN - GAP), lines * (tall + GAP) + GAP)
    wide = (width - 2 * MARGIN + GAP) / 10
    for line, letters in enumerate(KEYS):
      for column, letter in enumerate(letters):
        keys[letter] = (MARGIN + column * wide, top + line * (tall + GAP), wide - GAP, tall)
    keys[BACK] = (MARGIN + 9 * wide, top + 3 * (tall + GAP), wide - GAP, tall)
    for key, start, count in ((CLOSE, 0, 2), (SPACE, 2, 5), (SEARCH, 7, 3)):
      keys[key] = (MARGIN + start * wide, top + 4 * (tall + GAP), count * wide - GAP, tall)
    bottom = board[1] - GAP
  first = bar[1] + bar[3] + GAP
  row = min(ROW_HEIGHT, height // 10)
  count = max(0, min(MAX_ROWS, int((bottom - first + GAP) // (row + GAP))))
  return bar, [(bar[0], first + index * (row + GAP), bar[2], row) for index in range(count)], keys, board


class PlaceSearch:
  """Lookups and route changes on their own thread, so the screen never waits for the internet. Only the newest request counts."""

  def __init__(self, owner=None):
    self.owner = owner
    self._ready = threading.Condition()
    self._job = self._result = self._thread = None
    self._number = 0
    self._closed = False
    self._client, self._search = str(uuid.uuid4()), str(uuid.uuid4())

  def ask(self, kind, value=None, *, wait=0.) -> None:
    with self._ready:
      if self._closed:
        return
      self._number += 1
      self._result = None
      self._job = (self._number, kind, value, time.monotonic() + wait)
      if self._thread is None:
        self._thread = threading.Thread(target=self._run, name='aa-place-search', daemon=True)
        self._thread.start()
      self._ready.notify()

  def cancel(self) -> None:
    with self._ready:
      self._number += 1
      self._job = self._result = None

  def take(self):
    """(kind, rows, error) of the newest request once it is done, else None."""
    with self._ready:
      result, self._result = self._result, None
      return result

  def close(self) -> None:
    with self._ready:
      self._closed = True
      self._number += 1
      self._job = self._result = None
      self._ready.notify()

  def _next(self):
    with self._ready:
      while not self._closed:
        left = None if self._job is None else self._job[3] - time.monotonic()
        if left is not None and left <= 0:
          job, self._job = self._job, None
          return job
        self._ready.wait(left)
    return None

  def _run(self) -> None:
    try:
      while (job := self._next()) is not None:
        number, kind, value, _ = job
        rows, error = [], ''
        try:
          rows = self._do(number, kind, value)
        except (OSError, ValueError) as failure:  # includes the owner's ValidationError, ConflictError and PermissionError
          error = str(failure) if type(failure).__name__ == 'ValidationError' else 'Try again'
        except Exception:
          error = 'Try again'
        with self._ready:
          if number == self._number:
            self._result = (kind, rows, error)
    finally:
      if self.owner is not None:
        self.owner.close()

  def _do(self, number, kind, value) -> list[dict]:
    from openpilot.starpilot.navigation.owner import ConflictError, NavigationOwner, ValidationError
    if self.owner is None:
      self.owner = NavigationOwner()
    owner = self.owner

    def wanted():
      return number == self._number
    if kind == 'suggest':
      try:
        return list(owner.search_places(value, CALLER, self._search, self._client, autocomplete=True))
      except ValidationError:  # the typing session ran out
        self._search = str(uuid.uuid4())
        return list(owner.search_places(value, CALLER, self._search, self._client, autocomplete=True))
    if kind == 'find':
      self._search = str(uuid.uuid4())
      return list(owner.search_places(value, CALLER, self._search, self._client))
    if kind == 'go' and 'searchId' in value:
      owner.select_place(value['id'], value['searchId'], CALLER, owner.read()['revision'], wanted)
      return []
    for attempt in range(2):
      try:
        if kind == 'go':
          owner.select(value.get('saved', value), owner.read()['revision'], wanted)
        else:
          owner.clear(owner.read()['revision'], wanted)
        break
      except ConflictError:
        if attempt:
          raise
    return []


class ProjectionSearch:
  def __init__(self, rl, ui_state, viewport, display_message, *, lookup=None, clock=time.monotonic_ns):
    self.rl = rl
    self.ui = ui_state
    self.width, self.height = viewport
    self.display_message = display_message
    self.lookup = lookup if lookup is not None else PlaceSearch()
    self.clock = clock
    self.document = None
    self.query = ''
    self.rows = None         # results for the query, None before there are any
    self.message = ''
    self.open = self.busy = self.changed = False
    self._press = None
    self._still_ns = None
    self._touched_ns = 0

  # -- when it may be used --
  def _still(self, now) -> bool:
    sm = self.ui.sm
    if self.ui.started:
      car = self.display_message(sm, 'carState', now, after_frame=self.ui.started_frame)
      return car is not None and bool(car.standstill) and abs(float(car.vEgo)) < .3
    # Not driving. "Not started" alone is no proof: the comma can also refuse to start in a moving car.
    return bool(sm.alive['deviceState'] and sm.alive['pandaStates'] and len(sm['pandaStates']) and
                not any(panda.ignitionLine or panda.ignitionCan for panda in sm['pandaStates']))

  def can_type(self) -> bool:
    now = self.clock()
    if not self._still(now):
      self._still_ns = None
      return False
    if self._still_ns is None:
      self._still_ns = now
    return not self.ui.started or now - self._still_ns >= STOPPED_NS

  def visible(self, state) -> bool:
    if not available(self.document):
      return False
    if not self.ui.started:
      return True
    return state is not None and state.alert.size == 'none' and self.document['destination'] is None

  # -- what is on screen --
  def _shown(self):
    typing = self.open and not self.busy and self.can_type()
    bar, places_at, keys, board = arrange(self.width, self.height, self.ui.started, typing)
    rows = []
    if self.document['destination'] is None and not self.busy and (self.open or not self.ui.started):
      rows = self.rows if self.rows is not None else [] if self.message else places(self.document)
    return bar, list(zip(places_at, rows, strict=False)), places_at, keys, board

  def _clear_rect(self, bar):
    return (bar[0] + bar[2] - bar[3], bar[1], bar[3], bar[3])

  def hit(self, x, y):
    bar, rows, _, keys, board = self._shown()
    if inside(bar, x, y):
      going = self.document['destination'] is not None
      if inside(self._clear_rect(bar), x, y) and (self.open or going):
        return ('clear',)
      return ('bar',)
    if board is not None and inside(board, x, y):
      return next((('key', key) for key, rect in keys.items() if inside(rect, x, y)), ('board',))
    # The place is part of the target: results that change under a finger cancel the tap.
    return next((('row', row['id']) for rect, row in rows if inside(rect, x, y)), None)

  # -- input --
  def touch(self, kind, x, y, state) -> bool:
    """One pointer event; True while the search owns the gesture."""
    if kind == 'cancel' or not self.visible(state):
      return self.cancel()
    if kind == 'down':
      self._press = self.hit(x, y)
      if self._press is None:
        return False
      self._touched_ns = self.clock()
      if self._press[0] == 'key' and self._press[1] not in (CLOSE, SEARCH):
        self._type(self._press[1])  # letters answer the touch, not the release
      return True
    if self._press is None:
      return False
    if self.hit(x, y) != self._press:
      self._press = None
    elif kind == 'up':
      target, self._press = self._press, None
      self._act(target)
    return True

  def _type(self, key) -> None:
    before = self.query
    if key == BACK:
      self.query = before[:-1]
    elif len(before) < MAX_QUERY:
      self.query = (before + (' ' if key == SPACE else key)).lstrip()
    if self.query == before:
      return
    self.message = ''
    if len(self.query.strip()) >= 2:
      self.lookup.ask('suggest', self.query.strip(), wait=TYPING_PAUSE_S)
    else:
      self.lookup.cancel()
      self.rows = None

  def _act(self, target) -> None:
    if target[0] == 'bar':
      if self.document['destination'] is None and not self.busy:
        self.open = True
    elif target[0] == 'clear':
      if self.busy:
        self.close_panel()
      elif self.document['destination'] is not None:
        self._change('clear', None)
      elif self.query:
        self._forget()
      else:
        self.close_panel()
    elif target == ('key', CLOSE):
      self.close_panel()
    elif target == ('key', SEARCH):
      if len(self.query.strip()) >= 2:
        self.rows, self.message = None, 'Searching...'
        self.lookup.ask('find', self.query.strip())
    elif target[0] == 'row':
      row = next((row for _, row in self._shown()[1] if row['id'] == target[1]), None)
      if row is not None:
        self._change('go', row)

  def _change(self, kind, row) -> None:
    self.busy, self.message = True, 'Setting the route...' if kind == 'go' else 'Ending the route...'
    self.lookup.ask(kind, row)

  def _forget(self) -> None:
    self.lookup.cancel()
    self.query, self.rows, self.message, self.busy = '', None, '', False

  def close_panel(self) -> None:
    self._forget()
    self.open = False
    self._press = None

  def cancel(self) -> bool:
    claimed, self._press = self._press is not None, None
    return claimed

  def take_changed(self) -> bool:
    changed, self.changed = self.changed, False
    return changed

  # -- every frame --
  def update(self, document, *, covers_camera=False) -> None:
    """The newest settings and answers, before drawing. covers_camera: a blind spot picture is up."""
    self.document = document
    result = self.lookup.take()
    if result is not None:
      kind, rows, error = result
      if kind in ('go', 'clear'):
        self.busy, self.message = False, error
        if error:
          self.open = self.open or kind == 'go'
        else:
          self.changed = True
          self.close_panel()
      else:
        self.rows = rows if rows else None
        self.message = error or ('' if rows else 'No places found. Tap Search.' if kind == 'suggest' else 'No places found')
    if not available(document) or self.ui.started and document['destination'] is not None:
      if self.open:
        self.close_panel()
      return
    if self.open and not self.busy:
      typing = self.can_type()
      if self.clock() - self._touched_ns >= (IDLE_NS if typing else MOVING_IDLE_NS) or covers_camera and not typing:
        self.close_panel()

  def _fit(self, fonts, role, text, size, width, *, end=False):
    """The text, shortened to the width; a typed query keeps its end."""
    if fonts.measure(text, role, size).width <= width:
      return text
    while text and fonts.measure('...' + text, role, size).width > width:
      text = text[1:] if end else text[:-1]
    return '...' + text if end else text + '...'

  def render(self, state, fonts, bold, medium) -> bool:
    """True when something was drawn."""
    if not self.visible(state):
      return False
    rl, now = self.rl, self.clock()
    ink, dim, line = rl.Color(241, 244, 248, 255), rl.Color(190, 184, 208, 255), rl.Color(199, 174, 247, 200)
    bar, rows, places_at, keys, board = self._shown()
    destination = self.document['destination']

    def box(rect, pressed=False, fill=(15, 13, 23, 240), roundness=.22):
      shape = rl.Rectangle(*rect)
      rl.draw_rectangle_rounded(shape, roundness, 8, rl.Color(*((86, 66, 130, 255) if pressed else fill)))
      rl.draw_rectangle_rounded_lines_ex(shape, roundness, 8, 3, line)

    def centered(text, rect, size, color=ink):
      measured = fonts.measure(text, bold, size)
      fonts.draw(text, bold, size, rect[0] + (rect[2] - measured.width) / 2, rect[1] + (rect[3] - measured.height) / 2, color)

    # The bar: a magnifier, what was typed or where the route goes, and an X.
    x, y, width, height = bar
    middle = y + height / 2
    box(bar, self._press == ('bar',), roundness=.4)
    rl.draw_ring(rl.Vector2(x + 58, middle - 6), 17, 24, 0, 360, 32, line)
    rl.draw_line_ex(rl.Vector2(x + 75, middle + 11), rl.Vector2(x + 92, middle + 28), 8, line)
    if destination is not None:
      text, color = 'Going to ' + destination['name'], ink
    elif self.query:
      text, color = self.query, ink
    else:
      text, color = MOVING_TEXT if self.open and board is None and not self.busy else 'Where to?', dim
    text = self._fit(fonts, bold, text, 60, width - 120 - height - 20, end=bool(self.query) and destination is None)
    measured = fonts.measure(text, bold, 60)
    fonts.draw(text, bold, 60, x + 120, middle - measured.height / 2, color)
    if board is not None and now // 500_000_000 % 2 == 0:
      at = x + 126 + (measured.width if self.query else -12)
      rl.draw_line_ex(rl.Vector2(at, middle - 32), rl.Vector2(at, middle + 32), 4, ink)
    if self.open or destination is not None:
      left, top, size, _ = self._clear_rect(bar)
      cross = ink if self._press == ('clear',) else line
      for a, b in ((-1, 1), (1, -1)):
        rl.draw_line_ex(rl.Vector2(left + size / 2 - 20, top + size / 2 + 20 * a), rl.Vector2(left + size / 2 + 20, top + size / 2 + 20 * b), 7, cross)

    message = self.message
    if not message and destination is not None:
      message = 'The route starts when you drive'
    if message and not rows and places_at:
      box(places_at[0])
      note = self._fit(fonts, medium, message, 46, places_at[0][2] - 80)
      fonts.draw(note, medium, 46, places_at[0][0] + 40, places_at[0][1] + (places_at[0][3] - fonts.measure(note, medium, 46).height) / 2, dim)
    for rect, row in rows:
      box(rect, self._press == ('row', row['id']))
      address = row.get('description') or row.get('address') or ''
      name = self._fit(fonts, bold, row['name'], 54, rect[2] - 80)
      fonts.draw(name, bold, 54, rect[0] + 40, rect[1] + (rect[3] / 2 - 56 if address else (rect[3] - 60) / 2), ink)
      if address:
        fonts.draw(self._fit(fonts, medium, address, 40, rect[2] - 80), medium, 40, rect[0] + 40, rect[1] + rect[3] / 2 + 6, dim)
    if board is not None:
      rl.draw_rectangle_rounded(rl.Rectangle(*board), .05, 8, rl.Color(10, 10, 22, 255))
      for key, rect in keys.items():
        action = key == SEARCH
        box(rect, self._press == ('key', key), (88, 62, 146, 255) if action else (30, 26, 46, 255))
        centered({BACK: 'Del', SPACE: 'space'}.get(key, key.upper() if len(key) == 1 else key), rect, 50 if len(key) > 1 else 64)
    return True

  def close(self) -> None:
    self.lookup.close()
