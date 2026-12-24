import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.starpilot.navigation.owner import ConflictError, NavigationOwner, ValidationError
from openpilot.starpilot.system.starport import projection_layout as layout
from openpilot.starpilot.system.starport import projection_nav_screen as nav
from openpilot.starpilot.system.starport import projection_search as search
from openpilot.starpilot.system.starport.projection_onroad import ProjectionOnroad
from openpilot.starpilot.system.starport.projection_turn_buttons import SIZE as BUTTON, ProjectionTurnButtons

VIEWPORTS = ((1860, 1909), (1860, 1080), (1920, 1080), (2560, 1080))
HOME = {'id': 'h', 'name': '1 Oak St', 'latitude': 1., 'longitude': 2., 'label': 'home'}
CAFE = {'id': 'c', 'name': 'Cafe', 'latitude': 3., 'longitude': 4., 'address': '5 Elm St'}
FOUND = {'id': 'f', 'name': 'Found', 'description': '9 Ash St', 'searchId': 's', 'temporary': True}
CLEAR = SimpleNamespace(alert=SimpleNamespace(size='none'))
S = 1_000_000_000


def document(**changes):
  return {'enabled': True, 'token': 'k', 'destination': None, 'favorites': [HOME], 'recents': [CAFE, {**HOME, 'label': None}], 'revision': '1', **changes}


class Lookup:
  def __init__(self):
    self.asked, self.result, self.cancelled = [], None, 0

  def ask(self, kind, value=None, *, wait=0.):
    self.asked.append((kind, value, wait))

  def cancel(self):
    self.cancelled += 1

  def take(self):
    result, self.result = self.result, None
    return result

  def close(self):
    pass


class Sm(dict):
  alive = {'deviceState': True, 'pandaStates': True}


def panel(viewport=VIEWPORTS[0], *, driving=False, still=True, doc=None):
  car = SimpleNamespace(standstill=still, vEgo=0. if still else 9.)
  panda = SimpleNamespace(ignitionLine=False, ignitionCan=False)
  ui = SimpleNamespace(started=driving, started_frame=0, sm=Sm(pandaStates=[panda], car=car))
  ui.sm.alive = dict(Sm.alive)
  now = [100 * S]
  view = search.ProjectionSearch(None, ui, viewport, lambda sm, service, at, after_frame=0: sm['car'] if service == 'carState' else None,
                                 lookup=Lookup(), clock=lambda: now[0])
  view.now, view.panda, view.car = now, panda, car
  view.update(document() if doc is None else doc)
  view.can_type()
  now[0] += 2 * S
  return view


def middle(rect):
  return rect[0] + rect[2] / 2, rect[1] + rect[3] / 2


def tap(view, rect, state=CLEAR):
  x, y = middle(rect)
  claimed = view.touch('down', x, y, state)
  view.touch('up', x, y, state)
  return claimed


def type_text(view, text):
  for letter in text:
    tap(view, view._shown()[3][search.SPACE if letter == ' ' else letter])


def opened(**kwargs):
  view = panel(**kwargs)
  tap(view, view._shown()[0])
  assert view.open
  return view


def overlap(a, b):
  return a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3]


@pytest.mark.parametrize('viewport', VIEWPORTS)
@pytest.mark.parametrize('driving', (True, False))
@pytest.mark.parametrize('typing', (True, False))
def test_everything_fits_and_nothing_overlaps(viewport, driving, typing):
  width, height = viewport
  bar, rows, keys, board = search.arrange(width, height, driving, typing)
  rects = [bar, *rows, *keys.values()]
  assert len(rows) >= 2 and (board is not None) is typing
  assert not typing or len(keys) == 43 and min(rect[2] for rect in keys.values()) >= 160 and min(rect[3] for rect in keys.values()) >= 80
  for i, a in enumerate(rects):
    assert a[0] >= 30 and a[1] >= 30 and a[0] + a[2] <= width - 30 and a[1] + a[3] <= height - 30
    assert not any(overlap(a, b) for b in rects[i + 1:])
  placed = nav.arrange({**layout.default_layout_for_viewport(viewport), 'navScreen': True})['widgets']
  leave = placed['car_exit']
  assert not any(overlap(rect, (leave['x'], leave['y'], *layout.CAR_EXIT_SIZE)) for rect in [*rects, *([board] if board else [])])
  if driving:
    speed = (nav.speed_x(width) - 20, 40, width, nav.card_height())
    assert not any(overlap(rect, speed) for rect in (bar, *rows))
    if not typing:
      for at in ProjectionTurnButtons(None, None, viewport).rects.values():
        assert not any(overlap(rect, (*at, *BUTTON)) for rect in rects)


@pytest.mark.parametrize('doc', (None, document(enabled=False), document(token='')))
def test_hidden_without_navigation(doc):
  view = panel()
  view.update(doc)
  assert not view.visible(CLEAR) and not view.touch('down', 100, 100, CLEAR)


def test_parked_shows_home_then_recents_and_one_tap_goes():
  view = panel()
  rows = view._shown()[1]
  assert [row['name'] for _, row in rows] == ['Home', 'Cafe'] and rows[0][1]['address'] == '1 Oak St'
  tap(view, rows[1][0], None)
  assert view.lookup.asked == [('go', CAFE, 0.)] and view.busy
  view.lookup.result = ('go', [], '')
  view.update(document(destination=CAFE))
  assert view.take_changed() and not view.take_changed() and not view.open and not view.busy


def test_typing_finds_places_and_a_tap_goes():
  view = opened()
  type_text(view, 'a')
  assert not view.lookup.asked
  type_text(view, 'b 1')
  assert view.query == 'ab 1' and view.lookup.asked[-1] == ('suggest', 'ab 1', search.TYPING_PAUSE_S)
  tap(view, view._shown()[3][search.BACK])
  assert view.query == 'ab ' and view.lookup.asked[-1][1] == 'ab'
  view.lookup.result = ('suggest', [FOUND], '')
  view.update(document())
  assert [row for _, row in view._shown()[1]] == [FOUND]
  tap(view, view._shown()[1][0][0])
  assert view.lookup.asked[-1][:2] == ('go', FOUND)
  assert not view._shown()[1] and not view._shown()[3]  # nothing else can be tapped meanwhile


def test_search_key_and_nothing_found():
  view = opened()
  tap(view, view._shown()[3][search.SEARCH])
  assert not view.lookup.asked
  type_text(view, 'zz')
  tap(view, view._shown()[3][search.SEARCH])
  assert view.lookup.asked[-1][:2] == ('find', 'zz') and view.message == 'Searching...'
  view.lookup.result = ('find', [], '')
  view.update(document())
  assert view.message == 'No places found' and not view._shown()[1]


def test_letters_stop_at_the_limit_and_x_clears_then_closes():
  view = opened()
  type_text(view, 'x' * (search.MAX_QUERY + 3))
  assert len(view.query) == search.MAX_QUERY
  tap(view, view._clear_rect(view._shown()[0]))
  assert view.query == '' and view.open and view.lookup.cancelled
  tap(view, view._clear_rect(view._shown()[0]))
  assert not view.open


def test_moving_has_no_keyboard_but_still_offers_places():
  view = opened(driving=True)
  type_text(view, 'ab')
  letter = view._shown()[3]['a']
  view.car.standstill, view.car.vEgo = False, 2.
  assert not view._shown()[3] and view._shown()[4] is None
  view.touch('down', *middle(letter), CLEAR)
  assert view.query == 'ab'
  tap(view, view._clear_rect(view._shown()[0]))
  tap(view, view._shown()[1][0][0])
  assert view.lookup.asked[-1][0] == 'go' and view.lookup.asked[-1][1]['saved'] == HOME


def test_keyboard_waits_a_second_after_stopping():
  view = opened(driving=True, still=False)
  assert not view._shown()[3]
  view.car.standstill, view.car.vEgo = True, 0.
  assert not view.can_type()
  view.now[0] += S - 1
  assert not view.can_type()
  view.now[0] += 1
  assert view.can_type()
  view.car.standstill = False
  assert not view.can_type()
  view.car.standstill = True
  assert not view.can_type()
  view.now[0] += 2 * S
  view.car.vEgo = 1.
  assert not view.can_type()


@pytest.mark.parametrize('driving', (True, False))
def test_unknown_motion_means_no_typing(driving):
  view = opened(driving=driving)
  assert view.can_type()
  if driving:
    view.ui.sm['car'] = None
    assert not view.can_type()
    return
  for change, undo in ((lambda: setattr(view.panda, 'ignitionCan', True), lambda: setattr(view.panda, 'ignitionCan', False)),
                       (lambda: setattr(view.panda, 'ignitionLine', True), lambda: setattr(view.panda, 'ignitionLine', False)),
                       (lambda: view.ui.sm.alive.update(pandaStates=False), lambda: view.ui.sm.alive.update(pandaStates=True)),
                       (lambda: view.ui.sm.alive.update(deviceState=False), lambda: view.ui.sm.alive.update(deviceState=True))):
    change()
    assert not view.can_type()
    undo()
    assert view.can_type()
  view.ui.sm['pandaStates'] = []
  assert not view.can_type()


def test_alerts_hide_it_and_a_running_route_replaces_it_while_driving():
  view = opened(driving=True)
  for size in ('small', 'mid', 'full'):
    alert = SimpleNamespace(alert=SimpleNamespace(size=size))
    assert not view.visible(alert) and not view.touch('down', *middle(view._shown()[0]), alert)
  assert not view.visible(None) and view.visible(CLEAR)
  view.update(document(destination=CAFE))
  assert not view.visible(CLEAR) and not view.open


def test_alert_cancels_a_held_finger():
  view = opened(driving=True)
  rect = view._shown()[3][search.CLOSE]
  view.touch('down', *middle(rect), CLEAR)
  view.touch('move', *middle(rect), SimpleNamespace(alert=SimpleNamespace(size='small')))
  view.touch('up', *middle(rect), CLEAR)
  assert view.open


def test_parked_route_can_be_ended():
  view = panel(doc=document(destination=CAFE))
  bar, rows, *_ = view._shown()
  assert not rows
  tap(view, bar, None)
  assert not view.open and not view.lookup.asked
  tap(view, view._clear_rect(bar), None)
  assert view.lookup.asked == [('clear', None, 0.)]


def test_results_changing_under_a_finger_cancel_the_tap():
  view = panel()
  rect = view._shown()[1][0][0]
  view.touch('down', *middle(rect), None)
  view.update(document(favorites=[]))
  view.touch('up', *middle(rect), None)
  assert not view.lookup.asked


def test_sliding_off_cancels_and_the_keyboard_swallows_its_gaps():
  view = opened()
  view.touch('down', *middle(view._shown()[3][search.CLOSE]), CLEAR)
  view.touch('up', 900, 1000, CLEAR)
  assert view.open
  board = view._shown()[4]
  assert view.touch('down', board[0] + 2, board[1] + 2, CLEAR)


def test_outside_taps_reach_the_other_controls():
  view = panel(driving=True)
  assert not view.touch('down', 100, 800, CLEAR)
  assert not view.touch('down', 1400, 100, CLEAR)


@pytest.mark.parametrize('still, idle', ((True, search.IDLE_NS), (False, search.MOVING_IDLE_NS)))
def test_closes_by_itself(still, idle):
  view = opened(driving=True, still=still)
  view._touched_ns = view.now[0]
  view.now[0] += idle - 1
  view.update(document())
  assert view.open
  view.now[0] += 1
  view.update(document())
  assert not view.open


def test_blind_spot_picture_wins_while_moving():
  view = opened(driving=True)
  view.update(document(), covers_camera=True)
  assert view.open
  view.car.standstill = False
  view.update(document(), covers_camera=True)
  assert not view.open


def test_failure_stays_on_screen():
  view = panel()
  tap(view, view._shown()[1][1][0], None)
  view.lookup.result = ('go', [], 'Search again')
  view.update(document())
  assert view.open and not view.busy and view.message == 'Search again' and not view.take_changed()


# -- lookups --
def finished(lookup):
  end = time.monotonic() + 5
  while time.monotonic() < end:
    if (result := lookup.take()) is not None:
      return result
    time.sleep(.005)
  raise AssertionError('no answer')


def owner():
  value = Mock(spec=NavigationOwner)
  value.read.return_value = {'revision': 'r'}
  return value


def test_only_the_newest_request_is_sent():
  fake = owner()
  fake.search_places.side_effect = lambda query, *a, **k: [{'id': query}]
  lookup = search.PlaceSearch(fake)
  for text in ('ab', 'abc', 'abcd'):
    lookup.ask('suggest', text, wait=.1)
  assert finished(lookup) == ('suggest', [{'id': 'abcd'}], '')
  assert fake.search_places.call_count == 1 and fake.search_places.call_args.kwargs == {'autocomplete': True}
  lookup.close()


def test_a_late_answer_is_dropped():
  fake, release, busy = owner(), threading.Event(), threading.Event()
  def slow(query, *a, **k):
    if query == 'old':
      busy.set()
      release.wait(5)
    return [{'id': query}]
  fake.search_places.side_effect = slow
  lookup = search.PlaceSearch(fake)
  lookup.ask('suggest', 'old')
  assert busy.wait(5)
  lookup.ask('suggest', 'new', wait=.4)
  release.set()
  time.sleep(.2)
  assert lookup.take() is None
  assert finished(lookup)[1] == [{'id': 'new'}]
  assert lookup.take() is None
  lookup.close()


def test_typing_shares_one_paid_session_and_renews_an_expired_one():
  fake = owner()
  fake.search_places.return_value = []
  lookup = search.PlaceSearch(fake)
  for text in ('ab', 'abc'):
    lookup.ask('suggest', text)
    finished(lookup)
  first, second = [call.args[2] for call in fake.search_places.call_args_list]
  assert first == second
  fake.search_places.side_effect = [ValidationError('Start a new destination search'), [{'id': 'x'}]]
  lookup.ask('suggest', 'abcd')
  assert finished(lookup) == ('suggest', [{'id': 'x'}], '')
  assert fake.search_places.call_args.args[2] != first
  lookup.close()


def test_going_uses_the_right_kind_of_route_and_retries_once():
  fake = owner()
  lookup = search.PlaceSearch(fake)
  lookup.ask('go', FOUND)
  assert finished(lookup) == ('go', [], '')
  assert fake.select_place.call_args.args[:4] == ('f', 's', search.CALLER, 'r')
  fake.select.side_effect = [ConflictError('changed'), {}]
  lookup.ask('go', {**HOME, 'name': 'Home', 'saved': HOME})
  assert finished(lookup) == ('go', [], '')
  assert fake.select.call_args.args[:2] == (HOME, 'r') and fake.select.call_count == 2
  fake.clear.side_effect = ConflictError('changed')
  lookup.ask('clear')
  assert finished(lookup) == ('clear', [], 'Try again')
  lookup.close()


def test_cancelled_route_is_not_saved_and_errors_are_plain():
  fake, inside, release = owner(), threading.Event(), threading.Event()
  allowed = []
  def select(row, revision, authorized):
    inside.set()
    release.wait(5)
    allowed.append(authorized())
  fake.select.side_effect = select
  lookup = search.PlaceSearch(fake)
  lookup.ask('go', CAFE)
  assert inside.wait(5)
  lookup.cancel()
  release.set()
  fake.search_places.side_effect = ValidationError('No key')
  lookup.ask('find', 'ab')
  assert finished(lookup) == ('find', [], 'No key') and allowed == [False]
  fake.search_places.side_effect = RuntimeError('secret detail')
  lookup.ask('find', 'ab')
  assert finished(lookup) == ('find', [], 'Try again')
  lookup.close()
  lookup._thread.join(5)
  assert fake.close.called and not lookup._thread.is_alive()
  lookup.ask('find', 'ab')
  assert lookup._job is None


def test_real_owner_from_typing_to_a_saved_route(tmp_path):
  """The whole way through StarPilot's own navigation code; only the internet is fake."""
  class Reply:
    status_code = 200
    def __init__(self, body): self.body = body
    def __enter__(self): return self
    def __exit__(self, *_): return None
    def iter_content(self, _):
      import json
      return [json.dumps(self.body).encode()]
  calls = []
  def get(url, params, **_):
    calls.append(url)
    if url.endswith('/suggest'):
      return Reply({'suggestions': [{'mapbox_id': 'm1', 'name': 'Found', 'feature_type': 'poi', 'full_address': '9 Ash St'}]})
    return Reply({'features': [{'properties': {'mapbox_id': 'm1', 'name': 'Found'}, 'geometry': {'coordinates': [2., 1.]}}]})
  real = NavigationOwner(tmp_path / 'nav', runtime_source=SimpleNamespace(search_position=lambda: None, snapshot=lambda: None),
                         session=SimpleNamespace(get=get), transient_root=tmp_path / 'active')
  real.configure({'enabled': True, 'token': 'pk.test'}, real.read()['revision'], True)
  lookup = search.PlaceSearch(real)
  lookup.ask('suggest', 'fou')
  _, rows, error = finished(lookup)
  assert not error and rows[0]['name'] == 'Found'
  lookup.ask('go', rows[0])
  assert finished(lookup) == ('go', [], '')
  assert real.read_routing()['destination']['name'] == 'Found' and len(calls) == 2
  lookup.ask('clear')
  assert finished(lookup) == ('clear', [], '')
  assert real.read_routing()['destination'] is None
  lookup.ask('go', CAFE)
  assert finished(lookup) == ('go', [], '')
  assert real.read_routing()['destination']['name'] == 'Cafe'
  lookup.close()


# -- the screen it lives on --
def screen(on=True, started=False):
  view: ProjectionOnroad = object.__new__(ProjectionOnroad)
  view.width, view.height = VIEWPORTS[0]
  view.customization = nav.arrange({**layout.default_layout_for_viewport(VIEWPORTS[0]), 'navScreen': on})
  view.native = SimpleNamespace(rl=Mock(), ui_state=SimpleNamespace(started=started, started_frame=0, sm=None), font_role=Mock())
  view.onroad, view.exit, view.favorites, view.search, view.fonts = Mock(uniden=None), Mock(), Mock(), Mock(), Mock()
  view.map = view.map_feed = view.now_playing_feed = view.jetlink_feed = view.layout_watcher = None
  view.turn_buttons = view.now_playing_touch = view._slc_input = None
  view._pip_showing, view._state = False, None
  view.exit.touch.return_value = False
  return view


@pytest.mark.parametrize('on', (True, False))
def test_only_on_the_map_screen(on):
  view = screen(on)
  view.search.take_changed.return_value = False
  view.prepare()
  assert view.search.update.call_args.args == ((view.favorites.document if on else None),)


def test_a_new_route_shows_at_once():
  view = screen()
  view.search.take_changed.return_value = True
  view.prepare()
  view.favorites.refresh.assert_called_with(force=True)


def test_taps_work_before_the_drive_and_the_exit_comes_first():
  view = screen()
  event = SimpleNamespace(kind='down', x=.5, y=.05)
  view.handle_touches([event])
  assert view.search.touch.call_args.args == ('down', 930., 1909 * .05, None)
  view.favorites.touch.assert_not_called()
  view.search.touch.reset_mock()
  view.exit.touch.return_value = True
  view.handle_touches([event])
  view.search.touch.assert_not_called()


def test_a_search_tap_never_reaches_the_buttons_beneath():
  view = screen(started=True)
  view._state = CLEAR
  view.search.touch.return_value = True
  view.handle_touches([SimpleNamespace(kind='down', x=.5, y=.05)])
  view.favorites.touch.assert_not_called()
  view.search.touch.return_value = False
  view.handle_touches([SimpleNamespace(kind='down', x=.5, y=.05)])
  view.favorites.touch.assert_called_once()


def test_standby_shows_the_search_only_when_available():
  view = screen()
  view.fonts.measure.return_value = SimpleNamespace(width=300)
  view._standby()
  view.search.render.assert_called_once()
  view = screen()
  view.search.visible.return_value = False
  view._standby_texture = lambda height: None
  view._standby()
  view.search.render.assert_not_called()
