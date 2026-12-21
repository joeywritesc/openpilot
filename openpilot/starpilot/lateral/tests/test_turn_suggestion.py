import random
from types import SimpleNamespace as NS

import pytest

from opendbc.car.volvo.values import CAR
from openpilot.common.params import Params
from openpilot.starpilot.lateral import turn_request as tr, turn_suggestion as ts
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
from openpilot.starpilot.system.starport.projection_turn_buttons import BLINK_NS, SIZE, ProjectionTurnButtons

DRIVE = 1_000_000_000
FRAME = 50_000_000
SERVICES = ('starpilotNavigation', 'carState', 'carControl', 'deviceState')


class Route:
  """A car driving toward turns, with a new nav message once a second like navigationd."""
  def __init__(self, distance=200., modifier='right', kind='turn', speed=8., noise=0.):
    self.now, self.distance, self.noise = 20_000_000_000, distance, noise
    self.log, self.request, self.nav_on = [], None, True
    self.suggestion = ts.TurnSuggestion(log=lambda event, **kw: self.log.append(kw))
    self.cs = NS(canValid=True, canTimeout=False, gearShifter='drive', vEgo=speed, standstill=False)
    self.cc = NS(latActive=True)
    self.turn = NS(text='Turn', maneuverType=kind, maneuverModifier=modifier, distanceMeters=distance)
    self.nav = NS(version=2, enabled=True, controlValid=True, status='guiding', sessionId='s', revision='r', startedMonoTime=DRIVE,
                  instruction=self.turn, frameMonoTime=0, locationMonoTime=0)

    class SM(dict):
      valid = dict.fromkeys(SERVICES, True)
      alive = dict(valid)
      logMonoTime = {}
    self.sm = SM(starpilotNavigation=NS(navigation=self.nav), carState=self.cs, carControl=self.cc,
                 deviceState=NS(started=True, startedMonoTime=DRIVE))
    self.next_fix = 0
    self.random = random.Random(1)

  def fix(self):
    self.turn.distanceMeters = max(0., self.distance + self.random.uniform(-self.noise, self.noise))
    self.nav.frameMonoTime = self.nav.locationMonoTime = self.sm.logMonoTime['starpilotNavigation'] = self.now
    self.next_fix = self.now + 1_000_000_000

  def frame(self):
    self.now += FRAME
    if not self.cs.standstill:
      self.distance = max(0., self.distance - self.cs.vEgo * FRAME / 1e9)
    if self.nav_on and self.now >= self.next_fix:
      self.fix()
    for service in ('carState', 'carControl', 'deviceState'):
      self.sm.logMonoTime[service] = self.now
    return self.suggestion.update(self.sm, self.now, self.request)

  def run(self, seconds):
    return [self.frame() for _ in range(round(seconds * 20))]

  def until(self, distance):
    out = []
    while self.distance > distance:
      out.append(self.frame())
    return out

  def turn_at(self, distance, modifier, text='Next'):
    self.turn.maneuverModifier, self.turn.text, self.distance = modifier, text, distance
    self.fix()

  def tap(self, direction):
    self.request = tr.Request(str(self.now), direction, DRIVE, self.now)


@pytest.mark.parametrize('modifier,direction', [('left', tr.LEFT), ('sharpLeft', tr.LEFT), ('right', tr.RIGHT), ('sharpRight', tr.RIGHT)])
@pytest.mark.parametrize('kind', ['turn', 'end of road'])
def test_blinks_about_four_seconds_before(modifier, direction, kind):
  route = Route(modifier=modifier, kind=kind)
  assert set(route.until(8. * ts.LEAD_S + 1)) == {tr.NONE}
  assert set(route.run(.3)[-3:]) == {direction}
  assert route.log[0]['what'] == 'suggest' and route.log[0]['distance'] == pytest.approx(32, abs=1)


def test_slow_car_blinks_at_the_minimum_distance():
  route = Route(speed=2.)
  assert set(route.until(ts.MIN_WINDOW_M + .5)) == {tr.NONE}
  assert route.run(.5)[-1] == tr.RIGHT


@pytest.mark.parametrize('kind,modifier', [('turn', 'slightRight'), ('turn', 'straight'), ('turn', 'uturn'), ('fork', 'right'), ('off ramp', 'right')])
def test_only_real_turns(kind, modifier):
  assert set(Route(distance=60., kind=kind, modifier=modifier).run(5)) == {tr.NONE}


def test_noisy_gps_gives_one_steady_blink():
  route = Route(noise=5.)
  out = route.until(3.)
  assert sum(a != b for a, b in zip(out, out[1:], strict=False)) == 1
  assert [e['what'] for e in route.log] == ['suggest']


def test_tap_stops_it_and_it_stays_off_after_the_request_ends():
  route = Route()
  route.until(25.)
  route.tap(tr.RIGHT)
  assert set(route.run(1)) == {tr.NONE}
  route.request = None
  assert set(route.run(2)) == {tr.NONE}
  assert [(e['what'], e.get('answered')) for e in route.log] == [('suggest', None), ('suggestEnd', True)]


def test_early_tap_counts_but_a_far_one_does_not():
  route = Route()
  route.until(80.)
  route.tap(tr.RIGHT)
  route.run(1)
  route.request = None
  assert set(route.until(2.)) == {tr.NONE}
  route = Route()
  route.until(150.)
  route.tap(tr.LEFT)
  route.run(1)
  route.request = None
  assert tr.RIGHT in route.until(10.)


@pytest.mark.parametrize('text', ['Next', 'Turn'])
def test_tap_for_one_turn_does_not_answer_the_next(text):
  route = Route()
  route.until(20.)
  route.tap(tr.RIGHT)
  route.until(1.)
  route.turn_at(60., 'right', text)
  route.run(1)
  route.request = None
  assert tr.RIGHT in route.until(10.)


def test_ignored_blink_ends_when_nav_moves_on():
  route = Route()
  route.until(2.)
  route.turn_at(300., 'left')
  assert set(route.run(2)) == {tr.NONE}
  assert [(e['what'], e['direction'], e.get('answered')) for e in route.log] == [('suggest', 'right', None), ('suggestEnd', 'right', False)]


@pytest.mark.parametrize('stop', ['fast', 'steering off', 'nav off'])
def test_only_while_a_tap_would_work(stop):
  route = Route(distance=60.)
  route.until(28.)
  assert route.suggestion.shown == tr.RIGHT
  if stop == 'fast':
    route.cs.vEgo = 12.
  elif stop == 'steering off':
    route.cc.latActive = False
  else:
    route.nav_on = False
    route.nav.controlValid = False
  route.frame()
  assert route.run(1)[-1] == tr.NONE


def test_keeps_blinking_at_a_red_light_without_steering():
  route = Route(distance=60.)
  route.until(12.)
  route.cs.standstill, route.cs.vEgo, route.cc.latActive = True, 0., False
  assert set(route.run(20)) == {tr.RIGHT}


def test_one_late_message_does_not_flicker():
  route = Route(distance=60.)
  route.until(28.)
  route.sm.valid = dict(route.sm.valid, carControl=False)
  assert set(route.run(.4)) == {tr.RIGHT}
  assert route.run(.5)[-1] == tr.NONE


def test_suggestion_never_becomes_a_request(tmp_path):
  """Only a tap writes the file modeld reads."""
  path = tmp_path / 'request.json'
  params = Params(str(tmp_path / 'params'))
  params.put_bool(KEY, True, block=True)
  route = Route(distance=60.)
  ui = NS(started=True, CP=NS(carFingerprint=str(CAR.POLESTAR_2)), params=params, sm=route.sm)
  fills = []
  rl = NS(Color=lambda *a: a, Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_line_ex=lambda *a: None,
          draw_rectangle_rounded=lambda rect, r, n, color: fills.append(color[:3]), draw_rectangle_rounded_lines_ex=lambda *a: None)
  fonts = NS(measure=lambda *a: NS(width=1, height=1), draw=lambda *a: None)
  buttons = ProjectionTurnButtons(rl, ui, (1860, 1240), path=str(path), clock=lambda: route.now)
  buttons.suggestion.log = lambda event, **kw: route.log.append(kw)
  state = NS(alert=NS(size='none'))
  amber = (240, 176, 64)
  seen = []
  for _ in range(100):
    route.frame()
    route.log.clear()
    fills.clear()
    buttons.render(state, fonts, None)
    seen.append((fills[0] == amber, fills[1] == amber))
    assert not path.exists()
  assert not any(left for left, _ in seen)
  on = [right for _, right in seen[-40:]]
  assert .3 < sum(on) / len(on) < .7
  assert 3 <= sum(a != b for a, b in zip(on, on[1:], strict=False)) <= 40 * FRAME // BLINK_NS + 1

  x, y = buttons.rects[tr.RIGHT]
  for kind in ('down', 'up'):
    buttons.touch(kind, x + SIZE[0] / 2, y + 10, state)
  assert tr.read(str(path)).direction == tr.RIGHT
  assert route.log[-1]['what'] == 'tap' and route.log[-1]['suggested'] is True and route.log[-1]['distance'] < 40
  buttons.render(state, fonts, None)
  assert buttons.suggestion.shown == tr.NONE and fills[-1] == (111, 207, 155)


def test_gps_jitter_while_creeping_does_not_bring_back_an_answered_turn():
  route = Route(distance=40., speed=1., noise=5.)
  route.until(22.)
  route.tap(tr.RIGHT)
  route.run(1)
  route.request = None
  assert set(route.run(15)) == {tr.NONE}


def test_waits_for_the_active_button_before_blinking_the_next_turn():
  route = Route()
  route.until(20.)
  route.tap(tr.RIGHT)
  route.until(1.)
  route.turn_at(22., 'left')
  assert set(route.run(.5)) == {tr.NONE}
  route.request = None
  assert route.frame() == tr.LEFT
