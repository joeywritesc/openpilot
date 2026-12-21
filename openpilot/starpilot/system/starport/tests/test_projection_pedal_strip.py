from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.system.starport import projection_pedal_strip as ps
from openpilot.starpilot.system.starport.projection_pedal_strip import ACCELERATE, BRAKE, HOLD, STOP, PedalHint, ProjectionPedalStrip, planned_speed

FRAME = 50_000_000


class Feed:
  def __init__(self):
    self.hint, self.now = PedalHint(), 10**9

  def run(self, seconds, accel, stop=False, still=False, plan=0.):
    out = []
    for _ in range(round(seconds * 20)):
      self.now += FRAME
      out.append(self.hint.update(self.now, accel, stop, still, plan))
    return out


@pytest.mark.parametrize('accel,stop,label', [(0., False, HOLD), (-1., False, BRAKE), (1., False, ACCELERATE), (0., True, STOP), (1., True, STOP)])
def test_labels(accel, stop, label):
  assert set(Feed().run(2, accel, stop)) == {label}


def test_braking_shows_quickly_even_right_after_a_change():
  feed = Feed()
  feed.run(3, 0.)
  feed.run(.3, 1.5)
  assert feed.hint.label == ACCELERATE
  assert BRAKE in feed.run(.5, -2.)
  assert feed.run(.05, -2., stop=True) == [STOP]


def test_calmer_label_waits():
  feed = Feed()
  feed.run(.1, -2.)
  out = feed.run(3, 0.)
  assert set(out[:20]) == {BRAKE} and out[-1] == HOLD


def test_no_flicker_around_a_threshold():
  feed = Feed()
  feed.run(2, -1.)
  out = [x for _ in range(20) for x in feed.run(.5, -.3) + feed.run(.5, -.6)]
  assert set(out) == {BRAKE}
  feed = Feed()
  feed.run(2, 1.)
  assert {x for _ in range(20) for x in feed.run(.5, .25) + feed.run(.5, .5)} == {ACCELERATE}


def test_one_noisy_frame_is_ignored():
  feed = Feed()
  feed.run(2, 0.)
  assert set(feed.run(.05, -1.5) + feed.run(1, 0.)) == {HOLD}


def test_stop_then_go():
  feed = Feed()
  assert set(feed.run(5, 0., stop=True)) == {STOP}
  out = feed.run(1, 1.)
  assert out[-1] == ACCELERATE and BRAKE not in out


@pytest.mark.parametrize('gap', [ps.GAP_S + .1, -.1])
def test_gap_or_clock_jump_starts_over(gap):
  feed = Feed()
  feed.run(.2, -2.)
  feed.now += round(gap * 1e9)
  assert feed.run(.05, 0.) == [HOLD]


def test_bad_number_shows_nothing():
  assert Feed().run(.05, float('nan')) == [None]
  assert Feed().run(.05, 0., still=True, plan=float('nan')) == [None]


class Graphics:
  def __init__(self):
    self.calls = 0

  Color = Rectangle = staticmethod(lambda *a: a)

  def draw_rectangle_rounded(self, *_):
    self.calls += 1


def strip(messages):
  sm = NS(logMonoTime={'modelV2': 10**9})
  ui = NS(sm=sm, started_frame=3)
  words = []
  fonts = NS(measure=lambda text, role, size: NS(width=10, height=10), draw=lambda text, *a: words.append(text))
  asked = []

  def message(source, service, now_ns, *, after_frame):
    asked.append((source is sm, service, now_ns, after_frame))
    return messages.get(service)
  return ProjectionPedalStrip(Graphics(), ui, (1860, 1240), message, clock=lambda: 77), fonts, words, asked


PLAN = NS(t=[0., 1., 2.9, 3.2, 5.], x=[0., .2, 1., 2., 4.])
GOOD = {'modelV2': NS(action=NS(desiredAcceleration=-2., shouldStop=False), velocity=PLAN), 'carState': NS(standstill=False)}


def test_stopped_and_the_plan_picks_up():
  feed = Feed()
  assert set(feed.run(5, 0., stop=True, still=True, plan=.1)) == {STOP}
  assert set(feed.run(1, 0., stop=True, still=True, plan=2.)) == {ACCELERATE}
  assert set(feed.run(1, 0., stop=True, still=True, plan=1.)) == {ACCELERATE}
  assert feed.run(.05, 0., stop=True, still=True, plan=.2) == [STOP]


def test_hold_and_accelerate_swap_quickly_but_not_every_frame():
  feed = Feed()
  feed.run(1, 0.)
  assert ACCELERATE in feed.run(.6, 2.)
  out = [x for _ in range(20) for x in feed.run(.05, 0., still=True, plan=2.) + feed.run(.05, 0., still=True)]
  assert sum(a != b for a, b in zip(out, out[1:], strict=False)) <= 7


def test_plan_only_decides_at_a_standstill():
  assert set(Feed().run(2, -2., stop=True, plan=5.)) == {STOP}


def test_planned_speed():
  assert planned_speed(PLAN) == 2.
  assert planned_speed(NS(t=[], x=[])) == planned_speed(NS(t=[4.], x=[])) == planned_speed(NS(t=[1.], x=[9.])) == 0.


def test_strip_says_accelerate_when_the_plan_pulls_away():
  view, fonts, words, _ = strip({'modelV2': NS(action=NS(desiredAcceleration=0., shouldStop=True), velocity=PLAN), 'carState': NS(standstill=True)})
  view.render(True, fonts, None)
  assert words == ['MODEL', ACCELERATE]


def test_draws_the_label_from_current_data():
  view, fonts, words, asked = strip(GOOD)
  view.render(True, fonts, None)
  assert words == ['MODEL', BRAKE]
  assert asked == [(True, 'modelV2', 77, 3), (True, 'carState', 77, 3)]
  assert view.x + ps.SIZE[0] / 2 == 930


@pytest.mark.parametrize('missing', ['modelV2', 'carState'])
def test_missing_or_hidden_draws_nothing(missing):
  view, fonts, words, _ = strip({k: v for k, v in GOOD.items() if k != missing})
  view.render(True, fonts, None)
  assert words == [] and view.rl.calls == 0
  view, fonts, words, asked = strip(GOOD)
  view.render(False, fonts, None)
  assert words == [] and asked == [] and view.hint.label is None
