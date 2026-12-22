import math
import re
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.lateral import button_turn_assist as bta
from openpilot.starpilot.lateral import turn_request as tr
from openpilot.starpilot.lateral.model_turn_assist import ModelTurnAssist, TURN_LEAD_CAP

DRIVE, START = 1_000_000_000, 20_000_000_000
POLESTAR = NS(carFingerprint='POLESTAR_2')


def corner(side, start=1., radius=7.):
  """A planned path: straight for `start` meters, then a 90 degree arc."""
  xs, ys = [], []
  for i in range(33):
    s = i * .7
    a = min(max(s - start, 0.) / radius, math.pi / 2)
    rest = max(s - start - radius * math.pi / 2, 0.)
    xs.append(min(s, start) + radius * math.sin(a))
    ys.append(side * (radius * (1 - math.cos(a)) + rest))
  return xs, ys


class Rig:
  def __init__(self, tmp_path, cp=POLESTAR, **kwargs):
    self.path = str(tmp_path / 'request.json')
    self.assist = bta.ButtonTurnAssist(cp, self.path, **(kwargs or {'add_steering': True}))
    self.cs = NS(vEgo=2.5, aEgo=0., standstill=False, steeringPressed=False, steeringTorque=0., brakePressed=False,
                 leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False)
    self.cc = NS(latActive=True)
    self.now, self.curvature = START, 0.
    self.allowed, self.stopping, self.drive = True, False, DRIVE
    self.plan(1)

  def plan(self, side, **kwargs):
    x, y = corner(side, **kwargs) if side else ([i * .7 for i in range(33)], [0.] * 33)
    self.model = NS(position=NS(x=x, y=y), meta=NS(laneChangeState=0))

  def tap(self, side, drive=DRIVE):
    assert tr.write(side, drive, self.now, self.path)

  def frame(self, desired=0.):
    self.now += 10_000_000
    return self.assist.update(self.cs, self.cc, self.model, desired, self.curvature, allowed=self.allowed, stopping=self.stopping,
                              drive=self.drive, now_ns=self.now)

  def run(self, frames=20, desired=0.):
    return [self.frame(desired) for _ in range(frames)][-1]


@pytest.fixture
def rig(tmp_path):
  return Rig(tmp_path)


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_a_tap_steers_along_the_planned_turn(rig, side):
  rig.plan(side)
  assert rig.run() == 0.
  rig.tap(side)
  assert rig.run() * side > .02
  assert rig.run(desired=side * .01) * side > .02


@pytest.mark.parametrize('desired', (-.2, -.03, 0., .004, .2))
def test_without_a_tap_nothing_changes(rig, desired):
  for torque in (-20., 0., 20.):
    rig.cs.steeringPressed, rig.cs.steeringTorque = bool(torque), torque
    assert [rig.frame(desired) for _ in range(12)] == [desired] * 12


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_as_shipped_a_tap_adds_no_steering(tmp_path, side):
  rig = Rig(tmp_path)
  rig.assist = bta.ButtonTurnAssist(POLESTAR, rig.path)  # the way controlsd makes it
  rig.plan(side)
  rig.tap(side)
  for desired in (-.05, 0., side * .01, .2):
    assert [rig.frame(desired) for _ in range(20)] == [desired] * 20
  assert tr.current(DRIVE, rig.now, rig.path).direction == side  # the model still gets the tap


def test_other_cars_never_get_it(tmp_path):
  rig = Rig(tmp_path, NS(carFingerprint='VOLVO_XC40_RECHARGE'))
  rig.tap(tr.RIGHT)
  assert rig.run() == 0.


def test_a_tap_against_the_plan_or_with_no_planned_turn_does_nothing(rig):
  rig.plan(1)
  rig.tap(tr.LEFT)
  assert rig.run() == 0.
  rig.plan(0)
  rig.tap(tr.RIGHT)
  assert rig.run() == 0.


def test_it_never_reduces_or_reverses_what_the_model_asks(rig):
  rig.tap(tr.RIGHT)
  for desired in (-.05, 0., .01, .05, .15, .2):
    assert rig.run(desired=desired) >= desired
  assert rig.run(desired=-.05) == -.05
  assert rig.run(desired=.2) == .2


def test_added_steering_is_capped(rig):
  rig.plan(1, start=0., radius=2.)
  rig.tap(tr.RIGHT)
  assert 0 < rig.run(200) <= TURN_LEAD_CAP


@pytest.mark.parametrize('stop', ('allowed', 'latActive', 'standstill', 'nan', 'infinite speed'))
def test_a_hard_condition_ends_it_in_one_frame(rig, stop):
  rig.tap(tr.RIGHT)
  assert rig.run() > .02
  if stop == 'allowed':
    rig.allowed = False
  elif stop == 'latActive':
    rig.cc.latActive = False
  elif stop == 'standstill':
    rig.cs.standstill = True
  elif stop == 'nan':
    rig.model.position.y[5] = math.nan
  else:
    rig.cs.vEgo = math.inf
  assert rig.frame() == 0.


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_pushing_the_other_way_lets_go_at_once_and_pushing_along_keeps_it(rig, side):
  # raw torque on this car: positive is a push to the right
  rig.plan(side)
  rig.tap(side)
  before = rig.run()
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, 10. * side
  assert rig.run() * side >= before * side - 1e-6 > 0
  rig.cs.steeringTorque = -10. * side
  assert rig.frame() == 0.


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_resting_hands_do_not_cancel_it(rig, side):
  rig.plan(side)
  rig.tap(side)
  before = rig.run()
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, -4. * side
  assert rig.run() == pytest.approx(before) and before * side > 0


@pytest.mark.parametrize('why', ('brake', 'stopping', 'blindspot', 'request over', 'other drive'))
def test_a_soft_end_fades_out(rig, why):
  rig.tap(tr.RIGHT)
  before = rig.run()
  if why == 'brake':
    rig.cs.brakePressed = True
  elif why == 'stopping':
    rig.stopping = True
  elif why == 'blindspot':
    rig.cs.rightBlindspot = True
  elif why == 'request over':
    tr.clear(path=rig.path)
  else:
    rig.drive = DRIVE + 1
  outputs = [before] + [rig.frame() for _ in range(60)]
  steps = [a - b for a, b in zip(outputs, outputs[1:], strict=False)]
  assert max(steps) <= bta.RELEASE_RATE * DT_CTRL + 1e-9
  assert outputs[-1] == 0.


def test_the_takeover_that_ends_a_request_also_fades(rig):
  rig.tap(tr.RIGHT)
  before = rig.run()
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, 10.
  tr.clear(path=rig.path)
  assert 0 < rig.run(6) < before
  assert rig.run(60) == 0.


def test_it_works_at_tight_turn_speed_only_for_the_button(rig):
  view = NS(vEgo=2., aEgo=0., steeringPressed=False, steeringTorque=0., leftBlinker=False, rightBlinker=True)
  stock = ModelTurnAssist()
  assert stock.update(view, rig.model, rig.cc, 0.) == 0.
  rig.cs.vEgo = 2.
  rig.tap(tr.RIGHT)
  assert rig.run() > .02
  rig.cs.vEgo = 9.
  assert rig.run(60) == 0.


def test_replacing_a_tap_does_not_carry_over_the_old_side(rig):
  rig.tap(tr.RIGHT)
  assert rig.run() > .02
  rig.plan(-1)
  rig.tap(tr.LEFT)
  assert rig.run() < -.02


def test_controlsd_uses_it_after_the_model_and_before_the_limits():
  source = (Path(bta.__file__).parents[2] / 'selfdrive/controls/controlsd.py').read_text()
  call = source.index('button_turn_assist.update(')
  limits = source.index('self.desired_curvature, curvature_limited = clip_curvature(')
  assert source.index('new_desired_curvature = model_v2.action.desiredCurvature') < call < limits
  allowed = re.search(r'allowed=bool\((.*?)\),\n', source[call:], re.S).group(1)
  for condition in ('automatic_turn', 'turn_valid', "'modelV2', 'longitudinalPlan', 'deviceState'",
                    "not self.sm.valid['lateralManeuverPlan']", 'LaneChangeState.off'):
    assert condition in allowed


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_pushing_the_other_way_also_stops_the_fade(rig, side):
  rig.plan(side)
  rig.tap(side)
  assert rig.run() * side > .02
  tr.clear(path=rig.path)
  assert rig.run(6) * side > 0
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, -10. * side
  assert rig.frame() == 0.


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
def test_only_the_blind_spot_on_the_turning_side_blocks_it(rig, side):
  rig.plan(side)
  rig.tap(side)
  rig.cs.leftBlindspot, rig.cs.rightBlindspot = side == tr.RIGHT, side == tr.LEFT
  assert rig.run() * side > .02
  rig.cs.leftBlindspot, rig.cs.rightBlindspot = side == tr.LEFT, side == tr.RIGHT
  assert rig.run(60) == 0.


def test_an_assist_below_the_model_adds_nothing(rig, monkeypatch):
  rig.tap(tr.RIGHT)
  monkeypatch.setattr(rig.assist.assist, 'update', lambda cs, model, cc, desired, turn_admitted: desired - .05)
  assert rig.run(desired=.08) == .08


def test_the_old_side_never_outlasts_a_new_weaker_tap(rig, monkeypatch):
  rig.tap(tr.RIGHT)
  assert rig.run() > .02
  rig.tap(tr.LEFT)
  monkeypatch.setattr(rig.assist.assist, 'update', lambda cs, model, cc, desired, turn_admitted: desired - .005)
  assert rig.run(bta.READ_FRAMES) == pytest.approx(-.005)


@pytest.mark.parametrize('side', (tr.LEFT, tr.RIGHT))
@pytest.mark.parametrize('interrupted', (False, True))
def test_after_a_correction_it_stays_off_until_the_next_tap(rig, side, interrupted):
  rig.plan(side)
  rig.tap(side)
  assert rig.run() * side > .02
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, -7. * side
  assert rig.frame() == 0.
  rig.cs.steeringPressed, rig.cs.steeringTorque = False, 0.
  if interrupted:  # a stop or a steering dropout must not forget the correction
    rig.cs.standstill = True
    rig.frame()
    rig.cs.standstill = False
  assert rig.run(100) == 0.
  rig.tap(side)
  assert rig.run() * side > .02


def test_a_brief_firm_drag_only_pauses_it(rig):
  rig.tap(tr.RIGHT)
  assert rig.run() > .02
  rig.cs.steeringPressed, rig.cs.steeringTorque = True, -6.
  assert rig.frame() == 0.
  rig.cs.steeringPressed, rig.cs.steeringTorque = False, 0.
  assert rig.run() > .02
