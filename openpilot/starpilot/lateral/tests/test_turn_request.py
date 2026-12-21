import os
from types import SimpleNamespace as NS

import pytest

from opendbc.car import structs
from opendbc.car.volvo.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.starpilot.lateral import turn_request as tr
from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
from openpilot.starpilot.navigation.intent import TurnIntent
from openpilot.starpilot.system.starport.projection_turn_buttons import ProjectionTurnButtons, SIZE

START = 20_000_000_000
FRAME = 50_000_000
DRIVE = 1_000_000_000


class Rig:
  """TurnIntent as modeld runs it, 20 Hz, with a fake car."""
  def __init__(self, tmp_path, fingerprint=str(CAR.POLESTAR_2), enabled=True):
    self.path = str(tmp_path / "request.json")
    self.params = Params(str(tmp_path / "params"))
    self.params.put_bool(KEY, enabled, block=True)
    self.cp = structs.CarParams.new_message(carFingerprint=fingerprint, brand='volvo', steerControlType='angle')
    self.cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='volvo')]
    self.now = START
    self.cs = NS(canValid=True, canTimeout=False, gearShifter='drive', vEgo=5., standstill=False, steeringAngleDeg=0., steeringPressed=False,
                 leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)
    self.cc, self.plan = NS(latActive=True), NS(shouldStop=False, modelMonoTime=START)
    services = ('carState', 'carControl', 'deviceState', 'longitudinalPlan')

    class SM(dict):
      valid = dict.fromkeys(services, True)
      alive = dict(valid)
      logMonoTime = dict.fromkeys(services, START)
    self.sm = SM(carState=self.cs, carControl=self.cc, longitudinalPlan=self.plan, deviceState=NS(started=True, startedMonoTime=DRIVE))
    self.intent = TurnIntent(self.params, self.cp)
    self.intent.turn_request.path = self.path
    self.run(.1)

  def frame(self, model_stop=False, desire=log.Desire.none):
    self.now += FRAME
    self.sm.logMonoTime = dict.fromkeys(self.sm.logMonoTime, self.now)
    self.plan.modelMonoTime = self.now
    return self.intent.select(self.sm, self.now, desire, supported=True, model_stop=model_stop)

  def run(self, seconds, **kwargs):
    return [self.frame(**kwargs) for _ in range(round(seconds * 20))]

  def tap(self, direction, drive=DRIVE):
    assert tr.write(direction, drive, self.now, self.path)


@pytest.fixture
def rig(tmp_path):
  return Rig(tmp_path)


@pytest.mark.parametrize('direction,desire', [(tr.LEFT, log.Desire.turnLeft), (tr.RIGHT, log.Desire.turnRight)])
def test_tap_is_one_turn(rig, direction, desire):
  assert set(rig.run(1)) == {log.Desire.none}
  rig.tap(direction)
  assert set(rig.run(2)) == {desire}
  rig.cs.steeringAngleDeg = -200. * direction
  assert set(rig.run(3)) == {desire}
  rig.cs.steeringAngleDeg = 10.
  assert set(rig.run(2)) == {log.Desire.none}
  assert not os.path.exists(rig.path)


def test_never_touches_the_blinkers(rig):
  rig.tap(tr.LEFT)
  rig.run(1)
  assert rig.cs.leftBlinker is False and rig.cs.rightBlinker is False


def test_small_wheel_movement_does_not_end_it(rig):
  rig.tap(tr.LEFT)
  rig.run(.2)
  rig.cs.steeringAngleDeg = 40.
  rig.run(1)
  rig.cs.steeringAngleDeg = 0.
  assert set(rig.run(1)) == {log.Desire.turnLeft}


@pytest.mark.parametrize('previous', [200., -200.])
def test_tap_while_unwinding_the_previous_turn_is_for_the_next_one(rig, previous):
  rig.cs.steeringAngleDeg = previous
  rig.tap(tr.LEFT)
  for angle in (previous, previous * .6, previous * .3, 0., 0.):
    rig.cs.steeringAngleDeg = angle
    assert set(rig.run(.4)) == {log.Desire.turnLeft}
  rig.cs.steeringAngleDeg = 200.
  rig.run(2)
  rig.cs.steeringAngleDeg = 5.
  assert set(rig.run(1)) == {log.Desire.none}


def test_tap_while_still_winding_into_the_turn_ends_with_that_turn(rig):
  rig.cs.steeringAngleDeg = 100.
  rig.tap(tr.LEFT)
  rig.run(.2)
  rig.cs.steeringAngleDeg = 250.
  rig.run(1)
  rig.cs.steeringAngleDeg = 5.
  assert set(rig.run(1)) == {log.Desire.none}


def test_off_setting_ignores_taps(tmp_path):
  rig = Rig(tmp_path, enabled=False)
  rig.tap(tr.LEFT)
  assert set(rig.run(2)) == {log.Desire.none}


def test_other_cars_ignore_taps(tmp_path):
  rig = Rig(tmp_path, fingerprint=next(str(c) for c in CAR if c != CAR.POLESTAR_2))
  rig.tap(tr.LEFT)
  assert set(rig.run(1)) == {log.Desire.none}


@pytest.mark.parametrize('setup', [
  lambda r: setattr(r.cs, 'steeringPressed', True), lambda r: setattr(r.cc, 'latActive', False),
  lambda r: setattr(r.cs, 'leftBlinker', True) or setattr(r.cs, 'rightBlinker', True), lambda r: setattr(r.cs, 'gearShifter', 'reverse')])
def test_takeover_steering_off_blinker_and_gear_end_it(rig, setup):
  rig.tap(tr.LEFT)
  rig.run(1)
  before = rig.cs.steeringPressed, rig.cc.latActive, rig.cs.leftBlinker, rig.cs.rightBlinker, rig.cs.gearShifter
  setup(rig)
  rig.run(1.2)
  assert not os.path.exists(rig.path)
  rig.cs.steeringPressed, rig.cc.latActive, rig.cs.leftBlinker, rig.cs.rightBlinker, rig.cs.gearShifter = before
  assert set(rig.run(1)) == {log.Desire.none}


def test_brief_hand_on_wheel_keeps_it(rig):
  rig.tap(tr.LEFT)
  rig.cs.steeringPressed = True
  rig.run(.5)
  rig.cs.steeringPressed = False
  assert rig.run(1)[-1] == log.Desire.turnLeft


def test_timeout_only_counts_while_slow_and_moving(rig):
  rig.tap(tr.LEFT)
  assert set(rig.run(tr.MAX_TURN_S - .5)) == {log.Desire.turnLeft}
  assert rig.run(1)[-1] == log.Desire.none
  assert not os.path.exists(rig.path)


def test_fast_does_nothing_then_works_once_slow(rig):
  rig.cs.vEgo = 15.
  rig.tap(tr.RIGHT)
  assert set(rig.run(tr.MAX_TURN_S + 2)) == {log.Desire.none}
  rig.cs.vEgo = 5.
  assert rig.run(.2)[-1] == log.Desire.turnRight


def test_tap_survives_a_red_light(rig):
  """latActive can drop at a standstill, hands may rest on the wheel, and the wait can be long."""
  rig.tap(tr.LEFT)
  rig.cs.standstill, rig.cs.vEgo, rig.cc.latActive, rig.cs.steeringPressed = True, 0., False, True
  assert set(rig.run(25)) == {log.Desire.none}
  rig.cs.standstill, rig.cs.vEgo, rig.cc.latActive, rig.cs.steeringPressed = False, 3., True, False
  assert rig.run(.2)[-1] == log.Desire.turnLeft


def test_holds_off_while_the_model_wants_to_stop(rig):
  rig.tap(tr.LEFT)
  assert set(rig.run(1, model_stop=True)) == {log.Desire.none}


def test_too_old_or_another_drive(rig):
  rig.tap(tr.LEFT, drive=DRIVE + 1)
  assert set(rig.run(1)) == {log.Desire.none}
  rig.cs.vEgo = 15.
  rig.tap(tr.LEFT)
  rig.run(tr.MAX_AGE_NS / 1e9 + 1)
  rig.cs.vEgo = 5.
  assert set(rig.run(1)) == {log.Desire.none}
  assert not os.path.exists(rig.path)


def test_clear_keeps_a_newer_tap(rig):
  rig.tap(tr.LEFT)
  old = tr.read(rig.path)
  rig.tap(tr.RIGHT)
  tr.clear(old, rig.path)
  assert tr.read(rig.path).direction == tr.RIGHT


@pytest.mark.parametrize('raw', [b'', b'{', b'[]', b'null', b'{"id":"a","direction":0,"drive":1000000000,"pressed_ns":20000000000}',
  b'{"id":"a","direction":true,"drive":1000000000,"pressed_ns":20000000000}', b'x' * 1000])
def test_bad_file_is_no_request(rig, raw):
  with open(rig.path, 'wb') as f:
    f.write(raw)
  assert set(rig.run(.5)) == {log.Desire.none}


class Screen:
  def __init__(self, rig):
    self.rig = rig
    self.ui = NS(started=True, CP=rig.cp, params=rig.params, sm={'deviceState': NS(startedMonoTime=DRIVE)})
    self.state = NS(alert=NS(size='none'))
    self.buttons = ProjectionTurnButtons(None, self.ui, (1860, 1240), path=rig.path, clock=lambda: rig.now)

  def tap(self, direction, dx=0):
    x, y = self.buttons.rects[direction]
    x, y = x + SIZE[0] / 2, y + SIZE[1] / 2
    return self.buttons.touch('down', x, y, self.state), self.buttons.touch('up', x + dx, y, self.state)


def test_screen_tap_reaches_the_model_and_second_tap_cancels(rig):
  screen = Screen(rig)
  assert screen.tap(tr.LEFT) == (True, True)
  assert set(rig.run(.5)) == {log.Desire.turnLeft}
  screen.tap(tr.RIGHT)
  assert set(rig.run(.5)) == {log.Desire.turnRight}
  screen.tap(tr.RIGHT)
  assert set(rig.run(.5)) == {log.Desire.none}


def test_screen_drag_miss_and_cancel_do_nothing(rig):
  screen = Screen(rig)
  screen.tap(tr.LEFT, dx=60)
  assert screen.buttons.touch('down', 930, 100, screen.state) is False
  x, y = screen.buttons.rects[tr.LEFT]
  screen.buttons.touch('down', x + 5, y + 5, screen.state)
  assert screen.buttons.touch('cancel', 0, 0, screen.state) is True
  assert screen.buttons.touch('up', x + 5, y + 5, screen.state) is False
  assert not os.path.exists(rig.path)


@pytest.mark.parametrize('hide', ['setting', 'car', 'offroad', 'alert'])
def test_screen_hidden_when_not_usable(tmp_path, hide):
  rig = Rig(tmp_path, enabled=hide != 'setting', fingerprint='OTHER' if hide == 'car' else str(CAR.POLESTAR_2))
  screen = Screen(rig)
  screen.ui.started = hide != 'offroad'
  screen.state.alert.size = 'full' if hide == 'alert' else 'none'
  assert screen.buttons.visible(screen.state) is False
  assert screen.tap(tr.LEFT) == (False, False)
  assert not os.path.exists(rig.path)


@pytest.mark.parametrize('setup,reason', [
  (lambda r: setattr(r.cs, 'steeringPressed', True), 'takeover'), (lambda r: setattr(r.cc, 'latActive', False), 'steering off'),
  (lambda r: tr.clear(path=r.path), 'cancelled or expired'), (lambda r: setattr(r.cs, 'gearShifter', 'reverse'), 'gear')])
def test_end_is_logged_once_with_the_reason(rig, monkeypatch, setup, reason):
  seen = []
  monkeypatch.setattr(tr.cloudlog, 'event', lambda event, **kw: seen.append((event, kw['reason'], kw['direction'])))
  rig.tap(tr.LEFT)
  rig.run(.5)
  setup(rig)
  rig.run(2)
  assert seen == [('turnRequestEnd', reason, 'left')]
