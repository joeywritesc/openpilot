"""A cruise cancel reaches panda before carState: the withdrawal is the driver's cancel, not lost authority"""
from contextlib import ExitStack
from types import SimpleNamespace

import pytest
from opendbc.car import gen_empty_fingerprint
from opendbc.car.volvo.interface import CarInterface
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.tests import test_ioniq_availability as harness
from openpilot.starpilot.car.volvo.aol import CANCEL_ECHO_GRACE_NS, cancel_echo_pending

MISMATCH = log.OnroadEvent.EventName.controlsMismatch
SPA = ('POLESTAR_2',)  # this branch admits only the Polestar 2 (CMA)


def _state(cruise, available=None):
  state = car.CarState(canValid=True, gearShifter=car.CarState.GearShifter.drive, vEgo=12.)
  state.cruiseState.enabled = cruise
  state.cruiseState.available = cruise if available is None else available
  return state


def _drive(identity, cleanup):
  case = harness.IoniqAvailabilityTests(methodName="runTest")
  cleanup.callback(case.doCleanups)
  cleanup.enter_context(OpenpilotPrefix())
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False)
  sd, _, step = case._authority_callers(True, cp=cp, genuine_events=True)
  tick = 0
  def drive(*, cruise=True, allowed=True):
    nonlocal tick
    axis, state, command = step(tick, allowed=allowed, observed_state=_state(cruise))
    tick += 1
    return axis, state, command
  for _ in range(20):
    _, state, command = drive()
  assert state.enabled and command.latActive
  return sd, drive


@pytest.mark.parametrize('identity', SPA)
def test_cancel_seen_by_panda_one_step_first_is_an_ordinary_disengage(identity):
  with ExitStack() as cleanup:
    sd, drive = _drive(identity, cleanup)
    _, state, command = drive(allowed=False)  # panda already withdrew; carState still shows cruise on
    assert MISMATCH not in sd.events.names
    assert not command.latActive  # nothing is sent while panda withholds permission
    _, state, command = drive(cruise=False, allowed=False)
    assert MISMATCH not in sd.events.names
    assert not state.enabled and not command.latActive
    assert log.OnroadEvent.EventName.pcmDisable in sd.events.names


@pytest.mark.parametrize('identity', SPA)
def test_cancel_seen_by_both_in_the_same_step_is_unchanged(identity):
  with ExitStack() as cleanup:
    sd, drive = _drive(identity, cleanup)
    _, state, command = drive(cruise=False, allowed=False)
    assert MISMATCH not in sd.events.names
    assert not state.enabled and not command.latActive


@pytest.mark.parametrize('identity', SPA)
def test_withdrawal_without_a_cancel_is_still_lost_authority_after_the_grace(identity):
  """Without a cruise-off in carState it's a real loss of permission (e.g. a panda RX fault)."""
  with ExitStack() as cleanup:
    sd, drive = _drive(identity, cleanup)
    steps = CANCEL_ECHO_GRACE_NS // 10_000_000
    for _ in range(steps):
      _, state, command = drive(allowed=False)
      assert MISMATCH not in sd.events.names and not command.latActive
    _, state, command = drive(allowed=False)
    assert MISMATCH in sd.events.names
    assert not state.enabled and not command.latActive


def test_cancel_echo_scope():
  cp = CarInterface.get_params('POLESTAR_2', gen_empty_fingerprint(), [], False, False, False)
  native = SimpleNamespace(requestedLateral=True, lateralAllowed=False)
  state = _state(True)
  since = 1_000_000_000

  def pending(cp=cp, state=state, native=native, now=since):
    return cancel_echo_pending(cp, state, native, withdrawn_since_ns=since, now_ns=now)

  assert not pending()  # AOL marking is required
  cp.alternativeExperience = 32
  assert pending() and pending(now=since + CANCEL_ECHO_GRACE_NS - 1)
  assert not pending(now=since + CANCEL_ECHO_GRACE_NS)
  assert not pending(native=SimpleNamespace(requestedLateral=True, lateralAllowed=True))
  assert not pending(native=SimpleNamespace(requestedLateral=False, lateralAllowed=False))
  assert not pending(native=None)
  assert not pending(state=_state(False))  # carState already shows the cancel
  invalid = _state(True)
  invalid.canValid = False
  assert not pending(state=invalid)
  assert cancel_echo_pending(cp, state, native, withdrawn_since_ns=0, now_ns=since) is False

  other = CarInterface.get_params('POLESTAR_2', gen_empty_fingerprint(), [], False, False, False)
  other.alternativeExperience, other.brand = 32, 'hyundai'
  assert not pending(cp=other)


def test_cma_grace_needs_acc_still_on_in_carstate():
  """The Polestar reports cruiseState.available on every frame. With ACC off (AOL steering on the arm) a panda
  withdrawal is not a cancel echo, so it gets no grace."""
  cp = CarInterface.get_params('POLESTAR_2', gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = 32
  native = SimpleNamespace(requestedLateral=True, lateralAllowed=False)
  since = 1_000_000_000
  assert cancel_echo_pending(cp, _state(True, available=True), native, withdrawn_since_ns=since, now_ns=since)
  assert not cancel_echo_pending(cp, _state(False, available=True), native, withdrawn_since_ns=since, now_ns=since)
