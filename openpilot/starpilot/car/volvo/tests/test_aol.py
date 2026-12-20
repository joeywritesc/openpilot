"""Volvo AOL: admission only for the exact V60 and Polestar 2 profiles, intent follows the car's state."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from opendbc.car import structs
from opendbc.car.volvo.interface import CarInterface
from opendbc.car.volvo.values import CAR
from openpilot.starpilot.aol.intent import AOL_TOGGLE, ButtonType, read_settings
from openpilot.starpilot.car.volvo import aol


def params(identity=CAR.VOLVO_V60, alternative=32):
  cp = CarInterface.get_non_essential_params(identity)
  cp.alternativeExperience = alternative
  return cp


def test_only_the_v60_and_polestar_2_are_admitted():
  for identity in (CAR.VOLVO_V60, CAR.POLESTAR_2):
    assert aol.qualified(params(identity), marked_only=True)
    assert aol.qualified(params(identity, alternative=0)) and not aol.qualified(params(identity, alternative=0), marked_only=True)
    assert aol.policy_for(params(identity)).intent_supported
  for identity in (CAR.VOLVO_V40, CAR.VOLVO_XC40_RECHARGE, CAR.VOLVO_S60_RECHARGE):
    assert not aol.qualified(params(identity))
    assert not aol.policy_for(params(identity)).intent_supported
  assert aol.qualified_eucd(params()) and not aol.qualified_cma(params())
  assert aol.qualified_cma(params(CAR.POLESTAR_2)) and not aol.qualified_eucd(params(CAR.POLESTAR_2))


def test_polestar_2_needs_its_own_safety_param():
  cp = params(CAR.POLESTAR_2)
  cp.safetyConfigs[0].safetyParam = 8
  assert not aol.qualified(cp)
  cp = params(CAR.POLESTAR_2)
  cp.openpilotLongitudinalControl = True
  assert not aol.qualified(cp)


def test_exact_native_profile():
  model = int(structs.CarParams.SafetyModel.volvo)
  assert aol.native_profile_supported(model, 8)
  assert aol.native_profile_supported(model, 0)
  for param in (1, 2, 4, 5):
    assert not aol.native_profile_supported(model, param)
  assert not aol.native_profile_supported(model + 1, 8)
  assert aol.native_accepts_cp(params(), model, 8)
  assert not aol.native_accepts_cp(params(alternative=0), model, 8)
  assert not aol.native_accepts_cp(params(), model, 0), "a V60 never takes the CMA profile"
  assert aol.native_accepts_cp(params(CAR.POLESTAR_2), model, 0)
  assert not aol.native_accepts_cp(params(CAR.POLESTAR_2), model, 8), "a Polestar never takes the EUCD profile"
  assert not aol.native_accepts_cp(params(CAR.POLESTAR_2, alternative=0), model, 0)


@pytest.mark.parametrize('kwargs, restricted', [
  ({'gearShifter': structs.CarState.GearShifter.drive}, False),
  ({'gearShifter': structs.CarState.GearShifter.reverse}, True),
  ({'gearShifter': structs.CarState.GearShifter.drive, 'steerFaultTemporary': True}, True),
])
def test_temporary_restriction(kwargs, restricted):
  assert aol.temporary_restriction(params(), structs.CarState(canValid=True, **kwargs)) == restricted


def test_native_observation_waits_then_times_out():
  native = SimpleNamespace(requestedLateral=True, lateralAllowed=False)
  common = {'latched': True, 'panda_ready': True, 'restricted': False}
  assert aol.native_observation(native, now_ns=1, pending_since_ns=0, **common) == (1, False, False)
  assert aol.native_observation(native, now_ns=200_000_001, pending_since_ns=1, **common) == (1, False, True)
  assert aol.native_observation(None, now_ns=1, pending_since_ns=0, **common)[1]


class FakeParams:
  def get_param_path(self, key):
    return '/nonexistent/' + key

  def get_bool(self, key, **kwargs):
    return key == 'AlwaysOnLateral'

  def get(self, key, **kwargs):
    return None


def intent(lkas_action):
  return aol.VolvoEucdCardIntent(replace(read_settings(FakeParams()), lkas_action=lkas_action))


def step(card, *, available=False, lka=False, enabled=False, press=False, cancel=False):
  card.observe_vehicle_state(SimpleNamespace(eucd_lka_on=lka))
  state = structs.CarState(canValid=True, gearShifter=structs.CarState.GearShifter.drive)
  state.cruiseState.available = available
  state.cruiseState.enabled = enabled
  if press:
    state.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)]
  if cancel:
    state.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  card.update(state.as_reader(), fault_active=False, native_rejection_ns=0, now_ns=1, standard_enabled=False)
  return card.allowed_latch


def test_lkas_mapped_follows_the_lka_not_the_cruise():
  card = intent(AOL_TOGGLE)
  assert step(card, available=False, lka=True)
  assert not step(card, available=True, lka=False)
  assert step(card, available=True, lka=True)


def test_lka_pause_ends_with_the_next_engage():
  card = intent(AOL_TOGGLE)
  common = {'available': True}
  step(card, enabled=True, lka=True, **common)
  assert not card.pause_lateral
  step(card, enabled=True, lka=False, press=True, **common)  # LKA off while engaged pauses steering
  assert card.pause_lateral
  step(card, enabled=True, lka=False, **common)
  assert card.pause_lateral
  step(card, enabled=False, lka=False, **common)  # still paused with the ACC off
  assert card.pause_lateral
  step(card, enabled=True, lka=False, **common)  # the next engage steers again
  assert not card.pause_lateral


def test_lka_back_on_resumes_a_paused_steering():
  card = intent(AOL_TOGGLE)
  step(card, available=True, enabled=True, lka=True)
  step(card, available=True, enabled=True, lka=False, press=True)
  assert step(card, available=True, enabled=True, lka=True, press=True)
  assert not card.pause_lateral


def test_lka_off_while_not_engaged_is_no_pause():
  card = intent(AOL_TOGGLE)
  step(card, available=True, lka=True)
  assert not step(card, available=True, lka=False, press=True)
  assert not card.pause_lateral


def test_lka_off_engage_steers_with_the_latch_until_the_lka_pauses():
  # Route 00000007, 296 s: LKA off and ACC engaged steered with the AOL latch off, so the frame was pink
  card = intent(AOL_TOGGLE)
  assert not step(card, available=True, lka=False)
  assert step(card, available=True, enabled=True, lka=False)  # engaged: steering, latch on
  assert not step(card, available=True, lka=False)  # ACC off with the LKA off: no AOL
  assert step(card, available=True, enabled=True, lka=False)
  step(card, available=True, enabled=True, lka=True, press=True)  # LKA on: still steering
  assert step(card, available=True, enabled=True, lka=True)
  assert not step(card, available=True, enabled=True, lka=False, press=True)  # LKA off pauses
  assert card.pause_lateral


def test_onoff_cancel_keeps_aol_with_the_lka_on():
  # The driver's On/Off is reported as cancel: it ends the ACC engagement, the LKA still owns AOL
  card = intent(AOL_TOGGLE)
  assert step(card, available=True, enabled=True, lka=True)
  assert step(card, available=True, enabled=True, lka=True, cancel=True)
  assert step(card, available=True, enabled=False, lka=True)
  card = intent(AOL_TOGGLE)
  assert step(card, available=True, enabled=True, lka=False)
  assert not step(card, available=True, enabled=False, lka=False, cancel=True)  # LKA off: no AOL once disengaged


def test_lkas_unmapped_follows_the_acc_main():
  card = intent(0)
  assert not step(card, available=False, lka=True)
  assert step(card, available=True, lka=False)
  assert not step(card, available=False, lka=False)


# --- Polestar 2 (CMA): double tap ---

def cma_intent(enabled=True):
  settings = read_settings(FakeParams())
  return aol.VolvoCmaCardIntent(replace(settings, enabled=enabled))


def cma_step(card, *, armed=False, enabled=False, steer_fault=False, fault_active=False):
  card.observe_vehicle_state(SimpleNamespace(cma_aol_armed=armed))
  state = structs.CarState(canValid=True, gearShifter=structs.CarState.GearShifter.drive, steerFaultPermanent=steer_fault)
  state.cruiseState.available = True  # CMA reports available on every frame, never the arm
  state.cruiseState.enabled = enabled
  card.update(state.as_reader(), fault_active=fault_active, native_rejection_ns=0, now_ns=1, standard_enabled=False)
  return card.allowed_latch


def test_create_intent_picks_the_platform():
  settings = read_settings(FakeParams())
  assert isinstance(aol.create_intent(params(CAR.POLESTAR_2), settings), aol.VolvoCmaCardIntent)
  assert isinstance(aol.create_intent(params(), settings), aol.VolvoEucdCardIntent)


def test_cma_latch_follows_the_arm_not_cruise_available():
  card = cma_intent()
  assert not cma_step(card)
  assert cma_step(card, armed=True)
  assert cma_step(card, armed=True)
  assert not cma_step(card, armed=False)
  assert card.latch_clear_reason == 'vehicle_state_off'


def test_cma_engaged_without_the_arm_is_no_latch():
  card = cma_intent()
  assert not cma_step(card, enabled=True)


def test_cma_aol_setting_off_never_latches():
  card = cma_intent(enabled=False)
  assert not cma_step(card, armed=True)


def test_cma_permanent_steer_fault_blocks_the_latch():
  card = cma_intent()
  assert not cma_step(card, armed=True, steer_fault=True)


def test_cma_fault_while_armed_needs_a_fresh_double_tap():
  """The panda drops its arm on an RX fault; carState's twin can't see that, so the host waits for a new tap."""
  card = cma_intent()
  assert cma_step(card, armed=True)
  assert not cma_step(card, armed=True, fault_active=True)
  assert not cma_step(card, armed=True)  # fault cleared, still the old arm
  assert not cma_step(card, armed=False)  # driver taps: the old arm ends...
  assert cma_step(card, armed=True)  # ...and the fresh one latches
