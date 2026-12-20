"""CmaAolTap, the host twin of the panda's double tap arm (volvo_cma_aol.h). 100 Hz frames."""
from opendbc.car.volvo.carstate import CMA_AOL_TAP_WINDOW_FRAMES, CmaAolTap


def run(tap, cruise, frames, park=False):
  out = False
  for _ in range(frames):
    out = tap.update(cruise, park)
  return out


def armed_tap():
  tap = CmaAolTap()
  run(tap, False, 10)
  run(tap, True, 20)
  assert run(tap, False, 1)
  return tap


def test_quick_tap_arms_and_holds():
  tap = armed_tap()
  assert run(tap, False, 1000)


def test_window_edge():
  for on_frames, armed in ((CMA_AOL_TAP_WINDOW_FRAMES, True), (CMA_AOL_TAP_WINDOW_FRAMES + 1, False), (200, False)):
    tap = CmaAolTap()
    run(tap, False, 10)
    run(tap, True, on_frames)
    assert run(tap, False, 1) == armed, on_frames


def test_cruise_on_at_start_is_no_tap():
  tap = CmaAolTap()
  run(tap, True, 5)
  assert not run(tap, False, 1)


def test_next_engage_disarms_and_its_cancel_does_not_rearm():
  tap = armed_tap()
  assert not run(tap, True, 10)
  assert not run(tap, False, 1)


def test_park_disarms_and_drive_does_not_rearm():
  tap = armed_tap()
  assert not run(tap, False, 1, park=True)
  assert not run(tap, False, 10)
