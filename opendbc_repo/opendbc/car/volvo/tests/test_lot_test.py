"""Test-only lot steering (lot_test.py): inert without the on-device script, and every gate falls back to
openpilot's own steering target."""
import math
import os

import pytest
from opendbc.car.volvo import lot_test as lt
from opendbc.car.volvo.lot_test import LotTest
from opendbc.car.volvo.tests.test_cma_angle_error import Controller


class Clock:
  def __init__(self, t=1000.):
    self.t = t

  def __call__(self):
    return self.t


@pytest.fixture
def target(tmp_path):
  path = tmp_path / "angle"
  clock = Clock()

  def write(value):
    path.write_text(f"{value}\n")
    os.utime(path, (clock.t, clock.t))

  t = LotTest(path=str(path), now=clock)
  return t, write, path, clock


def active(t, v_ego=3., brake=False, overriding=False):
  assert t.poll()
  return t.gate(v_ego, brake, overriding)


def test_no_file_is_inert(target):
  t, _, _, _ = target
  assert not t.poll()


def test_fresh_file_gives_the_target(target):
  t, write, _, _ = target
  write(90)
  assert active(t) == 90.


def test_stale_file_is_ignored(target):
  t, write, _, clock = target
  write(90)
  clock.t += lt.STALE_S + 0.01
  assert not t.poll()


def test_heartbeat_is_reread_every_read_every_frames(target):
  t, write, _, clock = target
  write(90)
  assert t.poll()
  clock.t += lt.STALE_S + 0.01  # the script died
  for _ in range(lt.READ_EVERY - 1):
    assert t.poll()  # cached until the next read
  assert not t.poll()


@pytest.mark.parametrize("kwargs", [dict(brake=True), dict(overriding=True), dict(v_ego=lt.MAX_SPEED + 0.1)])
def test_brake_override_and_speed_abort_and_stay_aborted(target, kwargs):
  t, write, path, _ = target
  write(90)
  assert active(t, **kwargs) is None
  assert active(t) is None  # latched while the script keeps running
  path.unlink()
  for _ in range(lt.READ_EVERY):
    t.poll()
  write(90)
  for _ in range(lt.READ_EVERY - 1):
    t.poll()
  assert active(t) == 90.  # a fresh run starts clean


def test_max_speed_itself_is_allowed(target):
  t, write, _, _ = target
  write(90)
  assert active(t, v_ego=lt.MAX_SPEED) == 90.


@pytest.mark.parametrize("value,expected", [(1000, lt.MAX_ANGLE), (-1000, -lt.MAX_ANGLE), (-400, -400.)])
def test_target_is_clipped(target, value, expected):
  t, write, _, _ = target
  write(value)
  assert active(t) == expected


@pytest.mark.parametrize("text", ["nan", "inf", "-inf", "abc", ""])
def test_garbage_is_ignored(target, text):
  t, _, path, clock = target
  path.write_text(text)
  os.utime(path, (clock.t, clock.t))
  assert not t.poll()


def lot_controller(tmp_path, angle=None, brake=False):
  c = Controller()
  path = tmp_path / "angle"
  if angle is not None:
    path.write_text(str(angle))
  c.controller.lot_test = LotTest(path=str(path))
  c.cs.out.brakePressed = brake
  return c


def test_controller_steers_normally_without_the_script(tmp_path):
  with_lot, plain = lot_controller(tmp_path), Controller()
  for _ in range(50):
    with_lot.step(target=20., speed=3.)
    plain.step(target=20., speed=3.)
  assert with_lot.controller.apply_angle_last == plain.controller.apply_angle_last > 0


def test_controller_follows_the_lot_target_through_its_limits(tmp_path):
  c = lot_controller(tmp_path, angle=-120)
  angles = []
  for _ in range(100):
    error = c.step(target=20., speed=3.)  # the model wants +20, the test holds -120; the wheel stays at 0
    angles.append(c.controller.apply_angle_last)
    assert abs(angles[-1]) <= error + 1e-6  # the angle error cap still applies to the lot target
  assert angles[-1] < 0
  assert abs(angles[-1]) < 120  # never reaches the target while the wheel doesn't move
  assert all(abs(a) <= abs(b) + 1e-6 for a, b in zip(angles, angles[1:], strict=False))  # still rate limited, no jump


def test_controller_ignores_the_lot_target_on_brake(tmp_path):
  c = lot_controller(tmp_path, angle=-120, brake=True)
  for _ in range(50):
    c.step(target=20., speed=3.)
  assert c.controller.apply_angle_last > 0


def test_controller_ignores_the_lot_target_when_not_steering(tmp_path):
  c = lot_controller(tmp_path, angle=-120)
  for _ in range(50):
    c.step(target=0., speed=3., lat_active=False)
  assert not math.isclose(c.controller.apply_angle_last, -120)
