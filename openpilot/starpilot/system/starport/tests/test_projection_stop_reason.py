import math
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.speed_limits.vision.observation import MODEL_ID
from openpilot.starpilot.system.starport import projection_stop_reason as sr
from openpilot.starpilot.system.starport.projection_stop_reason import CAR, LIGHT, SIGN, StopReason, planned_stop, read_signs

FRAME = 50_000_000
CLEAR = NS(present=False, dRel=0., vLead=0.)


def lead(distance, speed=0.):
  return NS(present=True, dRel=distance, vLead=speed)


class Drive:
  def __init__(self):
    self.why, self.now = StopReason(), 10**9

  def run(self, seconds, speed, car=CLEAR, stop=30., sign=False):
    out = []
    for _ in range(round(seconds * 20)):
      self.now += FRAME
      out.append(self.why.update(self.now, speed, car, stop, sign))
    return out


def test_light_is_what_is_left_after_road_speed():
  drive = Drive()
  drive.run(2, 12.)
  assert set(drive.run(2, 5.) + drive.run(60, 0.)) == {LIGHT}


def test_slow_places_are_not_lights():
  assert set(Drive().run(10, 3.)) == {None}
  drive = Drive()
  drive.run(2, 12.)
  assert drive.run((sr.ROAD_MEMORY_M + 4) / 4, 4.)[-1] is None


def test_no_guess_without_the_detectors():
  drive = Drive()
  assert set(drive.run(2, 12., sign=None)) == {None}
  assert set(drive.run(2, 12., car=None)[-20:]) == {None}


def test_sign_is_remembered_to_the_line_and_not_past_it():
  drive = Drive()
  drive.run(1, 8., sign=True)
  assert set(drive.run((sr.SIGN_MEMORY_M - 2) / 4, 4.) + drive.run(30, 0.)) == {SIGN}
  assert drive.run(2, 4.)[-1] is None


def test_sign_memory_survives_the_detector_going_quiet():
  drive = Drive()
  drive.run(1, 8., sign=True)
  assert set(drive.run(2, 4., sign=None)) == {SIGN}


@pytest.mark.parametrize('car,speed,stop,expected', [
  (lead(8.), 0., 0., CAR), (lead(30.), 10., 30., CAR), (lead(39.), 10., 30., CAR), (lead(41.), 10., 30., LIGHT), (lead(44.), 12., 30., CAR),
  (lead(46.), 12., 30., LIGHT),
  (lead(45.), 10., 90., LIGHT), (lead(18.), 1., 30., CAR), (lead(22.), 1., 30., LIGHT),
  (lead(8., 3.), 0., 0., LIGHT), (lead(8., 1.), 0., 0., CAR), (lead(20., 10.5), 10., 30., CAR), (lead(20., 12.), 10., 30., LIGHT),
  (lead(0.), 0., 30., LIGHT), (lead(-3.), 0., 30., LIGHT)])
def test_which_car_counts(car, speed, stop, expected):
  drive = Drive()
  drive.run(1, 10.)
  assert drive.run(1, speed, car, stop)[-1] == expected
  assert drive.why.road_m <= sr.ROAD_MEMORY_M


def test_car_comes_before_the_sign():
  drive = Drive()
  drive.run(1, 8., sign=True)
  assert drive.run(1, 4., lead(10.))[-1] == CAR
  assert drive.run(1, 0.)[-1] == SIGN


def test_does_not_flicker():
  drive = Drive()
  drive.run(1, 10.)
  assert {x for _ in range(20) for x in drive.run(.2, 0., lead(8.)) + drive.run(.2, 0.)} == {LIGHT}
  assert drive.run(.6, 0., lead(8.))[-1] == CAR


@pytest.mark.parametrize('gap', [sr.GAP_NS + 1, -1])
def test_gap_or_clock_jump_forgets(gap):
  drive = Drive()
  drive.run(1, 8., sign=True)
  drive.now += gap - FRAME
  assert drive.run(.05, 0.) == [None]


def test_bad_speed_forgets():
  drive = Drive()
  drive.run(1, 8., sign=True)
  assert drive.run(.05, math.nan) == [None]
  assert drive.run(.05, 0.) == [None]


def test_planned_stop():
  def model(v, x):
    return NS(velocity=NS(x=v), position=NS(x=x))

  assert planned_stop(model([9., 4., .5, 0.], [0., 10., 18., 19.])) == 18.
  assert planned_stop(model([9., 9.], [0., 40.])) == 40.
  assert planned_stop(model([], [])) == planned_stop(model([1.], [])) == planned_stop(model([0.], [-1.])) == planned_stop(model([0.], [math.nan])) == 0.


def sign_messages(confidences, *, age_ns=300_000_000, stream='road'):
  """What the sign detector publishes, stamped with this machine's real clocks."""
  now = time.monotonic_ns()
  boot = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))
  seen, service = now - age_ns, 'slcVisionObservation'
  stops = NS(status='valid', observedMonoTime=seen, validUntilMonoTime=seen + 1_500_000_000, cameraFrameEofBootTime=boot - age_ns, frameId=9,
             imageWidth=1344, imageHeight=760,
             detections=[NS(confidence=c, x1Pixels=900, y1Pixels=200, x2Pixels=950, y2Pixels=250) for c in confidences])

  class SM(dict):
    seen = valid = alive = {service: True}
    recv_frame = {service: 8}
    logMonoTime = {service: now - 1}
    recv_time = {service: (now - 1) / 1e9}
  return SM({service: NS(vision=NS(stopSigns=stops, producerSessionId='s', stream=stream, modelId=MODEL_ID, status='unknown')),
             'deviceState': NS(startedMonoTime=1)}), now


@pytest.mark.parametrize('confidences,expected', [([], False), ([.65], False), ([.71], True), ([.65, .85], True)])
def test_reads_the_real_message_with_the_real_clocks(confidences, expected):
  sm, now = sign_messages(confidences)
  assert read_signs(sm, now, 3) is expected


def test_old_or_early_signs_do_not_count():
  sm, now = sign_messages([.85], age_ns=1_600_000_000)
  assert read_signs(sm, now, 3) is None
  sm, now = sign_messages([.85])
  assert read_signs(sm, now, 8) is None


def test_boot_clock_offset(monkeypatch):
  """After a suspend the two clocks are far apart; the offset must be used."""
  from openpilot.starpilot.speed_limits.vision import observation
  sm, now = sign_messages([.85])
  sleep = 3600 * 10**9
  boot = time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))
  sm['slcVisionObservation'].vision.stopSigns.cameraFrameEofBootTime = boot + sleep - 300_000_000
  monkeypatch.setattr(observation, 'clock_pair_ns', lambda: (now, boot + sleep))
  assert read_signs(sm, now, 3) is True
  monkeypatch.setattr(observation, 'clock_pair_ns', lambda: None)
  assert read_signs(sm, now, 3) is None
