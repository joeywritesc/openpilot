"""Recording build: every FlexRay frame reaches the log, nothing is ever injected. A pretend box answers the real session."""
import dataclasses

import pytest

from opendbc.car import flexray_box as fb
from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG

BUS = FLEXRAY_BOX_CONFIG.bus


class Box:
  def __init__(self, fast=True):
    self.fast, self.rate, self.mode, self.counter, self.cmds, self.modes = fast, 0, 0, 0, [], []

  def take(self, dat):
    cmd, seq, a = dat[1], dat[2], dat[4:4 + dat[3]]
    self.cmds.append(cmd)
    reply, extra = b"", []
    if cmd == fb.CMD_SUBSCRIBE:
      self.mode = a[0]
      self.modes.append((a[0], self.rate))
    elif cmd == fb.CMD_SET_DATA_RATE and self.fast:
      self.rate = a[0]
    elif cmd == fb.CMD_GET_INVENTORY:
      extra = [(fb.CANID_INVENTORY, fb.build_inventory(a[0], []), BUS)]
      reply = bytes(4)
    return extra + [(fb.CANID_CMD_ACK, bytes([cmd, seq, 0]) + reply + bytes(8), BUS)]

  def beat(self):
    self.counter = (self.counter + 1) & 0xF
    return (fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, mitm=True, fr_active=True,
                                                   forward_all=self.mode == 1, data_rate=self.rate), BUS)


def run(config, box, seconds=60, want_injector=True, slow_at=None):
  session, monitor, out = fb.FlexRayBoxSession(config), fb.FlexRayBoxMonitor(BUS), []
  for f in range(seconds * 100):
    if f == slow_at:
      box.rate, box.fast = 0, False
    frames = out + ([box.beat()] if f % 100 == 0 else [])
    monitor.update([(f * 10_000_000 + 1, frames)])
    out = []
    for addr, dat, _ in session.update(f, monitor, want_injector):
      if addr == fb.CANID_CMD:
        out += box.take(dat)
  return session


def test_everything_is_forwarded_once_the_link_is_fast():
  box = Box()
  run(FLEXRAY_BOX_CONFIG, box)
  assert box.modes == [(fb.SUB_MODE_REPLACE, 0), (fb.SUB_MODE_ALL, 1)]


def test_never_injects_even_if_asked():
  box = Box()
  run(FLEXRAY_BOX_CONFIG, box, want_injector=True)
  assert fb.CMD_INJECTOR_ENABLE not in box.cmds and fb.CMD_CHANNEL_CONFIGURE not in box.cmds


def test_slow_link_keeps_the_usual_frames():
  box = Box(fast=False)
  run(FLEXRAY_BOX_CONFIG, box)
  assert box.modes == [(fb.SUB_MODE_REPLACE, 0)]


def test_falls_back_to_the_usual_frames_if_the_link_slows_down():
  box = Box()
  run(FLEXRAY_BOX_CONFIG, box, slow_at=3000)
  assert box.modes[1] == (fb.SUB_MODE_ALL, 1) and box.mode == fb.SUB_MODE_REPLACE


def test_a_normal_build_is_unchanged():
  box = Box()
  run(dataclasses.replace(FLEXRAY_BOX_CONFIG, record_all=False), box)
  assert box.modes == [(fb.SUB_MODE_REPLACE, 0)]
  assert fb.CMD_INJECTOR_ENABLE in box.cmds


@pytest.mark.parametrize("frame_id", (4, 59))
def test_extra_frames_do_not_reach_the_car_code(frame_id):
  frames = [(fb.forward_id(fb.SRC_VEHICLE, frame_id, 0), bytes(32), BUS)]
  assert fb.route_forwarded([(0, frames)], FLEXRAY_BOX_CONFIG) == [(0, [])]
