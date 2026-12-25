"""Recording build: every FlexRay frame reaches the log, nothing is ever injected. A pretend box answers the real session."""
import dataclasses
import struct

import pytest

from opendbc.car import flexray_box as fb
from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG

BUS = FLEXRAY_BOX_CONFIG.bus
USUAL = [(r.frame_id, r.cycle_mask, r.cycle_base) for r in FLEXRAY_BOX_CONFIG.routes]
ALL = (1 << 64) - 1


class Box:
  def __init__(self, vehicle=range(2, 42, 2), ecu=(), fast=True):
    self.frames = {0: vehicle, 1: ecu}
    self.fast, self.rate, self.counter, self.subs, self.cmds, self.most, self.seen = fast, 0, 0, [], [], 0, set()

  def take(self, dat):
    cmd, seq, a = dat[1], dat[2], dat[4:4 + dat[3]]
    self.cmds.append(cmd)
    reply, extra = b"", []
    if cmd == fb.CMD_SUBSCRIBE:
      assert a[0] in (fb.SUB_MODE_REPLACE, fb.SUB_MODE_APPEND) and a[1] <= fb.SUB_MAX_ENTRIES
      new = [struct.unpack_from("<HBB", a, 2 + 4 * i) for i in range(a[1])]
      self.subs = new if a[0] == fb.SUB_MODE_REPLACE else self.subs + new
      self.most = max(self.most, len(self.subs))
      assert len(self.subs) <= 64 and self.subs[:len(USUAL)] == USUAL
      assert load(self) <= fb.RECORD_MAX_LOAD
      self.seen |= {f for f, mask, _ in self.subs if mask == 0}
    elif cmd == fb.CMD_SET_DATA_RATE and self.fast:
      self.rate = a[0]
    elif cmd == fb.CMD_GET_INVENTORY:
      ids = [f for f in self.frames[a[0]] if f >= struct.unpack_from("<H", a, 1)[0]]
      extra = [(fb.CANID_INVENTORY, fb.build_inventory(a[0], [fb.InventoryEntry(f, 16, 0, ALL, 0) for f in ids[i:min(i + 3, 24)]]), BUS)
               for i in range(0, min(len(ids), 24), 3)]
      reply = struct.pack("<HH", ids[24] if len(ids) > 24 else 0, len(self.frames[a[0]]))
    return extra + [(fb.CANID_CMD_ACK, bytes([cmd, seq, 0]) + reply + bytes(8), BUS)]

  def beat(self):
    self.counter = (self.counter + 1) & 0xF
    return fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, mitm=True, fr_active=True, data_rate=self.rate), BUS


def run(config, box, seconds=60, slow_at=None, quiet=(0, 0)):
  session, monitor, out = fb.FlexRayBoxSession(config), fb.FlexRayBoxMonitor(BUS), []
  for f in range(seconds * 100):
    if f == slow_at:
      box.rate = 0
    frames = out + ([box.beat()] if f % 100 == 0 and not quiet[0] <= f < quiet[1] else [])
    monitor.update([(f * 10_000_000 + 1, frames)])
    out = []
    for addr, dat, _ in session.update(f, monitor, True):
      if addr == fb.CANID_CMD:
        out += box.take(dat)
  return session


def load(box):
  ids = {f for f, mask, _ in box.subs if mask == 0}
  usual = sum(1 / (m + 1) for f, m, _ in USUAL if f not in ids)
  return (len(ids) + usual) * 200 * fb.link_time(32)


def test_everything_is_recorded_when_it_fits():
  box = Box(range(2, 42, 2), (50, 60))
  run(FLEXRAY_BOX_CONFIG, box)
  assert box.subs[:len(USUAL)] == USUAL
  assert {f for f, mask, _ in box.subs if mask == 0} == {*range(2, 42, 2), 50, 60}


def test_groups_take_turns_when_not_everything_fits():
  box = Box(range(1, 61), range(61, 81))
  session = run(FLEXRAY_BOX_CONFIG, box)
  assert box.seen == set(range(1, 81))
  assert len(session.record_groups) >= 3 and session.record_turn > len(session.record_groups)


def test_bursts_fit_the_queue_in_the_box():
  ids = {f: 32 for f in range(1, 40)}
  assert fb.most_waiting(ids) > 15  # all at once would overflow it
  box = Box(range(1, 40))
  session = run(FLEXRAY_BOX_CONFIG, box)
  assert box.seen == set(ids)
  for group in session.record_groups:
    asked = {struct.unpack_from("<H", p, 2 + 4 * i)[0]: 32 for p in group for i in range(p[1])}
    assert fb.most_waiting(asked) <= fb.RECORD_QUEUE


def test_a_frame_listed_on_both_sides_counts_once():
  """On a real board, just after the split, a few frames were listed on both sides"""
  both = {0: {1: fb.InventoryEntry(1, 16, 0, ALL, 0)}, 1: {1: fb.InventoryEntry(1, 16, 0, 1, 0), 2: fb.InventoryEntry(2, 16, 0, 0, ALL)}}
  [[page]] = fb.record_groups(FLEXRAY_BOX_CONFIG, both)
  assert page[1] == len(USUAL) + 1 and page[-4:] == struct.pack("<HBB", 1, 0, 0)


def test_never_injects_even_if_asked():
  box = Box()
  run(FLEXRAY_BOX_CONFIG, box)
  assert fb.CMD_INJECTOR_ENABLE not in box.cmds and fb.CMD_CHANNEL_CONFIGURE not in box.cmds


def test_slow_link_keeps_the_usual_frames():
  box = Box(fast=False)
  run(FLEXRAY_BOX_CONFIG, box)
  assert box.subs == USUAL and box.most == len(USUAL)


@pytest.mark.parametrize("trouble", ({"slow_at": 3000}, {"quiet": (3000, 3600)}))
def test_back_to_the_usual_frames_for_good_after_trouble(trouble):
  box = Box()
  session = run(FLEXRAY_BOX_CONFIG, box, seconds=120, **trouble)
  assert box.most > len(USUAL) and box.subs == USUAL
  assert session.record_failed and box.rate == 1


def test_a_normal_build_is_unchanged():
  box = Box()
  run(dataclasses.replace(FLEXRAY_BOX_CONFIG, record_all=False), box)
  assert box.subs == USUAL and box.most == len(USUAL)


@pytest.mark.parametrize("frame_id", (4, 59))
def test_extra_frames_do_not_reach_the_car_code(frame_id):
  frames = [(fb.forward_id(fb.SRC_VEHICLE, frame_id, 0), bytes(32), BUS)]
  assert fb.route_forwarded([(0, frames)], FLEXRAY_BOX_CONFIG) == [(0, [])]
