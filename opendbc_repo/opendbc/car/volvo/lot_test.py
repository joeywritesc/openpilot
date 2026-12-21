"""Test-only fixed-angle steering for empty-lot rack tests on Joey's Polestar 2. NOT for upstream.

Inert unless openpilot/tools/volvo_lot_test.py is running on the device and keeps rewriting TARGET_PATH.
Every gate below must pass, otherwise openpilot's own steering target is used:
  - the target file exists and was rewritten within STALE_S (dead-man heartbeat: Ctrl-C or a dropped SSH ends it)
  - the file lives in /dev/shm, which is wiped on every reboot
  - no brake press and no driver override since the test started (latched until the file goes away)
  - vEgo below MAX_SPEED
  - the target is finite and clipped to +/-MAX_ANGLE
The car controller still applies the angle error cap, rate limits and LCA_5 limits after this, and panda
safety is unchanged.
"""
import math
import os
import time

TARGET_PATH = "/dev/shm/volvo_lot_test_angle"
STALE_S = 1.0       # heartbeat timeout
MAX_SPEED = 8.0     # m/s, ~18 mph
MAX_ANGLE = 400.0   # deg
READ_EVERY = 10     # frames (10 Hz at 100 Hz)


class LotTest:
  def __init__(self, path: str = TARGET_PATH, now=time.time):
    self.path = path
    self.now = now
    self.frame = 0
    self.target: float | None = None
    self.aborted = False

  def _read(self) -> float | None:
    try:
      if self.now() - os.stat(self.path).st_mtime > STALE_S:
        return None
      with open(self.path) as f:
        value = float(f.read().strip())
    except (OSError, ValueError):
      return None
    return value if math.isfinite(value) else None

  def poll(self) -> bool:
    """Refresh the target at READ_EVERY; True while a fresh target exists."""
    if self.frame % READ_EVERY == 0:
      self.target = self._read()
    self.frame += 1
    if self.target is None:
      self.aborted = False  # the script stopped: the next run starts clean
    return self.target is not None

  def gate(self, v_ego: float, brake_pressed: bool, overriding: bool) -> float | None:
    """The test target, or None to steer normally. Call only after poll() returned True."""
    if brake_pressed or overriding or v_ego > MAX_SPEED:
      self.aborted = True
    if self.aborted or self.target is None:
      return None
    return min(max(self.target, -MAX_ANGLE), MAX_ANGLE)
