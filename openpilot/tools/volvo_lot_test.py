#!/usr/bin/env python3
"""Empty-lot rack test for Joey's Polestar 2 (test branch only, never upstream).

Holds a fixed steering wheel angle while you drive slowly, by rewriting a heartbeat file that the Volvo car
controller reads (opendbc/car/volvo/lot_test.py). Stop any time with Ctrl-C, the brake, or by grabbing the wheel.

  python openpilot/tools/volvo_lot_test.py hold 90 20     # hold +90 deg (left) for 20 s
  python openpilot/tools/volvo_lot_test.py hold -90 20    # hold -90 deg (right)
  python openpilot/tools/volvo_lot_test.py step 180       # 2 s at 0, 6 s at +180, 3 s at 0

Requirements in the car: AOL armed (steering active), under ~18 mph, empty lot, hands near the wheel.
After a brake press or override the test stays aborted: Ctrl-C and run it again.
"""
import argparse
import os
import sys
import time

TARGET_PATH = "/dev/shm/volvo_lot_test_angle"
PERIOD = 0.2       # rewrite 5x/s; the controller gives up after 1 s without a rewrite
MAX_RUN_S = 60.0
MAX_ANGLE = 400.0


def clock() -> str:
  return time.strftime("%H:%M:%S")


def write(angle: float) -> None:
  tmp = TARGET_PATH + ".tmp"
  with open(tmp, "w") as f:
    f.write(f"{angle:.1f}\n")
  os.replace(tmp, TARGET_PATH)


def run(schedule: list[tuple[float, float]]) -> None:
  start = time.monotonic()
  try:
    for angle, seconds in schedule:
      end = time.monotonic() + seconds
      print(f"{clock()}  target {angle:+.0f} deg for {seconds:.0f} s", flush=True)
      while time.monotonic() < end:
        if time.monotonic() - start > MAX_RUN_S:
          print("max run time reached", flush=True)
          return
        write(angle)
        time.sleep(PERIOD)
  except KeyboardInterrupt:
    print("stopped", flush=True)
  finally:
    try:
      os.remove(TARGET_PATH)
    except FileNotFoundError:
      pass
    print(f"{clock()}  done, normal steering", flush=True)


def main() -> int:
  p = argparse.ArgumentParser()
  sub = p.add_subparsers(dest="mode", required=True)
  h = sub.add_parser("hold")
  h.add_argument("angle", type=float)
  h.add_argument("seconds", type=float, nargs="?", default=20.0)
  s = sub.add_parser("step")
  s.add_argument("angle", type=float)
  a = p.parse_args()
  if abs(a.angle) > MAX_ANGLE:
    print(f"angle must be within +/-{MAX_ANGLE:.0f}", file=sys.stderr)
    return 1
  if a.mode == "hold":
    run([(a.angle, min(a.seconds, MAX_RUN_S))])
  else:
    run([(0.0, 2.0), (a.angle, 6.0), (0.0, 3.0)])
  return 0


if __name__ == "__main__":
  sys.exit(main())
