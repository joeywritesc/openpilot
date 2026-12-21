"""Why the driving model probably wants to brake or stop, for the pedal strip. Display only.

The model never says why. CAR and SIGN come from the lead and stop sign detectors; LIGHT? is only what is left when
both are working and see nothing, after driving at road speed. No light is detected and no color is known, hence the question mark.
"""
import math

CAR, SIGN, LIGHT = 'CAR', 'SIGN', 'LIGHT?'

LEAD_MARGIN_M = 15.        # a car this close past the planned stop is what it stops for (same as the path's stop line) ...
LEAD_GAP_S = 4.            # ... and no farther ahead than this at our speed
LEAD_GAP_M = 20.           # (at least this far, for creeping)
LEAD_LEAVING_MPS = 2.      # a car pulling away faster than this, and than us, is not
SIGN_CONFIDENCE = .7       # one sighting is enough for a word on the screen
SIGN_MEMORY_M = 25.        # the sign leaves the picture before the line, so it counts for this much road
ROAD_MPS = 6.7             # parking lots and garages also make the model stop: a light needs this speed ...
ROAD_MEMORY_M = 22.       # ... within this much road (Dec 21 drives: lights up to 17 m, a garage from 27 m)
SETTLE_NS = 400_000_000    # a different reason must last this long
GAP_NS = 500_000_000       # longer without data starts over


def planned_stop(model) -> float:
  """Meters to where the plan is nearly stopped, or to its end."""
  speed, position = list(model.velocity.x), list(model.position.x)
  if not position or len(speed) != len(position):
    return 0.
  distance = float(next((x for v, x in zip(speed, position, strict=True) if v < 1.), position[-1]))
  return max(0., distance) if math.isfinite(distance) else 0.


def read_signs(sm, now_ns, after_frame) -> bool | None:
  """Whether the camera sees a stop sign now, or None when the sign detector has no current answer."""
  from openpilot.starpilot.speed_limits.vision.observation import clock_pair_ns
  from openpilot.starpilot.speed_limits.vision.stop_observation import read_stop_evidence
  pair = clock_pair_ns()
  if pair is None:
    return None
  sample = read_stop_evidence(sm, now_ns=now_ns, now_boot_ns=now_ns + pair[1] - pair[0],
                              drive_id=int(sm['deviceState'].startedMonoTime), after_frame=after_frame)
  return None if sample is None else any(box.confidence >= SIGN_CONFIDENCE for box in sample.boxes)


class StopReason:
  def __init__(self):
    self.reset()

  def reset(self):
    self.reason = self.candidate = None
    self.candidate_ns = 0
    self.last_ns = None
    self.sign_m = self.road_m = math.inf  # driven since a sign was seen, and since road speed

  def cause(self, speed, lead, stop_m, sign):
    if lead is None:
      return None
    near = min(stop_m + LEAD_MARGIN_M, max(LEAD_GAP_M, LEAD_GAP_S * speed))
    if lead.present and 0. < lead.dRel < near and lead.vLead < max(LEAD_LEAVING_MPS, speed + 1.):
      return CAR
    if self.sign_m <= SIGN_MEMORY_M:
      return SIGN
    return LIGHT if sign is not None and self.road_m <= ROAD_MEMORY_M else None

  def update(self, now_ns, speed, lead, stop_m, sign):
    """lead: radarState.leadOne, or None without current data. sign: read_signs()."""
    dt = 0 if self.last_ns is None else now_ns - self.last_ns
    if not 0 <= dt <= GAP_NS or not math.isfinite(speed):
      self.reset()
      dt = 0
      if not math.isfinite(speed):
        return None
    first, self.last_ns = self.last_ns is None, now_ns
    step = max(0., speed) * dt / 1e9
    self.sign_m = 0. if sign else self.sign_m + step
    self.road_m = 0. if speed >= ROAD_MPS else self.road_m + step
    cause = self.cause(speed, lead, stop_m, sign)
    if first or cause != self.candidate:
      self.candidate, self.candidate_ns = cause, now_ns
    if first or now_ns - self.candidate_ns >= SETTLE_NS:
      self.reason = cause
    return self.reason
