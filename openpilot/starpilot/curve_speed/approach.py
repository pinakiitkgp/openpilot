"""Desktop replay experiment for sustained sharp bends on the projected driving path."""

from dataclasses import dataclass
import math

from openpilot.starpilot.curve_speed.learning import finite_number
from openpilot.starpilot.curve_speed.target import APPROACH_DECEL, TARGET_DOWN_RATE, CurveProfile, Envelope

# Trial thresholds. The predicted path and yaw rate are outputs of the same model.
MIN_CURVATURE = 1. / 250.
MIN_ARC_M = 24.
MIN_TURN_RAD = math.radians(7.)
MIN_SPEED_MPS = 15.
CONFIRM_FRAMES = 4
CONFIRM_NS = 250_000_000
# The stock planner maps a 1 m/s speed deficit to 1 m/s² of deceleration before jerk limiting.
CRUISE_RESPONSE_S = 1.


@dataclass(frozen=True)
class Bend:
  direction: int  # right positive in model coordinates
  start_m: float
  end_m: float
  delay_s: float
  camera_ns: int
  frame_id: int


def detect_bend(model, profile: CurveProfile, car, delay_s: float) -> Bend | None:
  """Require one continuous, unambiguous arc supported by both path tangents and signed yaw."""
  if not finite_number(delay_s) or not 0 <= delay_s <= 1. or max(profile.curvatures) < MIN_CURVATURE:
    return None
  try:
    if str(model.meta.laneChangeState) != 'off' or (car.leftBlinker and car.rightBlinker):
      return None
    stamp, frame_id = model.timestampEof, model.frameId
    if type(stamp) is not int or stamp <= 0 or type(frame_id) is not int or frame_id < 0:
      return None
    xs, ys, yaw = tuple(model.position.x), tuple(model.position.y), tuple(model.orientationRate.z)
    distances = profile.distances
    if not len(xs) == len(ys) == len(yaw) == len(distances):
      return None
    sharp = [i for i, k in enumerate(profile.curvatures) if k >= MIN_CURVATURE]
    start, end = sharp[0], sharp[-1]
    if len(sharp) < 4 or len(sharp) != end - start + 1 or distances[end] - distances[start] < MIN_ARC_M:
      return None
    direction = 1 if yaw[start] > 0 else -1
    signal = int(car.rightBlinker) - int(car.leftBlinker)
    if signal == -direction or any(yaw[i] * direction <= 0 for i in sharp):
      return None

    # Accumulate signed changes between path segments so crossing ±pi is unambiguous.
    previous = None
    turn = 0.
    for i in range(max(1, start), end + 1):
      if distances[i] <= distances[i - 1]:
        return None
      heading = math.atan2(ys[i] - ys[i - 1], xs[i] - xs[i - 1])
      if previous is not None:
        delta = math.remainder(heading - previous, math.tau) * direction
        if not 0. <= delta <= math.radians(30.):
          return None
        turn += delta
      previous = heading
    if turn >= MIN_TURN_RAD:
      return Bend(direction, distances[start], distances[end], float(delay_s), stamp, frame_id)
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None
  return None


class BendApproach:
  def __init__(self, decel_mps2: float):
    if not finite_number(decel_mps2) or decel_mps2 <= 0.:
      raise ValueError("invalid deceleration")
    self.decel = decel_mps2
    self.reset()

  def reset(self) -> None:
    self.last: Bend | None = None
    self.count = 0
    self.first_ns = 0

  def limit(self, bend: Bend | None, envelope: Envelope, speed: float) -> float | None:
    """Tighten only a binding point on this arc. The planner retains all acceleration and jerk limits."""
    distance = envelope.binding_distance_m
    if (bend is None or speed < MIN_SPEED_MPS or speed <= envelope.speed_mps or
        not bend.start_m <= distance <= bend.end_m):
      self.reset()
      return None
    last = self.last
    if last is not None and (bend.frame_id <= last.frame_id or bend.camera_ns <= last.camera_ns):
      self.reset()
      return None
    if (last is None or last.direction != bend.direction or bend.camera_ns - last.camera_ns > 100_000_000 or
        last.end_m < bend.start_m or last.start_m > bend.end_m or
        (self.count < CONFIRM_FRAMES and bend.camera_ns - self.first_ns > CONFIRM_NS)):
      self.count = 0
      self.first_ns = bend.camera_ns
    self.last = bend
    self.count = min(self.count + 1, CONFIRM_FRAMES)
    if self.count < CONFIRM_FRAMES:
      return None

    # Remove evaluate()'s distance allowance to recover the selected point's learned comfort speed.
    # Allow for distance traveled before the brake responds. Never lower the raw envelope itself.
    apex_squared = max(0., envelope.speed_mps**2 - 2 * APPROACH_DECEL * distance)
    remaining = distance - speed * bend.delay_s
    # Reserve the distance needed at the existing planner limit. Only the surplus can
    # pay for filter lag. At zero surplus request at most one response time of deficit.
    delta_v2 = speed**2 - apex_squared
    braking_m = delta_v2 / (2. * self.decel)
    spare_s = max(0., remaining - braking_m) / speed
    required = self.decel if remaining <= braking_m else delta_v2 / (2. * remaining)
    return max(envelope.speed_mps, speed - required * CRUISE_RESPONSE_S + spare_s * TARGET_DOWN_RATE)
