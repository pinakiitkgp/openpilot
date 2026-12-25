"""Short, signaled right-exit preview for the CR-V upstream curve controller."""

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import math

from openpilot.starpilot.curve_speed.learning import finite_number
from openpilot.starpilot.curve_speed.target import CurveProfile

MAX_DEFICIT_MPS = 1.0
MIN_SPEED_MPS = 20.
SIGNAL_NS = 3_000_000_000
HOLD_NS = 500_000_000
GAP_NS = 150_000_000


@dataclass(frozen=True)
class ExitEvidence:
  frame_id: int
  camera_ns: int
  signal: bool
  changing: bool
  opening: float
  shift: float
  widening: bool
  drop: float
  credible: bool
  sustain: bool
  reliable: bool


def observe_exit(model, profile: CurveProfile, car, camera_ns: int) -> ExitEvidence | None:
  """Compare the path and lane center at a common distance, never by sample index."""
  try:
    changing = str(model.meta.laneChangeState)
    if (car.leftBlinker or changing not in ('off', 'preLaneChange', 'laneChangeStarting', 'laneChangeFinishing') or
        str(model.meta.laneChangeDirection) not in ('none', 'right') or
        type(model.frameId) is not int or model.frameId < 0 or len(profile.curvatures) != 33):
      return None
    left, right = model.laneLines[1], model.laneLines[2]
    edge = model.roadEdges[1]
    xs, ys = tuple(model.position.x), tuple(model.position.y)
    speeds, rates, headings = tuple(model.velocity.x), tuple(model.orientationRate.z), tuple(model.orientation.z)
    grid = tuple(right.x)
    if (any(len(arr) != 33 for arr in (xs, ys, speeds, rates, headings, grid, left.y, right.y, edge.y)) or
        not 175 <= grid[-1] <= 200 or xs[-1] < grid[-1] or min(speeds) < 3. or
        any(b <= a for a, b in zip(xs, xs[1:], strict=False)) or
        any(b <= a for a, b in zip(grid, grid[1:], strict=False)) or
        tuple(left.x) != grid or tuple(edge.x) != grid):
      return None
    # CurveProfile already checked position, speed and yaw rate for finiteness.
    probs = tuple(model.laneLineProbs)
    std = model.roadEdgeStds[1]
    if (len(probs) != 4 or any(not 0. <= p <= 1. for p in probs) or not finite_number(std) or std < 0. or
        not all(map(finite_number, (*grid, *headings, left.y[0], left.y[-1], right.y[0], right.y[-1], edge.y[0], edge.y[-1])))):
      return None
    shoulder = edge.y[0] - right.y[0]
    opening = edge.y[-1] - right.y[-1] - shoulder
    lane = right.y[0] - left.y[0]
    width = right.y[-1] - left.y[-1]
    if not (2.5 <= lane <= 5. and 2.5 <= width <= 6. and 1. < shoulder < 6. and 0. < shoulder + opening < 9.):
      return None
    i = bisect_left(xs, grid[-1])
    if i == 0:
      return None
    ratio = (grid[-1] - xs[i-1]) / (xs[i] - xs[i-1])
    path = ys[i-1] + ratio * (ys[i] - ys[i-1])
    shift = path - ys[0] - .5 * (left.y[-1] + right.y[-1] - left.y[0] - right.y[0])
    drop = speeds[0] - sum(speeds[-3:]) / 3.
    turn = math.degrees(headings[-1] - headings[20])
    near = max(profile.curvatures[:21])
    far = max(r / v for r, v in zip(rates[22:], speeds[22:], strict=True))
    outside = probs[1] >= .5 and probs[2] >= .65 and probs[3] < .25
    credible = outside and near < .0006 and far >= .0006 and turn >= 1.5 and drop >= 5.
    sustain = outside and near < .0008 and far > .0004 and turn > .5 and drop >= 4.
    return ExitEvidence(model.frameId, camera_ns, bool(car.rightBlinker), changing != 'off', opening, shift,
                        width >= 4. and width - lane >= .75, drop, credible, sustain, std < 1.5)
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


class ExitPreview:
  def __init__(self):
    self.openings: deque[tuple[int, float]] = deque(maxlen=120)
    self.hits: deque[tuple[int, float]] = deque(maxlen=8)
    self.reset()

  def reset(self) -> None:
    self.openings.clear()
    self.hits.clear()
    self.last: ExitEvidence | None = None
    self.signal_ns = self.change_ns = self.armed_ns = self.until_ns = 0
    self.deficit = 0.
    self.start_ns = 0

  def limit(self, obs: ExitEvidence | None, speed: float) -> float | None:
    if obs is None or speed <= MIN_SPEED_MPS or obs.camera_ns <= 0:
      self.reset()
      return None
    stamp = obs.camera_ns
    if self.last is not None:
      # A repeated camera image cannot vote twice, extend a deadline or
      # produce a new request, even if the model message was republished.
      if obs.frame_id == self.last.frame_id and stamp >= self.last.camera_ns:
        return None
      if obs.frame_id < self.last.frame_id or stamp <= self.last.camera_ns:
        self.reset()
        return None
      if stamp - self.last.camera_ns > GAP_NS:
        self.reset()
    if not obs.reliable:
      return None
    self.last = obs
    if obs.signal:
      if stamp - self.signal_ns > SIGNAL_NS:
        self.start_ns = 0
      self.signal_ns = stamp
    if obs.changing:
      if obs.signal:
        self.change_ns = stamp
        self.openings.append((stamp, obs.opening))
      self.hits.clear()
      self.until_ns = 0
      return None

    # A widening through lane alone is insufficient. Require a path diverging
    # right or the shoulder opening and closing across a signaled lane change.
    diverging = obs.opening >= .75 and obs.shift >= .6
    crossed = (obs.widening and self.change_ns and stamp - self.change_ns <= SIGNAL_NS and
               sum(stamp - ns <= 5_000_000_000 and gap >= max(.75, obs.opening + .5) for ns, gap in self.openings) >= 5)
    hit = obs.credible and (diverging or crossed)
    self.hits.append((stamp, obs.drop if hit else 0.))
    drops = [drop for ns, drop in self.hits if drop and stamp - ns < HOLD_NS]
    if hit and len(drops) >= 5:
      self.armed_ns = stamp
      self.until_ns = stamp + HOLD_NS
      # Map the forecast speed loss over the 10 s horizon to one second of
      # cruise response. This is a ceiling only, never an actuator command.
      self.deficit = min(MAX_DEFICIT_MPS, sum(drops) / len(drops) / 10.)
    elif obs.sustain and stamp <= self.until_ns and stamp - self.armed_ns < SIGNAL_NS:
      self.until_ns = stamp + HOLD_NS
    if not self.signal_ns or stamp - self.signal_ns > SIGNAL_NS or stamp > self.until_ns:
      return None
    # A stuck indicator must not keep the speed target chasing ego down.
    if not self.start_ns:
      self.start_ns = stamp
    if stamp - self.start_ns >= 2_000_000_000:
      return None
    return speed - self.deficit
