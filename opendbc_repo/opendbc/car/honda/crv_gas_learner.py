"""Delayed feedback for the radar-equipped Bosch-A CR-V 5G. Only calibrates the existing lookup."""
import math
from collections import deque
from typing import NamedTuple

from opendbc.car import DT_CTRL
from opendbc.car.honda.bosch_gas_alpha import ALPHA_MIN, ALPHA_MAX
from opendbc.car.honda.bosch_low_speed_brake import V_MAX as CRAWL_SPEED

# Six CR-V recordings peaked at 0.44-0.48 s for rolling gas vs. aEgo changes. This is
# an effective feedback delay, including speed estimation. Standstill is a different regime.
LAG_TICKS = round(0.46 / (2 * DT_CTRL))
LAG_NS = round(LAG_TICKS * 2 * DT_CTRL * 1e9)
TICK_NS = round(2 * DT_CTRL * 1e9)
MAX_ACCEL_SPAN = 0.15  # m/s² over the entire window, including intermediate excursions
MAX_PITCH_SPAN = 0.01  # rad, about 0.1 m/s² change in gravity compensation
ERROR_DEADBAND = 0.03  # m/s²
MAX_GAS_STEP = 0.10 * 2 * DT_CTRL  # at most 0.10 factor per second
MAX_WIND_STEP = 0.05 * 2 * DT_CTRL  # at most 0.05 factor per second
MAX_ALPHA_STEP = 0.05 * 2 * DT_CTRL  # at most 0.05 m/s² per second

# Orthogonal regime separation:
#   - alpha: low-to-medium speed coast/cruise (isolates zero-gas + mount pitch offset while aero drag is small)
#   - wind:  highway steady cruise (isolates aero drag + headwind/tailwind, never coasting/braking)
#   - gas:   positive propulsion at any rolling speed (isolates throttle slope)
ALPHA_MAX_ACCEL = 0.10  # m/s²
WIND_MIN_SPEED = 22.0  # m/s (~49 mph)
WIND_MIN_ACCEL = -0.05  # m/s²
WIND_MAX_ACCEL = 0.15  # m/s²
MIN_ACCEL = 0.20  # m/s²
MIN_PROPULSION_FORCE = 0.25  # m/s² above zero-gas threshold

# Safe physical bounds and neutral starting calibration for the anchored CR-V 5G lookup.
GAS_MIN = 0.45
GAS_MAX = 1.40
WIND_MIN = 0.75
WIND_MAX = 1.35
DEFAULT_GAS = 0.80
DEFAULT_WIND = 1.0
DEFAULT_ALPHA = 0.0


class Sample(NamedTuple):
  time_ns: int
  accel: float
  force: float
  pitch: float
  speed: float
  wind_brake: float = 0.0


class CrvGasLearner:
  def __init__(self, gas: float = DEFAULT_GAS, alpha: float = DEFAULT_ALPHA, wind: float = DEFAULT_WIND):
    self.gas_min = GAS_MIN
    self.gas_max = GAS_MAX
    self.wind_min = WIND_MIN
    self.wind_max = WIND_MAX
    self.alpha_min = ALPHA_MIN
    self.alpha_max = ALPHA_MAX
    self.history: deque[Sample] = deque(maxlen=LAG_TICKS + 1)

  def valid(self, gas: float, wind: float, alpha: float) -> bool:
    return (all(math.isfinite(v) for v in (gas, wind, alpha)) and
            self.gas_min <= gas <= self.gas_max and
            self.wind_min <= wind <= self.wind_max and
            self.alpha_min <= alpha <= self.alpha_max)

  def update(self, sample: Sample, measured: float, *, eligible: bool, gas: float, wind: float, alpha: float,
             min_force: float) -> tuple[float, float, float]:
    """Return (gas, wind, alpha) for the next lookup. No command buffering or synthetic history on re-engagement."""
    unchanged = gas, wind, alpha
    if (not eligible or sample.speed < CRAWL_SPEED or not all(map(math.isfinite, sample)) or
        not math.isfinite(measured)):
      self.history.clear()
      return unchanged
    if self.history and not 0 < sample.time_ns - self.history[-1].time_ns <= 2 * TICK_NS:
      self.history.clear()
    self.history.append(sample)
    past = self.history[0]
    if len(self.history) <= LAG_TICKS or abs(sample.time_ns - past.time_ns - LAG_NS) > 2 * TICK_NS:
      return unchanged
    accels = [s.accel for s in self.history]
    pitches = [s.pitch for s in self.history]
    speeds = [s.speed for s in self.history]
    if max(accels) - min(accels) > MAX_ACCEL_SPAN or max(pitches) - min(pitches) > MAX_PITCH_SPAN:
      return unchanged

    error = past.accel - measured
    if abs(error) <= ERROR_DEADBAND:
      return unchanged
    error = max(-0.3, min(0.3, error))

    if max(accels) <= ALPHA_MAX_ACCEL and max(speeds) < WIND_MIN_SPEED and min(s.force + alpha - min_force for s in self.history) > 0.0:
      step = max(-MAX_ALPHA_STEP, min(MAX_ALPHA_STEP, error / 400.0))
      alpha = max(self.alpha_min, min(self.alpha_max, alpha + step))
    elif (min(speeds) >= WIND_MIN_SPEED and min(accels) >= WIND_MIN_ACCEL and max(accels) <= WIND_MAX_ACCEL and
          past.wind_brake > 0.0 and past.force > 0.0):
      step = max(-MAX_WIND_STEP, min(MAX_WIND_STEP, error * past.wind_brake / 100.0))
      wind = max(self.wind_min, min(self.wind_max, wind + step))
    elif min(accels) > MIN_ACCEL and min(s.force + alpha - min_force for s in self.history) > MIN_PROPULSION_FORCE:
      # Anchored lookup derivative d(lookup_input)/d(gas_factor) = (force + alpha - min_force).
      lever = past.force + alpha - min_force
      step = max(-MAX_GAS_STEP, min(MAX_GAS_STEP, error * lever / 50.0))
      gas = max(self.gas_min, min(self.gas_max, gas + step))
    return gas, wind, alpha
