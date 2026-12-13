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
MIN_ACCEL = 0.1
# Limit the cumulative change relative to the original calibration, including across restarts.
MAX_GAIN_CHANGE = 0.15
MAX_ALPHA_CHANGE = 0.03


class Sample(NamedTuple):
  time_ns: int
  accel: float
  force: float
  pitch: float
  speed: float


class CrvGasLearner:
  def __init__(self, gas: float, alpha: float):
    self.gas_min = max(min(gas, 0.1), gas * (1 - MAX_GAIN_CHANGE))
    self.gas_max = min(3.0, gas * (1 + MAX_GAIN_CHANGE))
    self.alpha_min = max(ALPHA_MIN, alpha - MAX_ALPHA_CHANGE)
    self.alpha_max = min(ALPHA_MAX, alpha + MAX_ALPHA_CHANGE)
    self.history: deque[Sample] = deque(maxlen=LAG_TICKS + 1)

  def valid(self, gas: float, alpha: float) -> bool:
    return self.gas_min <= gas <= self.gas_max and self.alpha_min <= alpha <= self.alpha_max

  def update(self, sample: Sample, measured: float, *, eligible: bool, gas: float, alpha: float,
             min_force: float) -> tuple[float, float]:
    """Return factors for the next lookup. No command buffering or synthetic history on re-engagement."""
    unchanged = gas, alpha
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
    if max(accels) - min(accels) > MAX_ACCEL_SPAN or max(pitches) - min(pitches) > MAX_PITCH_SPAN:
      return unchanged

    # Only coast observations teach the offset. A positive demand with positive
    # lookup sensitivity is needed to identify throttle gain.
    error = past.accel - measured
    if abs(error) <= ERROR_DEADBAND:
      return unchanged
    error = max(-0.3, min(0.3, error))
    if all(min_force < s.force < min_force + 0.1 for s in self.history):
      alpha = max(self.alpha_min, min(self.alpha_max, alpha + error / 500.0))
    elif min(accels) > MIN_ACCEL and min(s.force + alpha for s in self.history) > 0.0:
      # d(lookup input)/d(gas factor) includes the saved zero-gas offset.
      step = max(-MAX_GAS_STEP, min(MAX_GAS_STEP, error * (past.force + alpha) / 50.0))
      gas = max(self.gas_min, min(self.gas_max, gas + step))
    return gas, alpha
