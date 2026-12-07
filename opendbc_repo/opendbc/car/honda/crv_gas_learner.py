"""CR-V 5G Bosch live gas learner, empirically calibrated for 1.5T + CVT dynamics.

Fitted on 124 segments / 14,881 lagged pairs across CR-V 5G routes 00000049..00000058:
  - lags 0.60 s (30 ticks at 50 Hz) to match 1.5T turbo + CVT spool;
  - decouples gasfactor (learned only on real acceleration >= 0.25 m/s^2) from windfactor
    (learned above 10 m/s), stopping steady-cruise drag offsets from winding up acceleration gas;
  - constrains gasfactor within [0.85, 1.12] (soft [0.92, 1.06]) and windfactor within [0.70, 1.40]
    (soft [0.85, 1.20]), filtered through a 10 s low-pass around mount pitch bias 0.011 rad.
"""
import math
from collections import deque

import numpy as np

from opendbc.car import DT_CTRL

# Bump above CivicGasLearner's v3 so BoschLearningParams resets legacy Civic-learned factors once.
CRV_LEARN_VERSION = 4

LEARNER_DT = 2 * DT_CTRL  # update() runs on 50 Hz gas frames
CRV_LAG_TICKS = 30  # 0.60 s at 50 Hz
CRV_ACCEL_RATE_THRESH = 0.25  # m/s^3 quasi-steady command gate
CRV_PITCH_BIAS = 0.011  # rad; 5-route flat-road median across CR-V 5G routes 00000052/54/55/57/58
CRV_PITCH_DEADBAND = 0.018  # rad
CRV_ERROR_DEADBAND = 0.03  # m/s^2; ignore IMU/grade micro-noise below this
CRV_LAT_ACCEL_MAX = 0.8    # m/s^2; pause learning during turns so tire scrub drag doesn't bias windfactor

CRV_GAS_ACCEL_MIN = 0.25  # m/s^2; steady cruise never moves raw_gasfactor
CRV_GAS_FORCE_MIN = 0.30  # m/s^2
CRV_GAS_LEARN_SPEED = 600.0
CRV_GAS_HARD_LO = 0.85
CRV_GAS_HARD_HI = 1.12
CRV_GAS_SOFT_LO = 0.92
CRV_GAS_SOFT_HI = 1.06

CRV_WIND_MIN_SPEED = 10.0  # m/s (~22 mph)
CRV_WIND_LEARN_SPEED = 1200.0
CRV_WIND_ERR_CLAMP = 0.50
CRV_WIND_LEARN_SPEED_PROP = 400.0
CRV_WIND_HARD_LO = 0.70
CRV_WIND_HARD_HI = 1.40
CRV_WIND_SOFT_LO = 0.85
CRV_WIND_SOFT_HI = 1.20

CRV_DECAY_PER_TICK = 0.01 / 60.0 * LEARNER_DT
CRV_FACTOR_FILTER_RC = 10.0
CRV_FACTOR_FILTER_ALPHA = LEARNER_DT / (CRV_FACTOR_FILTER_RC + LEARNER_DT)


def safe_clamp_crv(v: float, lo: float, hi: float) -> float:
  if not math.isfinite(v):
    return 1.0
  return float(np.clip(v, lo, hi))


def decay_toward_nominal_crv(v: float, soft_lo: float, soft_hi: float) -> float:
  if v < soft_lo or v > soft_hi:
    v = min(1.0, v + CRV_DECAY_PER_TICK) if v < 1.0 else max(1.0, v - CRV_DECAY_PER_TICK)
  return v


class CrvGasLearner:
  """Live longitudinal gas & wind road-load learner dedicated to HONDA_CRV_5G."""

  def __init__(self, gasfactor: float = 1.0, windfactor: float = 1.0, *, pitch_bias: float = CRV_PITCH_BIAS):
    self.pitch_bias = float(pitch_bias)
    self.load(gasfactor, windfactor)
    self._accel_deque: deque = deque(maxlen=CRV_LAG_TICKS + 1)
    self._was_engaged = False
    self.learning = False
    self.last_gas_error = 0.0

  def load(self, gasfactor: float, windfactor: float):
    """Initialize both raw and filtered factors directly from persisted values."""
    self.raw_gasfactor = self.gasfactor = safe_clamp_crv(gasfactor, CRV_GAS_HARD_LO, CRV_GAS_HARD_HI)
    self.raw_windfactor = self.windfactor = safe_clamp_crv(windfactor, CRV_WIND_HARD_LO, CRV_WIND_HARD_HI)
    self.gasfactor_before_maxgas = self.raw_gasfactor
    self.windfactor_before_maxgas = self.raw_windfactor
    self.windfactor_before_brake = self.raw_windfactor

  def _reset_deque(self, accel_cmd: float):
    self._accel_deque.clear()
    self._accel_deque.extend([accel_cmd] * (CRV_LAG_TICKS + 1))

  def update(self, accel_cmd: float, a_ego: float, gas_pedal_force: float, wind_brake_ms2: float, engaged: bool,
             gas_pressed: bool, brake_pressed: bool, v_ego: float, pitch: float, at_accel_max: bool,
             lat_accel: float = 0.0):
    self.learning = False
    if (engaged and not self._was_engaged) or gas_pressed:
      self._reset_deque(accel_cmd)
    self._was_engaged = engaged
    self._accel_deque.append(accel_cmd)

    if engaged and not gas_pressed and not brake_pressed and v_ego > 0.0 and len(self._accel_deque) == CRV_LAG_TICKS + 1:
      lagged = self._accel_deque[0]
      quasi_steady = abs(self._accel_deque[-1] - lagged) / (CRV_LAG_TICKS * LEARNER_DT) < CRV_ACCEL_RATE_THRESH
      straight = math.isfinite(lat_accel) and abs(lat_accel) <= CRV_LAT_ACCEL_MAX
      if quasi_steady and straight and abs(pitch - self.pitch_bias) < CRV_PITCH_DEADBAND:
        self.learning = True
        gas_error = lagged - a_ego
        self.last_gas_error = float(gas_error)
        eff_error = 0.0 if abs(gas_error) <= CRV_ERROR_DEADBAND else math.copysign(abs(gas_error) - CRV_ERROR_DEADBAND, gas_error)
        if eff_error != 0.0 and lagged >= CRV_GAS_ACCEL_MIN and gas_pedal_force >= CRV_GAS_FORCE_MIN:
          self.raw_gasfactor = safe_clamp_crv(
            self.raw_gasfactor + eff_error / CRV_GAS_LEARN_SPEED * gas_pedal_force,
            CRV_GAS_HARD_LO,
            CRV_GAS_HARD_HI,
          )
        if eff_error != 0.0 and v_ego >= CRV_WIND_MIN_SPEED and wind_brake_ms2 > 0.01:
          wind_err = float(np.clip(eff_error, -CRV_WIND_ERR_CLAMP, CRV_WIND_ERR_CLAMP))
          wind_delta = (wind_err * wind_brake_ms2) / CRV_WIND_LEARN_SPEED_PROP
          self.raw_windfactor = safe_clamp_crv(
            self.raw_windfactor * (1.0 + wind_delta),
            CRV_WIND_HARD_LO,
            CRV_WIND_HARD_HI,
          )

    # Anti-windup: braking never lowers windfactor; at accel limit neither factor may rise.
    if gas_pedal_force <= 0.0:
      self.raw_windfactor = max(self.raw_windfactor, self.windfactor_before_brake)
    else:
      self.windfactor_before_brake = self.raw_windfactor
    if at_accel_max:
      self.raw_gasfactor = max(CRV_GAS_HARD_LO, min(self.raw_gasfactor, self.gasfactor_before_maxgas) - CRV_DECAY_PER_TICK)
      self.raw_windfactor = min(self.raw_windfactor, self.windfactor_before_maxgas)
    else:
      self.gasfactor_before_maxgas = self.raw_gasfactor
      self.windfactor_before_maxgas = self.raw_windfactor

    if not math.isfinite(self.raw_gasfactor):
      self.raw_gasfactor = self.gasfactor_before_maxgas = 1.0
    if not math.isfinite(self.raw_windfactor):
      self.raw_windfactor = self.windfactor_before_maxgas = self.windfactor_before_brake = 1.0

    self.raw_gasfactor = safe_clamp_crv(
      decay_toward_nominal_crv(self.raw_gasfactor, CRV_GAS_SOFT_LO, CRV_GAS_SOFT_HI),
      CRV_GAS_HARD_LO,
      CRV_GAS_HARD_HI,
    )
    self.raw_windfactor = safe_clamp_crv(
      decay_toward_nominal_crv(self.raw_windfactor, CRV_WIND_SOFT_LO, CRV_WIND_SOFT_HI),
      CRV_WIND_HARD_LO,
      CRV_WIND_HARD_HI,
    )

    self.gasfactor = CRV_FACTOR_FILTER_ALPHA * self.raw_gasfactor + (1.0 - CRV_FACTOR_FILTER_ALPHA) * self.gasfactor
    self.windfactor = CRV_FACTOR_FILTER_ALPHA * self.raw_windfactor + (1.0 - CRV_FACTOR_FILTER_ALPHA) * self.windfactor
    if not math.isfinite(self.gasfactor):
      self.gasfactor = 1.0
    if not math.isfinite(self.windfactor):
      self.windfactor = 1.0
    return self.gasfactor, self.windfactor
