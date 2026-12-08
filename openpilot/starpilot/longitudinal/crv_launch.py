"""Clean City (<= 55 mph) vs. Freeway (>= 65 mph) positive throttle shaper for HONDA_CRV_5G."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from openpilot.cereal import log

# Speed breakpoints in m/s: 0, 15, 30, 45, 56, 78 mph.
V_BP = (0.0, 6.7, 13.4, 20.0, 25.0, 35.0)
# Set speeds <= 55 mph stay in City mode; >= 65 mph use Freeway mode (smooth blend across 55-65 mph).
FREEWAY_BLEND_BP = (24.6, 29.1)
TURN_LAT_BP = (1.0, 2.5)
TURN_ACCEL_FLOOR = 0.50
CITY_GAP_FEATHER_MPS = 4.5
FREEWAY_GAP_FEATHER_MPS = 3.0
STANDSTILL_GAP_SPEED_BP = (0.5, 2.0)


@dataclass(frozen=True)
class _Profile:
  a_city: tuple[float, ...]
  j_city: tuple[float, ...]
  a_hwy: tuple[float, ...]
  j_hwy: tuple[float, ...]
  a_hold: float


RELAXED_PROFILE = _Profile(
  a_city=(0.80, 0.68, 0.48, 0.40, 0.36, 0.32),
  j_city=(0.60, 0.45, 0.34, 0.28, 0.24, 0.20),
  a_hwy=(0.80, 0.74, 0.65, 0.58, 0.50, 0.42),
  j_hwy=(0.60, 0.52, 0.44, 0.40, 0.34, 0.28),
  a_hold=0.25,
)
STANDARD_PROFILE = _Profile(
  a_city=(0.95, 0.82, 0.58, 0.48, 0.44, 0.38),
  j_city=(0.75, 0.55, 0.42, 0.35, 0.30, 0.25),
  a_hwy=(0.95, 0.90, 0.80, 0.72, 0.62, 0.52),
  j_hwy=(0.75, 0.65, 0.55, 0.50, 0.42, 0.36),
  a_hold=0.30,
)
AGGRESSIVE_PROFILE = _Profile(
  a_city=(1.25, 1.05, 0.80, 0.65, 0.58, 0.50),
  j_city=(1.10, 0.85, 0.65, 0.52, 0.44, 0.38),
  a_hwy=(1.25, 1.15, 1.00, 0.90, 0.78, 0.65),
  j_hwy=(1.10, 0.95, 0.80, 0.70, 0.58, 0.48),
  a_hold=0.40,
)


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return (str(cp.carFingerprint) == 'HONDA_CRV_5G' and bool(cp.openpilotLongitudinalControl) and
          not cp.passive and not cp.dashcamOnly and not cp.notCar)


def select_profile(personality) -> _Profile:
  """Map LongitudinalPersonality cleanly to a City/Freeway table profile."""
  if personality == log.LongitudinalPersonality.relaxed:
    return RELAXED_PROFILE
  if personality == log.LongitudinalPersonality.aggressive:
    return AGGRESSIVE_PROFILE
  return STANDARD_PROFILE


def freeway_weight(v_ego: float, v_cruise: float | None = None) -> float:
  """0.0 at <= 55 mph (City), 1.0 at >= 65 mph (Freeway), smooth linear blend between."""
  v_ref = max(0.0, float(v_ego))
  if v_cruise is not None:
    v_ref = max(v_ref, max(0.0, float(v_cruise)))
  return float(np.interp(v_ref, FREEWAY_BLEND_BP, (0.0, 1.0)))


def comfort_accel(v_ego: float, profile: _Profile, v_cruise: float | None = None) -> float:
  """Piecewise-linear positive acceleration ceiling blended by City/Freeway regime."""
  v = max(0.0, float(v_ego))
  w = freeway_weight(v, v_cruise)
  a_c = float(np.interp(v, V_BP, profile.a_city))
  a_h = float(np.interp(v, V_BP, profile.a_hwy))
  return (1.0 - w) * a_c + w * a_h


def comfort_jerk(v_ego: float, profile: _Profile, v_cruise: float | None = None) -> float:
  """Piecewise-linear positive jerk ceiling blended by City/Freeway regime."""
  v = max(0.0, float(v_ego))
  w = freeway_weight(v, v_cruise)
  j_c = float(np.interp(v, V_BP, profile.j_city))
  j_h = float(np.interp(v, V_BP, profile.j_hwy))
  return (1.0 - w) * j_c + w * j_h


def turn_scale(lat_accel: float) -> float:
  """Soften positive throttle ceiling during sharper turns."""
  ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
  return float(np.interp(ay, TURN_LAT_BP, (1.0, TURN_ACCEL_FLOOR)))


def accel_envelope(v_ego: float, v_cruise: float, lat_accel: float, profile: _Profile) -> float:
  """Combined City/Freeway speed ceiling, cruise-gap feathering, and turn comfort envelope."""
  v = max(0.0, float(v_ego))
  vc = max(0.0, float(v_cruise))
  w = freeway_weight(v, vc)
  a_base = comfort_accel(v, profile, vc)
  dv = max(0.0, vc - v)
  gap_feather = (1.0 - w) * CITY_GAP_FEATHER_MPS + w * FREEWAY_GAP_FEATHER_MPS
  w_gap = float(np.interp(v, STANDSTILL_GAP_SPEED_BP, (0.0, 1.0)))
  a_gap = float(np.interp(dv, (0.0, gap_feather), (profile.a_hold, a_base)))
  return ((1.0 - w_gap) * a_base + w_gap * a_gap) * turn_scale(lat_accel)


class CrvSmoothLaunch:
  """Simple 1st-order City/Freeway positive throttle shaper for HONDA_CRV_5G; never alters braking or throttle cuts."""

  def __init__(self, cp, dt: float):
    self.enabled = eligible(cp)
    self.dt = float(dt)

  def step(self, *, target: float, prev_target: float, v_ego: float, v_cruise: float,
           personality, standstill: bool, should_stop: bool, reset_state: bool,
           gas_pressed: bool, brake_pressed: bool, lat_accel: float = 0.0) -> float:
    if (not self.enabled or not math.isfinite(target) or reset_state or gas_pressed or
        should_stop or brake_pressed or target <= 0.0):
      return target

    v = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
    vc = max(0.0, float(v_cruise)) if math.isfinite(v_cruise) else v
    a_prev = max(0.0, float(prev_target)) if math.isfinite(prev_target) else 0.0
    ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
    profile = select_profile(personality)

    a_des = min(float(target), accel_envelope(v, vc, ay, profile))
    if a_des <= a_prev:
      return a_des
    return min(a_des, a_prev + comfort_jerk(v, profile, vc) * self.dt)
