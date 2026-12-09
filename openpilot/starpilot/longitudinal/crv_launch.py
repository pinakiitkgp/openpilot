"""Clean City (<= 50 mph) vs. Freeway (>= 60 mph) positive throttle shaper for HONDA_CRV_5G."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from openpilot.cereal import log

# Speed breakpoints in m/s: 0, 15, 20, 30, 45, 56, 78 mph.
V_BP = (0.0, 6.7, 8.9, 13.4, 20.0, 25.0, 35.0)
# Set speeds <= 50 mph stay in City mode; >= 60 mph use Freeway mode (smooth blend across 50-60 mph).
FREEWAY_BLEND_BP = (22.4, 26.8)
TURN_LAT_BP = (1.0, 2.5)
TURN_ACCEL_FLOOR = 0.50
STANDSTILL_GAP_SPEED_BP = (0.5, 2.0)


@dataclass(frozen=True)
class _Profile:
  a_city: tuple[float, ...]
  j_city: tuple[float, ...]
  a_hwy: tuple[float, ...]
  j_hwy: tuple[float, ...]
  j_glide_city: float
  j_glide_hwy: float


RELAXED_PROFILE = _Profile(
  a_city=(1.00, 0.84, 0.68, 0.56, 0.48, 0.42, 0.35),
  j_city=(1.10, 0.80, 0.73, 0.58, 0.46, 0.38, 0.32),
  a_hwy=(1.00, 0.94, 0.91, 0.84, 0.74, 0.64, 0.54),
  j_hwy=(1.10, 0.88, 0.81, 0.66, 0.54, 0.44, 0.36),
  j_glide_city=0.036,
  j_glide_hwy=0.055,
)
STANDARD_PROFILE = _Profile(
  a_city=(1.25, 1.04, 0.83, 0.66, 0.56, 0.48, 0.40),
  j_city=(1.50, 1.05, 0.95, 0.75, 0.58, 0.48, 0.40),
  a_hwy=(1.25, 1.18, 1.14, 1.05, 0.92, 0.80, 0.68),
  j_hwy=(1.50, 1.15, 1.05, 0.85, 0.68, 0.56, 0.46),
  j_glide_city=0.050,
  j_glide_hwy=0.075,
)
AGGRESSIVE_PROFILE = _Profile(
  a_city=(1.45, 1.22, 0.98, 0.80, 0.70, 0.60, 0.50),
  j_city=(1.80, 1.25, 1.14, 0.92, 0.72, 0.60, 0.50),
  a_hwy=(1.45, 1.36, 1.31, 1.20, 1.06, 0.92, 0.78),
  j_hwy=(1.80, 1.38, 1.27, 1.05, 0.85, 0.70, 0.58),
  j_glide_city=0.068,
  j_glide_hwy=0.100,
)


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return (str(getattr(cp, 'carFingerprint', '')) == 'HONDA_CRV_5G' and
          bool(getattr(cp, 'openpilotLongitudinalControl', False)) and
          not getattr(cp, 'passive', False) and not getattr(cp, 'dashcamOnly', False) and
          not getattr(cp, 'notCar', False))


def select_profile(personality) -> _Profile:
  """Map LongitudinalPersonality cleanly to a City/Freeway table profile."""
  if personality == log.LongitudinalPersonality.relaxed:
    return RELAXED_PROFILE
  if personality == log.LongitudinalPersonality.aggressive:
    return AGGRESSIVE_PROFILE
  return STANDARD_PROFILE


def freeway_weight(v_ego: float, v_cruise: float | None = None) -> float:
  """0.0 at <= 50 mph (City), 1.0 at >= 60 mph (Freeway), smooth linear blend between."""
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


def glide_jerk(v_ego: float, profile: _Profile, v_cruise: float | None = None) -> float:
  """Constant negative-jerk rate (m/s^3) for kinematic approach glide into set speed."""
  w = freeway_weight(v_ego, v_cruise)
  return (1.0 - w) * profile.j_glide_city + w * profile.j_glide_hwy


def turn_scale(lat_accel: float) -> float:
  """Soften positive throttle ceiling during sharper turns."""
  ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
  return float(np.interp(ay, TURN_LAT_BP, (1.0, TURN_ACCEL_FLOOR)))


def accel_envelope(v_ego: float, v_cruise: float, lat_accel: float, profile: _Profile) -> float:
  """Combined City/Freeway speed ceiling, constant-jerk kinematic glide, and turn comfort envelope."""
  v = max(0.0, float(v_ego))
  vc = max(0.0, float(v_cruise))
  a_base = comfort_accel(v, profile, vc)
  dv = max(0.0, vc - v)
  j_glide = glide_jerk(v, profile, vc)
  a_glide = min(a_base, math.sqrt(2.0 * j_glide * dv))
  w_gap = float(np.interp(v, STANDSTILL_GAP_SPEED_BP, (0.0, 1.0)))
  return ((1.0 - w_gap) * a_base + w_gap * a_glide) * turn_scale(lat_accel)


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
