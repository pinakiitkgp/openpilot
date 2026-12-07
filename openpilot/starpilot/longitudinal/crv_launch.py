"""Clean City (< 50 mph) vs. Freeway (> 50 mph) positive throttle shaper for HONDA_CRV_5G."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from openpilot.cereal import log

# Speed breakpoints in m/s: 0, 15, 45, 56, 78 mph (City/Freeway transition centered on 50 mph = 22.35 m/s).
V_BP = (0.0, 6.7, 20.0, 25.0, 35.0)
TURN_LAT_BP = (1.0, 2.5)
TURN_ACCEL_FLOOR = 0.50
GAP_FEATHER_MPS = 3.0
STANDSTILL_GAP_SPEED_BP = (0.5, 2.0)


@dataclass(frozen=True)
class _Profile:
  a_vals: tuple[float, ...]
  j_vals: tuple[float, ...]
  a_hold: float


RELAXED_PROFILE = _Profile(
  a_vals=(1.10, 0.95, 0.70, 0.45, 0.38),
  j_vals=(1.10, 0.72, 0.55, 0.35, 0.30),
  a_hold=0.30,
)
STANDARD_PROFILE = _Profile(
  a_vals=(1.35, 1.15, 0.85, 0.55, 0.45),
  j_vals=(1.35, 0.90, 0.70, 0.42, 0.35),
  a_hold=0.35,
)
AGGRESSIVE_PROFILE = _Profile(
  a_vals=(1.60, 1.40, 1.10, 0.75, 0.65),
  j_vals=(1.60, 1.15, 0.90, 0.60, 0.50),
  a_hold=0.45,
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


def comfort_accel(v_ego: float, profile: _Profile) -> float:
  """Piecewise-linear positive acceleration ceiling by speed."""
  return float(np.interp(max(0.0, float(v_ego)), V_BP, profile.a_vals))


def comfort_jerk(v_ego: float, profile: _Profile) -> float:
  """Piecewise-linear positive jerk ceiling by speed."""
  return float(np.interp(max(0.0, float(v_ego)), V_BP, profile.j_vals))


def turn_scale(lat_accel: float) -> float:
  """Soften positive throttle ceiling during sharper turns."""
  ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
  return float(np.interp(ay, TURN_LAT_BP, (1.0, TURN_ACCEL_FLOOR)))


def accel_envelope(v_ego: float, v_cruise: float, lat_accel: float, profile: _Profile) -> float:
  """Combined City/Freeway speed ceiling, cruise-gap feathering, and turn comfort envelope."""
  v = max(0.0, float(v_ego))
  vc = max(0.0, float(v_cruise))
  a_base = comfort_accel(v, profile)
  dv = max(0.0, vc - v)
  w_gap = float(np.interp(v, STANDSTILL_GAP_SPEED_BP, (0.0, 1.0)))
  a_gap = float(np.interp(dv, (0.0, GAP_FEATHER_MPS), (profile.a_hold, a_base)))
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
    return min(a_des, a_prev + comfort_jerk(v, profile) * self.dt)
