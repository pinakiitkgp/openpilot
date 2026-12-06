"""Unified continuous all-speed S-curve throttle shaper for HONDA_CRV_5G."""

from __future__ import annotations

from dataclasses import dataclass
import math

from openpilot.cereal import log


@dataclass(frozen=True)
class _Profile:
  a_zero: float
  a_floor: float
  a_hold: float
  v_scale: float
  j_zero: float
  j_floor: float
  v_j_scale: float
  snap_up: float
  snap_dn: float


RELAXED_PROFILE = _Profile(
  a_zero=1.00, a_floor=0.40, a_hold=0.30, v_scale=5.5,
  j_zero=0.62, j_floor=0.30, v_j_scale=5.0, snap_up=1.6, snap_dn=1.4,
)
STANDARD_PROFILE = _Profile(
  a_zero=1.05, a_floor=0.46, a_hold=0.35, v_scale=6.0,
  j_zero=0.72, j_floor=0.35, v_j_scale=5.0, snap_up=2.0, snap_dn=1.6,
)
AGGRESSIVE_PROFILE = _Profile(
  a_zero=1.30, a_floor=0.85, a_hold=0.45, v_scale=8.0,
  j_zero=1.15, j_floor=0.65, v_j_scale=7.0, snap_up=3.2, snap_dn=2.4,
)

GAP_KNEE_MPS = 3.0
STANDSTILL_GAP_BLEND_MPS = 0.5
TURN_LAT_COMFORT_MPS2 = 1.6
TURN_ACCEL_FLOOR = 0.45


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return (str(cp.carFingerprint) == 'HONDA_CRV_5G' and bool(cp.openpilotLongitudinalControl) and
          not cp.passive and not cp.dashcamOnly and not cp.notCar)


def select_profile(personality) -> _Profile:
  """Map LongitudinalPersonality cleanly to one continuous physics profile."""
  if personality == log.LongitudinalPersonality.relaxed:
    return RELAXED_PROFILE
  if personality == log.LongitudinalPersonality.aggressive:
    return AGGRESSIVE_PROFILE
  return STANDARD_PROFILE


def comfort_accel(v_ego: float, profile: _Profile) -> float:
  """Single C-infinity speed comfort ceiling from 0 to 90+ mph (no piecewise seams)."""
  v = max(0.0, float(v_ego))
  return profile.a_floor + (profile.a_zero - profile.a_floor) / (1.0 + v / profile.v_scale)


def comfort_jerk(v_ego: float, profile: _Profile) -> float:
  """Single C-infinity upward jerk ceiling from 0 to 90+ mph."""
  v = max(0.0, float(v_ego))
  return profile.j_floor + (profile.j_zero - profile.j_floor) / (1.0 + v / profile.v_j_scale)


def turn_scale(lat_accel: float) -> float:
  """Smoothly soften throttle demand during cornering and bloom out as steering unwinds."""
  ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
  return TURN_ACCEL_FLOOR + (1.0 - TURN_ACCEL_FLOOR) / (1.0 + (ay / TURN_LAT_COMFORT_MPS2) ** 2)


def accel_envelope(v_ego: float, v_cruise: float, lat_accel: float, profile: _Profile) -> float:
  """Combined continuous speed, set-speed gap, and turn comfort envelope."""
  v = max(0.0, float(v_ego))
  vc = max(0.0, float(v_cruise))
  a_base = comfort_accel(v, profile)
  dv = max(0.0, vc - v)
  # Standstill keeps full breakaway headroom even at low target speeds; moving speeds feather gently into v_cruise.
  w_gap = v / (v + STANDSTILL_GAP_BLEND_MPS)
  a_gap = profile.a_hold + max(0.0, a_base - profile.a_hold) * math.tanh(dv / GAP_KNEE_MPS)
  a_speed = (1.0 - w_gap) * a_base + w_gap * a_gap
  return a_speed * turn_scale(lat_accel)


class CrvSmoothLaunch:
  """Unified continuous S-curve positive throttle shaper for HONDA_CRV_5G; never alters braking or throttle cuts."""

  def __init__(self, cp, dt: float):
    self.enabled = eligible(cp)
    self.dt = float(dt)
    self._jerk = 0.0

  def step(self, *, target: float, prev_target: float, v_ego: float, v_cruise: float,
           personality, standstill: bool, should_stop: bool, reset_state: bool,
           gas_pressed: bool, brake_pressed: bool, lat_accel: float = 0.0) -> float:
    if not self.enabled or not math.isfinite(target):
      return target
    if reset_state or gas_pressed or should_stop or brake_pressed or target <= 0.0:
      self._jerk = 0.0
      return target

    v = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
    vc = max(0.0, float(v_cruise)) if math.isfinite(v_cruise) else v
    a_prev = max(0.0, float(prev_target)) if math.isfinite(prev_target) else 0.0
    ay = abs(float(lat_accel)) if math.isfinite(lat_accel) else 0.0
    profile = select_profile(personality)

    a_des = min(float(target), accel_envelope(v, vc, ay, profile))
    if a_des <= a_prev:
      self._jerk = 0.0
      return a_des

    # Critically damped 2nd-order S-curve: snap-bounded ease-in and square-root ease-out into a_des.
    err = a_des - a_prev
    j_max = comfort_jerk(v, profile)
    j_brake = math.sqrt(2.0 * profile.snap_dn * err)
    j_des = min(j_max, j_brake)
    j_next = max(0.0, min(j_des, self._jerk + profile.snap_up * self.dt))
    a_next = min(a_des, a_prev + j_next * self.dt)
    self._jerk = j_next if a_next < a_des else 0.0
    return a_next
