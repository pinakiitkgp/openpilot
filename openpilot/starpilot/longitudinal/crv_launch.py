"""Smooth standstill/low-speed throttle launch shaping for HONDA_CRV_5G."""

from __future__ import annotations

import numpy as np

from openpilot.cereal import log

ARM_SPEED_MPS = 2.5
EXIT_SPEED_MPS = 22.5
EXIT_CRUISE_MARGIN_MPS = 0.8
LAUNCH_BP_MPS = [0.0, 1.5, 6.0, 12.0, 18.0, 22.5]
STANDARD_CAP_MPS2 = [1.05, 1.15, 1.15, 1.05, 0.90, 0.85]
AGGRESSIVE_CAP_MPS2 = [1.15, 1.30, 1.30, 1.20, 1.05, 1.00]
RAMP_JERK_STANDARD = 0.75
RAMP_JERK_AGGRESSIVE = 0.90


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return (str(cp.carFingerprint) == 'HONDA_CRV_5G' and bool(cp.openpilotLongitudinalControl) and
          not cp.passive and not cp.dashcamOnly and not cp.notCar)


class CrvSmoothLaunch:
  """Shape standstill/low-speed positive acceleration for HONDA_CRV_5G without touching braking."""

  def __init__(self, cp, dt: float):
    self.enabled = eligible(cp)
    self.dt = float(dt)
    self.launch_active = False

  def step(self, *, target: float, prev_target: float, v_ego: float, v_cruise: float,
           personality, standstill: bool, should_stop: bool, reset_state: bool,
           gas_pressed: bool, brake_pressed: bool) -> float:
    if not self.enabled:
      return target
    if reset_state or gas_pressed:
      self.launch_active = False
      return target
    if standstill or v_ego < ARM_SPEED_MPS:
      self.launch_active = True
    elif v_ego >= EXIT_SPEED_MPS or v_ego >= max(0.0, v_cruise - EXIT_CRUISE_MARGIN_MPS):
      self.launch_active = False

    if not self.launch_active or should_stop or brake_pressed or target <= 0.0:
      return target

    aggressive = personality == log.LongitudinalPersonality.aggressive
    cap = float(np.interp(v_ego, LAUNCH_BP_MPS, AGGRESSIVE_CAP_MPS2 if aggressive else STANDARD_CAP_MPS2))
    gap = max(0.0, v_cruise - v_ego)
    ramp_off = float(np.interp(gap, [0.0, 1.0, 3.5], [0.0, 0.45, cap]))
    cap = min(cap, ramp_off)
    j_up = RAMP_JERK_AGGRESSIVE if aggressive else RAMP_JERK_STANDARD
    ramp_cap = max(0.0, prev_target) + j_up * self.dt
    return min(target, cap, ramp_cap)
