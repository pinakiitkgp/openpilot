"""Smooth standstill launch, post-gas handoff, and stock-ACC highway throttle shaping for HONDA_CRV_5G."""

from __future__ import annotations

import numpy as np

from openpilot.cereal import log

ARM_SPEED_MPS = 2.5
EXIT_SPEED_MPS = 22.5
EXIT_CRUISE_MARGIN_MPS = 0.8
LAUNCH_BP_MPS = [0.0, 1.5, 5.0, 9.0, 14.0, 22.5]
STANDARD_BP_MPS = [0.0, 1.5, 5.0, 9.0, 14.0, 25.0, 40.0]
STANDARD_CAP_MPS2 = [1.05, 1.05, 1.00, 0.85, 0.80, 0.80, 0.60]
AGGRESSIVE_CAP_MPS2 = [1.15, 1.30, 1.30, 1.20, 1.05, 1.00]
RAMP_JERK_STANDARD = 0.75
RAMP_JERK_HANDOFF = 0.60
RAMP_JERK_AGGRESSIVE = 0.90


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return (str(cp.carFingerprint) == 'HONDA_CRV_5G' and bool(cp.openpilotLongitudinalControl) and
          not cp.passive and not cp.dashcamOnly and not cp.notCar)


class CrvSmoothLaunch:
  """Shape standstill launch, post-gas handoff, and mid-speed Standard/Relaxed throttle for HONDA_CRV_5G without touching braking."""

  def __init__(self, cp, dt: float):
    self.enabled = eligible(cp)
    self.dt = float(dt)
    self.launch_active = False
    self.handoff_active = False
    self._was_gas_pressed = False

  def step(self, *, target: float, prev_target: float, v_ego: float, v_cruise: float,
           personality, standstill: bool, should_stop: bool, reset_state: bool,
           gas_pressed: bool, brake_pressed: bool) -> float:
    if not self.enabled:
      return target
    if reset_state:
      self.launch_active = False
      self.handoff_active = False
      self._was_gas_pressed = bool(gas_pressed)
      return target
    if gas_pressed:
      self.launch_active = False
      self.handoff_active = False
      self._was_gas_pressed = True
      return target

    released_gas = self._was_gas_pressed
    self._was_gas_pressed = False
    aggressive = personality == log.LongitudinalPersonality.aggressive
    cruise_exit = max(0.0, v_cruise - EXIT_CRUISE_MARGIN_MPS)

    if standstill or v_ego < ARM_SPEED_MPS:
      self.launch_active = True
      self.handoff_active = False
    elif released_gas and not aggressive and v_ego < cruise_exit:
      self.handoff_active = True

    if v_ego >= EXIT_SPEED_MPS:
      self.launch_active = False
    if v_ego >= cruise_exit:
      self.launch_active = False
      self.handoff_active = False

    if should_stop or brake_pressed or target <= 0.0:
      return target

    if aggressive:
      if not self.launch_active:
        return target
      cap = float(np.interp(v_ego, LAUNCH_BP_MPS, AGGRESSIVE_CAP_MPS2))
      gap = max(0.0, v_cruise - v_ego)
      ramp_off = float(np.interp(gap, [0.0, 1.0, 3.5], [0.0, 0.45, cap]))
      cap = min(cap, ramp_off)
      ramp_cap = max(0.0, prev_target) + RAMP_JERK_AGGRESSIVE * self.dt
      return min(target, cap, ramp_cap)

    cap = float(np.interp(v_ego, STANDARD_BP_MPS, STANDARD_CAP_MPS2))
    if self.launch_active:
      gap = max(0.0, v_cruise - v_ego)
      ramp_off = float(np.interp(gap, [0.0, 1.0, 3.5], [0.0, 0.45, cap]))
      cap = min(cap, ramp_off)
    out = min(target, cap)
    if self.launch_active:
      out = min(out, max(0.0, prev_target) + RAMP_JERK_STANDARD * self.dt)
    elif self.handoff_active:
      out = min(out, max(0.0, prev_target) + RAMP_JERK_HANDOFF * self.dt)
    return out
