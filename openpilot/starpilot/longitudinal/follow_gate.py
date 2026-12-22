"""
Stock planner "Follow Distance From Planner" (param StockFollowMpcWins, default off): while steadily following a confirmed lead,
the lead MPC candidate wins over the driving model's e2e candidate.

In Experimental mode the e2e candidate is in the planner's min(), and the model often holds the car well behind a lead compared to
the planner's personality gap. This gate returns a floor for the e2e candidate: the planner does
output_a_target_e2e = max(output_a_target_e2e, floor), so the e2e candidate is only ever raised, never above the lead MPC candidate,
and min(lead MPC, cruise, e2e, ...) can never come out above min(lead MPC, cruise, ...). It adds no authority of its own.

The gate is open only for a steady follow (every condition in update()); anything uncertain keeps the model's candidate exactly as
stock. The floor above the model's accel rises at most RISE_JERK; when the gate closes, or the lead MPC target drops, it is gone in
the same frame. Pure python: no planner, MPC or cereal-message dependency beyond SSA's lead_confirmed helper and curve estimate.
"""
import math

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.longitudinal.set_speed_assist.controller import (
  HORIZON_MASK, LaneChangeState, lateral_accel_ahead, lead_confirmed)

PARAM = "StockFollowMpcWins"
PARAMS_UPDATE_PERIOD = 1.0  # s, at most one read of the setting per second
MIN_SPEED = 8.0  # m/s: below this (stop-and-go, launches) the model keeps the candidate
LAT_ACCEL_MAX = 0.6  # m/s^2, SSA's FADE_LAT_BP[0]: a bend at or above this keeps the model
PLAN_DROP_STOP = 2.0  # m/s the model's 10 s plan sheds (v_ego - lowest planned speed): a stop or slowdown the model owns
LEAD_BRAKING_A = -0.5  # m/s^2, the lead's acceleration (aLeadK) below this: braking
LEAD_CLOSING_V = -1.0  # m/s, vRel below this: closing fast
MODEL_BRAKING_A = -0.3  # m/s^2, the model's own accel below this: it brakes, and its candidate stays
RISE_JERK = 0.2  # m/s^3, how fast the floor may lift the candidate (SSA's RISE_JERK)
DT = 0.05  # s, DT_MDL


def saved_on(params) -> bool:
  """True when the setting is saved on (raw b'1'); unset, unreadable, unknown to the params library or anything else is off."""
  try:
    from openpilot.starpilot.saved_source import read_saved
    raw, readable = read_saved(params, PARAM, 8)
    return bool(readable and raw == b'1')
  except Exception:
    return False


def _default_params():
  from openpilot.common.params import Params
  return Params()


class FollowGate:
  def __init__(self, params=None, dt: float = DT):
    self.params = params  # made on the first read when not given: a missing params store reads as off
    self.dt = dt
    self.params_frames = max(1, int(PARAMS_UPDATE_PERIOD / dt))
    self.frame = -1
    self.enabled = False
    self.candidate = None  # last frame's e2e candidate with the floor in it; None while the gate is closed
    self.is_open = False

  def reset(self) -> None:
    self.candidate = None
    self.is_open = False

  def _read_enabled(self) -> bool:
    try:
      if self.params is None:
        self.params = _default_params()
      return saved_on(self.params)
    except Exception:
      return False

  def update(self, sm, *, a_model: float, a_e2e: float, a_mpc: float, a_cruise: float, reset_state: bool, fcw: bool) -> float | None:
    """The floor for the e2e candidate, or None (gate closed: e2e exactly as stock).

    a_model: the model's own accel (desiredAcceleration plus the curve offset), before Set Speed Assist or Accel Boost.
    a_e2e: the e2e candidate the planner is about to put in its min().
    a_mpc: the lead MPC candidate in that min(). a_cruise: the cruise candidate. reset_state: not engaged, or the driver is
    controlling the speed. fcw: the planner's forward collision warning."""
    self.frame += 1
    if self.frame % self.params_frames == 0:
      self.enabled = self._read_enabled()
    if (not self.enabled or reset_state or not math.isfinite(a_e2e) or
        not self._steady_follow(sm, a_model, a_mpc, a_cruise, fcw)):
      self.reset()
      return None
    # rises from the e2e candidate at RISE_JERK (faster only as the model's own accel rises: that is never held back); the lead MPC
    # candidate is a hard ceiling, and a lower target takes it at once
    prev = a_e2e if self.candidate is None else max(self.candidate, a_e2e)
    floor = min(float(a_mpc), prev + RISE_JERK * self.dt)
    self.candidate = max(a_e2e, floor)
    self.is_open = True
    return floor

  @staticmethod
  def _steady_follow(sm, a_model, a_mpc, a_cruise, fcw) -> bool:
    try:
      cs, md, lead = sm['carState'], sm['modelV2'], sm['radarState'].leadOne
      v_ego = float(cs.vEgo)
      if not (lead.present and v_ego >= MIN_SPEED and not fcw):
        return False
      if not lead_confirmed(sm, lead):  # SSA's confirmed lead: radar bank + modelV2.leadsV3[0] agreement
        return False
      vel = np.asarray(md.velocity.x, dtype=float)
      yaw_rate = np.asarray(md.orientationRate.z, dtype=float)
      a_lead = float(lead.aLeadK)
      if (len(vel) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N or
          not (np.isfinite(vel).all() and np.isfinite(yaw_rate).all()) or
          not all(math.isfinite(x) for x in (a_model, a_mpc, a_cruise, a_lead, float(lead.vRel), v_ego, float(sm['controlsState'].curvature)))):
        return False
      return bool(
        a_cruise > a_mpc and  # the set speed does not bind
        not (md.action.shouldStop or md.meta.hardBrakePredicted) and
        v_ego - float(np.min(vel[HORIZON_MASK])) < PLAN_DROP_STOP and
        lateral_accel_ahead(vel, yaw_rate, v_ego, sm['controlsState'].curvature * v_ego ** 2) < LAT_ACCEL_MAX and
        not (cs.leftBlinker or cs.rightBlinker) and md.meta.laneChangeState == LaneChangeState.off and
        not (getattr(cs, 'stockFcw', False) or getattr(cs, 'stockAeb', False) or cs.gasPressed or cs.brakePressed) and
        a_lead >= LEAD_BRAKING_A and float(lead.vRel) >= LEAD_CLOSING_V and
        a_model >= MODEL_BRAKING_A)
    except (KeyError, AttributeError, TypeError, ValueError):
      return False
