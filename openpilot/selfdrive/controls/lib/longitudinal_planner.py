#!/usr/bin/env python3
import os
from time import monotonic_ns

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.curve_braking_assist import CurveBrakingAssist, CurveFrame, stock_curve_high_lat
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.approach import approach_accel
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import E2ESetSpeedController
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
# CR-V Staging reaches Zoompilot's highway approach pace at 16 m/s instead of 14.
CRV_STAGING_APPROACH_JERK_BP = (8., 16.)  # m/s
REPLAY = "REPLAY" in os.environ


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL, *, staging_assist=False):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.e2e_set_speed = E2ESetSpeedController(dt=dt, param="PbmStagingSetSpeedAssist") if staging_assist else None
    self.curve_speed = CurveSpeed(dt)
    self.curve_braking_assist = CurveBrakingAssist(dt) if staging_assist else None
    self.curve_braking_assist_active = False

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _curve_target(self, sm, a_prev, v_cruise, reset_state) -> tuple[float, float]:
    """Return the model candidate and the separate acceleration-assist inhibit offset."""
    model, roll = sm['modelV2'], sm['vehicleParameters'].roll
    raw_e2e = model.action.desiredAcceleration
    cba = self.curve_braking_assist
    if cba is not None:
      cba_e2e, self.curve_braking_assist_active = cba.update(
        sm, a_e2e=raw_e2e, a_prev=float(a_prev), v_cruise=v_cruise, reset_state=bool(reset_state),
        is_e2e=self.openpilot_longitudinal, now_ns=None if REPLAY else monotonic_ns())
      if cba.enabled or not cba.stock_curve_slowdown:
        # Honda ATM f182881d: confirmation hands off even when the model is already braking enough.
        frame = cba.frame_status
        stock_allowed = cba.stock_curve_slowdown and not cba.curve_sustained and frame != CurveFrame.INVALID
        if not stock_allowed or frame == CurveFrame.FIRST:
          self.curve_speed.reset()
        if stock_allowed and frame != CurveFrame.REPEAT:
          self.curve_speed.update(model, roll)
        stock_offset = self.curve_speed.accel_offset
        # The high-lateral-acceleration check blocks SSA/Accel Boost without adding braking.
        inhibit = frame == CurveFrame.INVALID or stock_curve_high_lat(model, roll)
        return min(raw_e2e + stock_offset, cba_e2e), min(stock_offset, -0.5 if inhibit else 0.0, cba.last_delta)

    # Leave Staging's existing stock and SCC Vision behavior intact at the defaults.
    offset = self.curve_speed.update(model, roll)
    return raw_e2e + offset, offset

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      if self.curve_braking_assist is not None:
        self.curve_braking_assist.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    output_a_target_e2e, curve_offset = self._curve_target(sm, prev_output_a_target, v_cruise, reset_state)
    # Zoompilot keeps both filters current and uses the boosted request as soon as SSA is off.
    assist = self.e2e_set_speed
    output_a_target_e2e_boosted = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    if assist is None or not assist.enabled:
      output_a_target_e2e = output_a_target_e2e_boosted
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    previous_cruise = self.a_cruise
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    # Advance StopHold once before SSA so it sees the release on the current frame.
    self.output_should_stop = output_should_stop_mpc or cruise_should_stop or output_should_stop_e2e
    if assist is not None:
      # Use Zoompilot's approach limit and the previous cruise request, after Staging's speed and curve limits.
      approach = approach_accel(v_ego, v_cruise, getattr(personality, "raw", personality), jerk_bp=CRV_STAGING_APPROACH_JERK_BP)
      floor = min(float(output_a_target_mpc), float(previous_cruise), approach)
      cs, cc = sm['carState'], sm['carControl']
      inhibit = (reset_state or sm['controlsState'].forceDecel or not sm['selfdriveState'].enabled or not cc.longActive or cc.cruiseControl.override or
                 cs.gasPressed or cs.brakePressed or not cs.canValid or cs.canTimeout or curve_offset != 0. or self.fcw or
                 not sm.all_checks(['modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'vehicleParameters']))
      output_a_target_e2e = assist.update(sm, output_a_target_e2e, floor, True, inhibit, sm['controlsState'].curvature * v_ego ** 2,
                                          stop_hold=self.output_should_stop)

    candidates = [(output_a_target_mpc, self.mpc.source),
                  (self.a_cruise, LongitudinalPlanSource.cruise),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e)]

    output_a_target, self.mpc.source = min(candidates, key=lambda c: c[0])
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def _fill_control_fields(self, plan, sm):
    plan.allowBrake = True

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    self._fill_control_fields(longitudinalPlan, sm)

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
