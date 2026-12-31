import numpy as np

from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.values import HondaFlags
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.nrdr.features.longitudinal.mvl_accel_boost import AccelBoost
from openpilot.nrdr.features.longitudinal.pbm_tuning import load_tune
from openpilot.nrdr.features.longitudinal.standard_accel_boost import AccelBoostSP
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.approach import approach_accel
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import E2ESetSpeedController
from openpilot.nrdr.features.longitudinal.mvl_econ import econ_cruise_accel
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.nrdr.features.longitudinal.mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.nrdr.features.longitudinal.mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner as StagingPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.nrdr.features.longitudinal.longitudinal_planner import CRUISE_ACCEL_VALUES, c3_personality_accel_max

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
V_CRUISE_MAX = 145  # Pinned donor ceiling; the host's 169 km/h is legacy-only.
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, dt, personality, cruise_values=CRUISE_ACCEL_VALUES):
  # Restore the fixed nrdr ceilings without changing MVL learning or braking.
  max_accel = min(ACCEL_MAX, np.interp(v_ego, J_CRUISE_BP, cruise_values))
  personality_ceiling = c3_personality_accel_max(v_ego, personality)
  if personality_ceiling is not None:
    max_accel = min(max_accel, personality_ceiling)
  target_accel = np.clip(v_cruise - v_ego, A_CRUISE_MIN, max_accel)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class MvlLongitudinalPlanner(StagingPlanner):
  def _update_curve_speed(self):
    # MVL leaves curve targets to the staging Smart Cruise Control overlay.
    pass

  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    params = Params()
    self.tune = load_tune(Mode.MVL, params)
    self.cruise_values = np.minimum(np.asarray(CRUISE_ACCEL_VALUES) * self.tune.a_cruise_max_scale, ACCEL_MAX)
    self.mpc = LongitudinalMpc(dt=dt, mvl_enabled=True, drive_tune=self.tune)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.sp_boost = AccelBoostSP() if params.get_bool("PbmMvlBoost") else None
    self.e2e_set_speed = E2ESetSpeedController(params=params, dt=dt)
    self.curve_speed = None

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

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

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    personality = 3 if self.CP.flags & HondaFlags.PBM_ECON else sm['selfdriveState'].personality.raw
    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    self.mpc.update(sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t = self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = bool(v_ego < self.tune.v_ego_stopping and output_a_target_mpc < 0.1)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    previous_cruise = self.a_cruise
    self.a_cruise = (econ_cruise_accel(v_cruise, v_ego, previous_cruise, self.dt, self.cruise_values)
                     if personality == 3 else
                     get_cruise_accel(v_cruise, v_ego, previous_cruise, self.dt, personality, self.cruise_values))
    cruise_should_stop = bool(v_ego < self.tune.v_ego_stopping and self.a_cruise < 0.1)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    is_e2e = not self.CP.flags & HondaFlags.PBM_ACC_ONLY
    stopping = output_should_stop_e2e or output_should_stop_mpc or cruise_should_stop
    inactive = (reset_state or stopping or sm['controlsState'].forceDecel or sm['carState'].brakePressed or
                not sm['selfdriveState'].enabled)
    override = sm['carControl'].cruiseControl.override or sm['carState'].gasPressed or not sm['carControl'].longActive
    # NRDR uses last frame's cruise candidate for assist. Never stack assist with either boost.
    floor = min(float(output_a_target_mpc), float(previous_cruise), approach_accel(v_ego, v_cruise, personality))
    output_a_target_e2e = self.e2e_set_speed.update(
      sm, output_a_target_e2e, floor, is_e2e, inactive or override, sm['controlsState'].curvature * v_ego ** 2)
    assist = self.e2e_set_speed.enabled or self.e2e_set_speed.lift > 0.
    if self.sp_boost is not None:
      if not is_e2e or inactive or override or assist:
        self.sp_boost.reset()
      else:
        output_a_target_e2e = self.sp_boost.update(sm, output_a_target_e2e, personality)
    elif not is_e2e or assist or stopping or sm['controlsState'].forceDecel or sm['carState'].brakePressed or not sm['selfdriveState'].enabled:
      self.accel_boost.reset()
    elif not inactive or sm['carState'].gasPressed:
      # The native MVL boost learns from deliberate accelerator overrides.
      output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, output_a_target_mpc, self.a_cruise)
    if is_e2e:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
