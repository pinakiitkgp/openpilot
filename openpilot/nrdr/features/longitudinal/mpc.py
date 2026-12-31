import math
import time
import numpy as np
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
# WARNING: imports outside of constants will not trigger a rebuild
from openpilot.selfdrive.modeld.constants import index_function, ModelConstants
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU
from openpilot.nrdr.features.longitudinal.longitudinal_mpc import NrdrLongitudinalMpc, apply_standstill_gap
from openpilot.nrdr.features.longitudinal.long_tune import PERSONALITIES
from openpilot.nrdr.features.longitudinal.policy import longitudinal_personality
from openpilot.nrdr.features.longitudinal.mvl_econ import ECON_T_FOLLOW, ECON_JERK_FACTOR

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.acados_ocp_solver_pyx import AcadosOcpSolverCython

MODEL_NAME = "long"
LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource
MPC_SOURCES = (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1)

X_DIM = 3
U_DIM = 1
PARAM_DIM = 6
COST_E_DIM = 5
COST_DIM = COST_E_DIM + 1
CONSTR_DIM = 4

X_EGO_OBSTACLE_COST = 3.
X_EGO_COST = 0.
V_EGO_COST = 0.
A_EGO_COST = 0.
J_EGO_COST = 5.
A_CHANGE_COST = 200.
DANGER_ZONE_COST = 100.
CRASH_DISTANCE = .25
LEAD_DANGER_FACTOR = 0.75
LIMIT_COST = 1e6
ACADOS_SOLVER_TYPE = 'SQP_RTI'

# Fewer timestamps don't hurt performance and lead to
# much better convergence of the MPC with low iterations
N = 12
MAX_T = 10.0
T_IDXS_LST = [index_function(idx, max_val=MAX_T, max_idx=N) for idx in range(N+1)]

T_IDXS = np.array(T_IDXS_LST)
FCW_IDXS = T_IDXS < 5.0
T_DIFFS = np.diff(T_IDXS, prepend=[0.])
COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0
MIN_X_LEAD_FACTOR = 0.5

# model/radar fusion
RADAR_RESIDUAL_DECAY_T = 2.0
RADAR_RESIDUAL_W = np.exp(-T_IDXS / RADAR_RESIDUAL_DECAY_T)
CLIP_MODEL_LEAD_ACCEL = 2.0
LEAD_FALLBACK_RANGE = [2.5, 3.5]

def get_jerk_factor(personality=log.LongitudinalPersonality.standard):
  if personality==log.LongitudinalPersonality.relaxed:
    return 1.0
  elif personality==log.LongitudinalPersonality.standard:
    return 1.0
  elif personality==log.LongitudinalPersonality.aggressive:
    return 0.5
  elif personality==3:
    return ECON_JERK_FACTOR
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def get_T_FOLLOW(personality=log.LongitudinalPersonality.standard, *, radar_only=False):
  if radar_only and personality == log.LongitudinalPersonality.relaxed:
    return 1.75
  if personality in (log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard):
    return 1.45
  elif personality==log.LongitudinalPersonality.aggressive:
    return 1.25
  elif personality==3:
    return ECON_T_FOLLOW
  else:
    raise NotImplementedError("Longitudinal personality not supported")

def get_stopped_equivalence_factor(v_lead, brake=COMFORT_BRAKE):
  return (v_lead**2) / (2 * brake)

def get_safe_obstacle_distance(v_ego, t_follow):
  return (v_ego**2) / (2 * COMFORT_BRAKE) + t_follow * v_ego + STOP_DISTANCE

class LongitudinalMpc:
  def __init__(self, dt=DT_MDL, honda_bosch_a_radar: bool = False, *, nrdr_enabled: bool = False,
               mvl_enabled: bool = False, human_following: bool = False, drive_tune=None, mvl_fork: bool = False):
    self.dt = dt
    self.mvl_enabled = mvl_enabled
    self.mvl_fork = mvl_enabled and mvl_fork
    self.drive_tune = drive_tune
    self.nrdr = NrdrLongitudinalMpc(
      dt, T_IDXS, T_DIFFS, ACCEL_MIN, ACCEL_MAX, MIN_X_LEAD_FACTOR, ACCEL_MIN, cloudlog.warning,
      honda_bosch_a_radar=honda_bosch_a_radar, human_following=human_following,
    ) if nrdr_enabled and not mvl_enabled else None
    if self.nrdr is not None and drive_tune is not None:
      self.nrdr.tune = drive_tune
    self.tune = self.nrdr.tune if self.nrdr is not None else drive_tune
    self.solver = AcadosOcpSolverCython(MODEL_NAME, ACADOS_SOLVER_TYPE, N)
    self.reset()
    self.source = LongitudinalPlanSource.cruise

  def reset(self):
    self.solver.reset()
    if self.nrdr is not None:
      self.nrdr.reset()

    self.x_sol = np.zeros((N+1, X_DIM))
    self.u_sol = np.zeros((N, U_DIM))
    self.v_solution = np.zeros(N+1)
    self.a_solution = np.zeros(N+1)
    self.j_solution = np.zeros(N)
    self.a_prev = np.array(self.a_solution)
    self.yref = np.zeros((N+1, COST_DIM))

    for i in range(N):
      self.solver.cost_set(i, "yref", self.yref[i])
    self.solver.cost_set(N, "yref", self.yref[N][:COST_E_DIM])

    self.params = np.zeros((N+1, PARAM_DIM))
    for i in range(N+1):
      self.solver.set(i, 'x', np.zeros(X_DIM))

    self.last_cloudlog_t = 0
    self.crash_cnt = 0.0
    self.solution_status = 0
    # timers
    self.solve_time = 0.0
    self.x0 = np.zeros(X_DIM)
    self.lead_xv_0 = np.zeros((N+1, 2))
    self.lead_xv_1 = np.zeros((N+1, 2))
    self.set_weights()

  def set_cost_weights(self, cost_weights, constraint_cost_weights):
    W = np.asfortranarray(np.diag(cost_weights))
    for i in range(N):
      # TODO don't hardcode A_CHANGE_COST idx
      # reduce the cost on (a-a_prev) later in the horizon.
      W[4,4] = cost_weights[4] * np.interp(T_IDXS[i], [0.0, 1.0, 2.0], [1.0, 1.0, 0.0])
      self.solver.cost_set(i, 'W', W)
    # Setting the slice without the copy make the array not contiguous,
    # causing issues with the C interface.
    self.solver.cost_set(N, 'W', np.copy(W[:COST_E_DIM, :COST_E_DIM]))

    # Set L2 slack cost on lower bound constraints
    Zl = np.array(constraint_cost_weights)
    for i in range(N):
      self.solver.cost_set(i, 'Zl', Zl)

  def set_weights(self, prev_accel_constraint=True, personality=log.LongitudinalPersonality.standard):
    personality = longitudinal_personality(personality, self.mvl_enabled or self.nrdr is not None)
    if self.nrdr is not None:
      jerk_factor = self.nrdr.base_jerk(personality, get_jerk_factor)
      a_change_factor, jerk_factor = self.nrdr.jerk_factors(personality, jerk_factor, self.x0[1])
    else:
      a_change_factor = jerk_factor = get_jerk_factor(personality)
      if self.mvl_enabled and self.drive_tune is not None:
        a_change_factor, jerk_factor = self.drive_tune.mvl_costs(personality, jerk_factor, self.x0[1])
    a_change_cost = A_CHANGE_COST if prev_accel_constraint else 0
    cost_weights = [X_EGO_OBSTACLE_COST, X_EGO_COST, V_EGO_COST, A_EGO_COST, a_change_factor * a_change_cost, jerk_factor * J_EGO_COST]
    constraint_cost_weights = [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST]
    self.set_cost_weights(cost_weights, constraint_cost_weights)

  def set_cur_state(self, v, a):
    v_prev = self.x0[1]
    self.x0[1] = v
    self.x0[2] = a
    if abs(v_prev - v) > 2.:  # probably only helps if v < v_prev
      for i in range(N+1):
        self.solver.set(i, 'x', self.x0)

  @staticmethod
  def integrate_lead(x_lead, v_lead, a_lead_traj):
    v_lead_traj = np.clip(v_lead + np.cumsum(T_DIFFS * a_lead_traj), 0.0, 1e8)
    x_lead_traj = x_lead + np.cumsum(T_DIFFS * v_lead_traj)
    return np.column_stack((x_lead_traj, v_lead_traj))

  def process_lead(self, model_lead, radar_lead):
    v_ego = self.x0[1]
    if radar_lead is not None and radar_lead.present:
      x_lead = radar_lead.dRel
      v_lead = radar_lead.vLead
      a_lead = radar_lead.aLeadK
      a_lead_tau = radar_lead.aLeadTau
      model_prob = radar_lead.modelProb
    else:
      # Fake a fast lead car, so mpc can keep running in the same mode
      x_lead = 50.0
      v_lead = v_ego + 10.0
      a_lead = 0.0
      a_lead_tau = _LEAD_ACCEL_TAU
      model_prob = 0.0

    # MPC will not converge if immediate crash is expected
    # Clip lead distance to what is still possible to brake for
    min_x_lead = MIN_X_LEAD_FACTOR * (v_ego + v_lead) * (v_ego - v_lead) / (-ACCEL_MIN * 2)
    x_lead = np.clip(x_lead, min_x_lead, 1e8)
    v_lead = np.clip(v_lead, 0.0, 1e8)
    a_lead = np.clip(a_lead, -10., 5.)

    # radar only lead traj estimate
    a_radar = a_lead * np.exp(-a_lead_tau * (T_IDXS**2) / 2.)
    radar_xv = self.integrate_lead(x_lead, v_lead, a_radar)

    if model_lead is not None and model_prob > 0.5 and len(model_lead.a) == len(ModelConstants.LEAD_T_IDXS) and np.isfinite(model_lead.a).all():
      a_model = np.interp(T_IDXS, ModelConstants.LEAD_T_IDXS, np.clip(model_lead.a, -10., CLIP_MODEL_LEAD_ACCEL))
      a_lead_traj = np.clip(a_model + (a_lead - a_model[0]) * RADAR_RESIDUAL_W, -10., np.maximum(a_radar, CLIP_MODEL_LEAD_ACCEL))
      lead_xv = self.integrate_lead(x_lead, v_lead, a_lead_traj)

      # smoothly fall back to the more pessimistic radar trajectory when radar requires hard braking
      x_obs_radar = radar_xv[0, 0] + get_stopped_equivalence_factor(radar_xv[0, 1], brake=max(-ACCEL_MIN, -a_lead))
      d_hi, d_lo = (STOP_DISTANCE + get_stopped_equivalence_factor(v_ego, brake=a) for a in LEAD_FALLBACK_RANGE)
      w = np.interp(x_obs_radar, [d_lo, d_hi + 0.5], [1.0, 0.0])

      x_obs_fused_comfort = lead_xv[:, 0] + get_stopped_equivalence_factor(lead_xv[:, 1])
      x_obs_radar_comfort = radar_xv[:, 0] + get_stopped_equivalence_factor(radar_xv[:, 1])
      pessimistic = np.where((x_obs_radar_comfort < x_obs_fused_comfort)[:, None], radar_xv, lead_xv)
      lead_xv = (1.0 - w) * lead_xv + w * pessimistic
      return lead_xv

    return radar_xv

  def update(self, radarstate, personality=log.LongitudinalPersonality.standard, *, model=None, v_cruise=None,
             extra_stop_distance=0.0, acceleration_max=None, lead_paths=None):
    personality = longitudinal_personality(personality, self.mvl_enabled or self.nrdr is not None)
    v_ego = self.x0[1]

    # MVL Boston uses the staging lead prediction. NRDR MVL keeps pure extrapolation.
    # Bosch-A must still get raw trajectories for its own model qualification and fallback.
    use_model = self.nrdr is None and (not self.mvl_enabled or self.mvl_fork)
    model_leads = getattr(model, 'leadsV3', ()) if use_model else ()
    t_follow = get_T_FOLLOW(personality, radar_only=not self.mvl_fork and not len(model_leads))
    lead_xv_0 = self.process_lead(model_leads[0] if len(model_leads) > 0 else None, radarstate.leadOne)
    lead_xv_1 = self.process_lead(model_leads[1] if len(model_leads) > 1 else None, radarstate.leadTwo)

    # To estimate a safe distance from a moving lead, we calculate how much stopping
    # distance that lead needs as a minimum. We can add that to the current distance
    # and then treat that as a stopped car/obstacle at this new distance.
    brake = self.drive_tune.comfort_brake if self.drive_tune is not None else COMFORT_BRAKE
    lead_0_obstacle = lead_xv_0[:,0] + get_stopped_equivalence_factor(lead_xv_0[:,1], brake)
    lead_1_obstacle = lead_xv_1[:,0] + get_stopped_equivalence_factor(lead_xv_1[:,1], brake)

    x_obstacles = np.column_stack([lead_0_obstacle, lead_1_obstacle])

    if self.nrdr is not None and model is not None and len(model.leadsV3) >= 2:
      cruise_target = v_ego if v_cruise is None else v_cruise
      result = self.nrdr.prepare(cruise_target, model, radarstate, personality, v_ego,
                                 self.nrdr.t_follow(personality, t_follow),
                                 raw_lead_trajectories=(lead_xv_0, lead_xv_1), human_lead_paths=lead_paths)
      lead_xv_0, lead_xv_1 = result.lead_0, result.lead_1
      self.status = result.status
      t_follow = result.t_follow
      # MVL's planner handles cruise and e2e as separate acceleration candidates.
      # Keep the tuned NRDR lead trajectories while retaining that newer split.
      x_obstacles = result.obstacles[:, :2]

    if self.drive_tune is not None:
      if self.mvl_enabled or model is None or len(model.leadsV3) < 2:
        t_follow = max(1.25, t_follow + self.drive_tune.t_follow_offset(PERSONALITIES[personality]))
      # The native cost assumes STOP_DISTANCE. Translate real obstacles only, once.
      extra_stop_distance += self.drive_tune.stop_distance - STOP_DISTANCE
    if self.nrdr is not None or self.drive_tune is not None:
      x_obstacles = apply_standstill_gap(x_obstacles, radarstate, extra_stop_distance)

    self.lead_xv_0, self.lead_xv_1 = lead_xv_0, lead_xv_1
    self.source = MPC_SOURCES[np.argmin(x_obstacles[0])]

    self.yref[:,:] = 0.0
    for i in range(N):
      self.solver.set(i, "yref", self.yref[i])
    self.solver.set(N, "yref", self.yref[N][:COST_E_DIM])

    self.params[:,0] = ACCEL_MIN
    self.params[:,1] = ACCEL_MAX
    # BOSCH-A (HumanAcceleration): only the planner passes this, and only for Bosch-A with MVL off. Same bound check as SOURCE.
    if acceleration_max is not None and math.isfinite(acceleration_max) and 0.0 <= acceleration_max <= ACCEL_MAX:
      self.params[:,1] = acceleration_max
    self.params[:,2] = np.min(x_obstacles, axis=1)
    self.params[:,3] = np.copy(self.a_prev)
    self.params[:,4] = t_follow
    self.params[:,5] = LEAD_DANGER_FACTOR

    self.run()
    # Keep staging's warning criterion even if radar association is absent.
    if (np.any(lead_xv_0[FCW_IDXS, 0] - self.x_sol[FCW_IDXS, 0] < CRASH_DISTANCE) and
        radarstate.leadOne.modelProb > 0.9):
      self.crash_cnt += 1
    else:
      self.crash_cnt = 0

  def run(self):
    for i in range(N+1):
      self.solver.set(i, 'p', self.params[i])
    self.solver.constraints_set(0, "lbx", self.x0)
    self.solver.constraints_set(0, "ubx", self.x0)

    self.solution_status = self.solver.solve()
    self.solve_time = float(self.solver.get_stats('time_tot')[0])

    for i in range(N+1):
      self.x_sol[i] = self.solver.get(i, 'x')
    for i in range(N):
      self.u_sol[i] = self.solver.get(i, 'u')

    self.v_solution = self.x_sol[:,1]
    self.a_solution = self.x_sol[:,2]
    self.j_solution = self.u_sol[:,0]

    self.a_prev = np.interp(T_IDXS + self.dt, T_IDXS, self.a_solution)

    t = time.monotonic()
    if self.solution_status != 0:
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning(f"Long mpc reset, solution_status: {self.solution_status}")
      self.reset()
