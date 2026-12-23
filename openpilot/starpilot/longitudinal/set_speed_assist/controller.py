"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from zoompilot (e2e_set_speed, commits e6baf0b50 and 2e9506a87) with the changes listed in NOTICE.md.
This software is licensed under a custom license requiring permission for use.
This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.

Set Speed Assist for experimental mode.

The driving model has no set-speed input and keeps its own following distance. With no lead it
cruises at its own pace, a median 5.5 mph under the set speed in our experimental-mode logs; behind
a lead it followed a median 57 m further back than long_mpc's gap on aggressive. The planner's
min() keeps the car at the model's pace either way.

This lifts the e2e candidate toward what chill mode would do and never lowers it:

  e2e = a_model + lift,  lift -> authority * max(0, floor - a_model),  authority -> gain * fade

floor is chill mode's answer, the lower of the planner's own lead MPC and cruise candidates
(upstream's cruise law with SCC and SLA's targets), so with nothing to slow for experimental mode
drives and follows as chill does, closing on the target speed no harder than a production ACC
(approach.py, a step gentler on Relaxed and firmer on Aggressive). Gain fades the lift out for
current or near-term model deceleration and for a closing lead. At low speed,
the lift can also help a launch after the planner releases its stop. A forward plan can supply
a small personality-dependent bias while immediate acceleration is zero. Fade reduces the lift
as the road bends, now or ahead. The authority moves on a jerk
budget, except to let go for the model (REENGAGE_JERK). Every slowdown is the
model's: the lift only lets go of it, and a lead that brakes binds through the MPC candidate at
once.

A lift that could go negative made the car pump on a straight road: the plan's far end flickers
by several mph from one frame to the next, and handing back added speed on each flicker
alternated throttle and brake every 15-20 s. The lift reads the plan's speeds only for a slowdown
well past that flicker, and only to let go, so it has no such input to chase. Design and data: zoompilot's
docs/zoompilot/e2e-set-speed.md.
"""
import math
from enum import IntEnum
from time import monotonic_ns

import numpy as np

from opendbc.car import rate_limit
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import PLAN_GATE, lead_slowing
from openpilot.selfdrive.controls.lib.curve_speed import LOOKAHEAD_TIME as CURVE_LOOKAHEAD_TIME
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.car.honda.radar_camera_witness import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal import encouragement as recovery
from openpilot.starpilot.longitudinal.bosch_a_stop_gap import (RELEASE_DV, RELEASE_GROWTH_LEAD_V, STANDSTILL_V,
                                                               pulling_away)

LaneChangeState = log.LaneChangeState

PARAM = "SetSpeedAssist"
EXTRA_BOOST_PARAM = "ConvergeToSetSpeed"
CONFIRM_MODEL_PROB = 0.5
CONFIRM_DIST_TOL_M = 2.5
CONFIRM_DIST_TOL_FRAC = 0.10
# How often the controller re-reads PARAM (zoompilot: 3 s).
PARAMS_UPDATE_PERIOD = 1.0  # s


class Inhibit(IntEnum):
  """Keep in sync with LongitudinalPlan.SetSpeedAssist.Inhibit."""
  none = 0
  disabled = 1
  inactive = 2
  laneChange = 3
  invalid = 4
  stopping = 5
  turn = 6
  curve = 7
  inputs = 8
  pedal = 9


# The cruise candidate's jerk limit table: zoompilot's smart_cruise_control/limits.py _OP_LONG_J_BP/_VALS,
# equal to J_CRUISE_VALS in selfdrive/controls/lib/longitudinal_planner.py.
_OP_LONG_J_BP = [0., 10., 25., 40.]
_OP_LONG_J_VALS = [1.6, 1.2, 0.8, 0.6]


def op_long_cruise_jerk(v_ego: float) -> float:
  """The cruise candidate's jerk limit at this speed."""
  return float(np.interp(v_ego, _OP_LONG_J_BP, _OP_LONG_J_VALS))

# Keep the existing speed fade when the model coasts. A positive launch request opens
# the gate progressively even at standstill.
MIN_SPEED = 5.0  # m/s
FULL_SPEED = 8.0  # m/s
FULL_LAUNCH_ACCEL = 0.10  # m/s^2
# A crisp first-frame lift for a predicted launch after the planner releases a stop.
MAX_LAUNCH_SPEED_ERROR = 1.0  # m/s, reject an inconsistent initial speed after a model handover
PROMPT_LAUNCH_ACCEL = 0.35  # m/s^2
PROMPT_LAUNCH_TIMES = [0.5, 1.0]  # s
PROMPT_LAUNCH_SPEED_GAIN = [0.08, 0.20]  # m/s
LAUNCH_REENGAGE_JERK = 1.25  # m/s^3 below 6 m/s (~13 mph), tapering to reengage_jerk by 10 m/s (~22 mph)
LAUNCH_JERK_SPEED_BP = [6.0, 10.0]  # m/s
LAUNCH_LEAD_D_MIN = 3.5  # m, allow launch assist once stop-gap releases even in tight urban queues
LAUNCH_RADAR_MODEL_PROB_MIN = 0.65  # radar-verified departing lead can launch before vision confidence reaches 0.85

# The model's acceleration wanders +-0.15 m/s^2 below 0.3 Hz in cruise and settles near -0.05..-0.1
# at the set speed, where it pushes back toward its own pace; the gain ramps below both.
GAIN_BP = [-0.3, -0.1]  # m/s^2
# Retain lift through gentle bends and fade it out on tighter bends within the stock curve look-ahead.
FADE_LAT_BP = [1.65, 1.8]  # m/s^2
# Judge when the model starts slowing down from the first 3 s of its speed plan (avoid dropping lift 100+ m early).
MODEL_SLOWDOWN_HORIZON = 3.0  # s
# Only sustained losses beyond the first three seconds affect the preview.
# Ignore up to 1.5 m/s of far-plan wander. Full withdrawal at 3 m/s.
PREVIEW_DROP_BP = [1.5, 3.0]  # m/s
CANDIDATE_RISE_JERK = 0.40  # m/s^3, ordinary cruising
# Convert lead closing speed to an equivalent deceleration using an 8 s scale.
# This comfort fade starts at 8 s to contact and reaches full weight at 5 s (avoid early coasting at 12-15 s TTC).
LEAD_DECEL_SCALE = 8.0  # s
LEAD_TTC_BP = [5., 8.]  # s

# The lift rises at upstream's cruise jerk, as the cruise candidate it stands in for. This is the
# slowest it eases off, e.g. on a lane change or a bend.
LIFT_FALL = 2.4  # m/s^3

# With k = gain * fade, e2e = a_model + k * gap = (1 - k) * a_model + k * floor (gap = floor - a_model):
# a blend of two smooth signals, plus k' * gap. That term is all the jerk the lift adds, and k is read
# each frame from flickering inputs (the path's bends and the model's wander), so k moves on a
# jerk budget: clear-road recovery can raise REENGAGE_JERK to 0.6. The fade, a comfort gate (curve
# speed is SCC's, through the floor), moves at most FADE_JERK / gap either way. Letting go for the
# model (the gain, a lane change) is still at once. docs/zoompilot/e2e-set-speed.md, "Authority".
REENGAGE_JERK = 0.6  # m/s^3
FADE_JERK = 0.5  # m/s^3
MIN_GAP = 0.05  # m/s^2, only to bound the step at a closed gap

# Preserve the three-second gate for braking and rapid closing. A radar lead
# well outside the CR-V MPC target can retain limited assistance.
RADAR_LIFT_MAX = .30  # m/s²
CLOSING_SPEED_MAX = 1.5  # m/s
OPENING_SPEED_MIN = .5  # m/s
OPENING_SPEED_FULL = 1.0  # m/s
RADAR_RECOVERY_JERK = .75  # m/s³
RADAR_HEADWAY_MARGIN = .25  # s beyond the active MPC target
RADAR_HEADWAY_RAMP = .50  # s of additional headway to reach full lift
LEAD_GATE_FADE_OUT_S = 0.5
LEAD_GATE_FADE_IN_S = 2.0
RADAR_LEAD_FADE_IN_S = 0.5

HORIZON = 10.0  # s
T_IDXS = np.asarray(ModelConstants.T_IDXS)
HORIZON_MASK = T_IDXS <= HORIZON
CURVE_LOOKAHEAD_MASK = T_IDXS < CURVE_LOOKAHEAD_TIME
MODEL_SLOWDOWN_MASK = T_IDXS < MODEL_SLOWDOWN_HORIZON
PREVIEW_MASK = (T_IDXS >= MODEL_SLOWDOWN_HORIZON) & (T_IDXS <= HORIZON)


def preview_fade(v_ego: float, vel: np.ndarray) -> float:
  """Require a slowdown across adjacent samples so a single low tail point cannot cut the lift."""
  future = vel[PREVIEW_MASK]
  sustained = float(np.min(np.maximum(future[:-1], future[1:])))
  return float(np.interp(v_ego - sustained, PREVIEW_DROP_BP, [1., 0.]))


def launch_plan_bias(position, v_ego: float, bias_cap: float) -> float:
  """Scale the launch bias with the excess average speed in the model's position plan."""
  if len(position.x) != len(T_IDXS) or len(position.t) != len(T_IDXS):
    return 0.
  distance, duration = position.x[-1], position.t[-1]
  if not math.isfinite(distance) or not math.isclose(duration, T_IDXS[-1], abs_tol=1e-4):
    return 0.
  ahead = distance / duration - max(v_ego, 1.)  # same standstill speed floor as Accel Boost
  return bias_cap * float(np.interp(ahead, [0., PLAN_GATE[1]], [0., 1.]))


def position_predicts_launch(position, v_ego: float) -> bool:
  """Require early displacement as well as a valid long horizon for a position-only launch."""
  times, distances = np.asarray(position.t), np.asarray(position.x)
  if (times.shape != T_IDXS.shape or distances.shape != T_IDXS.shape or not np.isfinite(times).all() or
      not np.isfinite(distances).all() or times[0] != 0. or not np.all(np.diff(times) > 0.)):
    return False
  # Integrate a linear rise to each of the short-term speed thresholds.
  required = np.asarray(PROMPT_LAUNCH_TIMES) * (max(0., v_ego) + .5 * np.asarray(PROMPT_LAUNCH_SPEED_GAIN))
  return bool(np.all(np.interp(PROMPT_LAUNCH_TIMES, times, distances) - distances[0] >= required))


def lateral_accel_ahead(vel: np.ndarray, yaw_rate: np.ndarray, v_ego: float, steer_lat_accel: float) -> float:
  """The road's bend ahead as a lateral acceleration at the current speed (m/s^2): the model path's largest curvature over
  HORIZON times v_ego^2, or the measured one if larger. Shared with follow_gate.py; vel and yaw_rate are the model's
  IDX_N arrays, already checked finite."""
  kappa_ahead = float(np.max((np.abs(yaw_rate) / np.maximum(vel, 1.))[HORIZON_MASK]))
  return max(abs(steer_lat_accel), kappa_ahead * v_ego ** 2)


def lead_confirmed(sm, lead) -> bool:
  """Confirmed lead: leadOne is present from the radar bank and agrees with modelV2.leadsV3[0]."""
  if not (lead.present and lead.radar):
    return False
  try:
    model_lead = sm['modelV2'].leadsV3[0]
    if model_lead.prob < CONFIRM_MODEL_PROB or len(model_lead.x) < 1:
      return False
    model_d = float(model_lead.x[0]) - RADAR_TO_CAMERA
    return bool(math.isfinite(model_d) and math.isfinite(lead.dRel) and
                abs(model_d - lead.dRel) <= max(CONFIRM_DIST_TOL_M, CONFIRM_DIST_TOL_FRAC * lead.dRel))
  except (KeyError, IndexError, AttributeError, TypeError, ValueError):
    return False


def planned_decel(v_ego: float, plan_v: np.ndarray, lead) -> float:
  """Deceleration indicated by the early speed plan or a closing lead, in m/s²."""
  end_speed = float(np.interp(MODEL_SLOWDOWN_HORIZON, T_IDXS, plan_v))
  slowest = min(end_speed, float(np.min(plan_v[MODEL_SLOWDOWN_MASK])))
  decel = (v_ego - slowest) / MODEL_SLOWDOWN_HORIZON
  if lead.present and math.isfinite(lead.vRel) and math.isfinite(lead.dRel) and lead.vRel < 0.:
    ttc = max(lead.dRel, 0.) / -lead.vRel
    lead_decel = -lead.vRel * float(np.interp(ttc, LEAD_TTC_BP, [1., 0.])) / LEAD_DECEL_SCALE
    decel = max(decel, lead_decel)
  return decel


def fresh_inputs(sm) -> bool:
  if not hasattr(sm, 'all_checks'):
    return False
  now = monotonic_ns()
  return (sm.all_checks(list(recovery.SOURCES)) and
          all(0 < sm.logMonoTime[k] <= now and now - sm.logMonoTime[k] <= recovery.MAX_SOURCE_AGE_NS for k in recovery.SOURCES))


def launch_ready(sm, follow_seconds: float | None, *, lead_released: bool = False) -> bool:
  """Check live inputs at all speeds and verify departure evidence near standstill."""
  car, radar = sm['carState'], sm['radarState']
  if (not fresh_inputs(sm) or not car.canValid or car.canTimeout or car.cruiseState.standstill or
      not sm['carControl'].longActive or not sm['selfdriveState'].enabled or sm['modelV2'].action.shouldStop or
      any(radar.radarErrors.to_dict().values())):
    return False
  if car.standstill or car.vEgo < STANDSTILL_V:
    # A vision-only or fused lead in our path must be confidently moving away. An out-of-lane
    # secondary track (leadTwo with |yRel| > 1.75) does not veto an in-lane launch.
    for is_primary, lead in ((True, radar.leadOne), (False, radar.leadTwo)):
      if not lead.present:
        continue
      if not all(math.isfinite(x) for x in (lead.dRel, lead.yRel, lead.vLead, lead.vRel, lead.aLeadK)):
        return False
      if not is_primary and abs(lead.yRel) > 1.75:
        continue
      prob_min = LAUNCH_RADAR_MODEL_PROB_MIN if lead.radar else .85
      departing = (pulling_away(lead, car.vEgo) and lead.vRel >= RELEASE_DV) or (
        lead.radar and lead_released and lead.vLead >= RELEASE_GROWTH_LEAD_V and lead.vRel >= .15)
      if (follow_seconds is None or not 1.25 <= follow_seconds <= 1.75 or
          not prob_min <= lead.modelProb <= 1. or abs(lead.yRel) > 1.75 or lead.dRel < LAUNCH_LEAD_D_MIN or
          lead.aLeadK < -.2 or not departing):
        return False
  return True


def radar_lift_limit(sm, v_ego: float, follow_seconds: float, *, opening: bool) -> float:
  """Use the most restrictive of both radar leads. The MPC still limits the final command."""
  car, radar = sm['carState'], sm['radarState']
  if (not 1.25 <= follow_seconds <= 1.75 or v_ego < FULL_SPEED or not (radar.leadOne.present or radar.leadTwo.present) or
      not fresh_inputs(sm) or
      not car.canValid or car.canTimeout or car.gasPressed or car.brakePressed or car.standstill or
      not sm['carControl'].longActive or not sm['selfdriveState'].enabled or sm['controlsState'].forceDecel or
      sm['modelV2'].action.shouldStop or any(radar.radarErrors.to_dict().values())):
    return 0.

  scale = 1.
  for lead in (radar.leadOne, radar.leadTwo):
    if not lead.present:
      continue
    if (not lead.radar or not all(math.isfinite(x) for x in (lead.vRel, lead.dRel, lead.aLeadK)) or
        lead.aLeadK < -.2 or lead.vRel <= -CLOSING_SPEED_MAX):
      return 0.
    closing = max(0., -lead.vRel)
    # Match both MPCs' stopping-distance difference (2.5 m/s²) and 6 m standstill gap.
    # Keep the same target for an opening lead. Ramp in beyond the MPC target and margin.
    target = 6. + follow_seconds * v_ego + (v_ego ** 2 - (v_ego - closing) ** 2) / 5.
    margin = (lead.dRel - target) / v_ego
    speed_scale = ((lead.vRel - OPENING_SPEED_MIN) / (OPENING_SPEED_FULL - OPENING_SPEED_MIN)
                   if opening else (CLOSING_SPEED_MAX - closing) / .5)
    scale = min(scale, (margin - RADAR_HEADWAY_MARGIN) / RADAR_HEADWAY_RAMP, speed_scale)
  return RADAR_LIFT_MAX * max(0., scale)


def rolling_allowance(sm, follow_seconds: float, steer_lat_accel: float) -> float:
  """Extra approach pace for an already moving CR-V. The hook checks launch_ready first."""
  car, radar, model = sm['carState'], sm['radarState'], sm['modelV2']
  speed = car.vEgo
  if (car.standstill or not .7 < speed < FULL_SPEED or not 1.25 <= follow_seconds <= 1.75 or
      not radar.leadOne.present or model.meta.laneChangeState != LaneChangeState.off or
      abs(steer_lat_accel) >= recovery.MAX_STEADY_LATERAL_ACCEL):
    return 0.

  # Require both radar and vision. Leave the full standstill gap and time gap
  # even for a faster lead. A second track may reduce or veto the increase.
  scale = 1.
  for lead in (radar.leadOne, radar.leadTwo):
    if not lead.present:
      continue
    if (not lead.radar or not .85 <= lead.modelProb <= 1. or
        not all(math.isfinite(x) for x in (lead.dRel, lead.yRel, lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadK)) or
        abs(lead.yRel) > 1.75 or lead.aLeadK < 0.):
      return 0.
    margin = lead.dRel - (6. + speed * follow_seconds)
    opening = min(lead.vRel, lead.vLead - speed, lead.vLeadK - speed)
    scale = min(scale, (margin - 1.) / 2., (opening - .75) / 1.25)
  if scale <= 0.:
    return 0.

  # A rising first second alone can precede a second stop in a queue.
  vel = np.asarray(model.velocity.x)
  if vel.shape != T_IDXS.shape or abs(vel[0] - speed) > .5 or not recovery.steady_road_forecast(model, speed):
    return 0.
  early = np.append(vel[T_IDXS < 5.0], np.interp(5.0, T_IDXS, vel))
  if (np.any(np.interp([1., 2.], T_IDXS, vel) - max(speed, vel[0]) < [.3, .6]) or
      np.max(np.maximum.accumulate(early) - early) > .2):
    return 0.
  return float(np.interp(speed, [.7, 2.5, 5., FULL_SPEED], [0., .25, .25, 0.])) * scale


class SetSpeedAssistController:
  def __init__(self, params=None, dt: float = DT_MDL):
    self.params = params  # made on the first read when not given: a missing params store reads as off
    self.dt = dt
    self.params_frames = max(1, int(PARAMS_UPDATE_PERIOD / dt))
    self.frame = -1
    self._polled = False
    self.enabled = False
    self.reengage_jerk = REENGAGE_JERK
    self.fade_jerk = FADE_JERK
    self.reset(Inhibit.disabled)

  def reset(self, reason: Inhibit) -> None:
    self._polled = False
    self.gain = 0.
    self.fade = 0.
    self.plan_fade = 0.
    self.preview_fade = 0.
    self.near_fade = 0.
    self.prompt_lift = 0.
    self.rise_jerk = 0.
    self.rise_limited = False
    self.last_candidate: float | None = None
    self.floor = 0.
    self.authority = 0.
    self.lift = 0.
    self.lead_scale = 1.
    self.closing_lift = 0.
    self.opening_lift = 0.
    self.rolling_pace = 0.
    self.rolling_model_ns = 0
    self.clear_seconds = 0.
    self.last_model_ns = 0
    self.inhibit = reason
    self._fresh = True  # the fade starts from the road as it is, with nothing to smooth yet

  def finish(self, candidate: float, *, model: float, previous_target: float | None, target_speed: float,
             mpc: float, cruise: float, previous_cruise: float, approach: float,
             follow_seconds: float | None, lead_released: bool) -> float:
    """Bound only added acceleration, after all lift paths. A falling limit binds immediately."""
    self.model, self.target_speed = model, target_speed
    self.mpc, self.cruise, self.previous_cruise, self.approach = mpc, cruise, previous_cruise, approach
    self.rise_limited = False
    self.follow_seconds = follow_seconds
    self.lead_released = lead_released
    self.requested = candidate
    previous = self.last_candidate
    if previous_target is not None and math.isfinite(previous_target):
      previous = previous_target if previous is None else min(previous, previous_target)
    self.rise_base = model if previous is None else previous
    self.previous_target = self.rise_base if previous_target is None else previous_target
    if self.rise_jerk > 0.:
      # Preserve the qualified first-frame departure, never a residual lift after a restriction.
      limit = max(model, self.rise_base + self.rise_jerk * self.dt)
      if self.last_candidate is None:
        limit = max(limit, model + self.prompt_lift)
      self.rise_limited = bool(candidate > limit)
      candidate = min(candidate, limit)
      self.last_candidate = min(candidate, mpc, cruise)
      # Do not bank unused assistance behind a binding ceiling.
      applied = max(0., candidate - model)
      self.lift = min(self.lift, applied)
      self.opening_lift = min(self.opening_lift, applied)
      self.closing_lift = min(self.closing_lift, applied)
      self.rolling_pace = min(self.rolling_pace, max(0., candidate - approach))
    self.candidate = candidate
    return candidate

  def fill(self, msg) -> None:
    """Publish the current hook result. The host separately publishes the final aTarget."""
    msg.enabled = self.enabled
    msg.inhibit = self.inhibit.name
    msg.model = float(self.model)
    msg.candidate = float(self.candidate)
    msg.lift = float(self.candidate - self.model)
    msg.targetSpeed = float(self.target_speed)
    msg.mpc = float(self.mpc)
    msg.cruise = float(self.cruise)
    msg.previousCruise = float(self.previous_cruise)
    msg.previousTarget = float(self.previous_target)
    msg.riseBase = float(self.rise_base)
    msg.requested = float(self.requested)
    msg.followSeconds = float(self.follow_seconds or 0.)
    msg.leadReleased = bool(self.lead_released)
    msg.nearFade = float(self.near_fade)
    msg.approach = float(self.approach)
    msg.floor = float(self.floor)
    msg.gain = float(self.gain)
    msg.authority = float(self.authority)
    msg.curveFade = float(self.fade)
    msg.planFade = float(self.plan_fade)
    msg.previewFade = float(self.preview_fade)
    msg.leadScale = float(self.lead_scale)
    msg.closingLift = float(self.closing_lift)
    msg.openingLift = float(self.opening_lift)
    msg.rollingIncrease = float(self.rolling_pace)
    msg.promptLift = float(self.prompt_lift)
    msg.recoverySeconds = float(self.clear_seconds)
    msg.riseLimited = self.rise_limited
    msg.riseJerk = float(self.rise_jerk)

  def rolling_increase(self, sm, room: float) -> float:
    """Build on successive fresh model frames. A falling ceiling binds immediately."""
    now = sm.logMonoTime['modelV2'] if room > 0. else 0
    elapsed = now - self.rolling_model_ns
    if self.rolling_model_ns and 0 < elapsed <= recovery.MAX_SOURCE_AGE_NS:
      self.rolling_pace = min(room, self.rolling_pace + self.reengage_jerk * min(elapsed * 1e-9, self.dt))
    else:
      self.rolling_pace = 0.
    self.rolling_model_ns = now
    return self.rolling_pace

  def _recovery_jerk(self, sm, speed_gap: float, lat_ahead: float, a_model: float, a_cruise: float) -> float:
    """Only accelerate the return to the existing floor after sustained clear-road hesitation."""
    car, radar, model = sm['carState'], sm['radarState'], sm['modelV2']
    eligible = (self.inhibit == Inhibit.none and self.plan_fade == 1. and self.lead_scale == 1. and
                car.vEgo >= FULL_SPEED and math.isfinite(speed_gap) and speed_gap > recovery.FAST_RECOVERY_MIN_GAP and
                0. <= a_model < min(self.floor, a_cruise, recovery.HESITATION_ACCEL) and
                math.isfinite(a_cruise) and abs(car.aEgo) < recovery.HESITATION_ACCEL and
                lat_ahead < recovery.FAST_RECOVERY_MAX_LATERAL_ACCEL and
                not (radar.leadOne.present or radar.leadTwo.present or car.standstill or car.gasPressed or car.brakePressed or
                     car.canTimeout or model.action.shouldStop or sm['controlsState'].forceDecel) and
                car.canValid and sm['carControl'].longActive and sm['selfdriveState'].enabled and
                not any(radar.radarErrors.to_dict().values()) and recovery.steady_road_forecast(model, car.vEgo))
    if eligible:
      eligible = fresh_inputs(sm)
    model_ns = sm.logMonoTime['modelV2'] if eligible else 0
    if not self.last_model_ns or not 0 < model_ns - self.last_model_ns <= recovery.MAX_SOURCE_AGE_NS:
      self.clear_seconds = 0.
    else:
      self.clear_seconds += min(self.dt, (model_ns - self.last_model_ns) * 1e-9)
    self.last_model_ns = model_ns
    if self.clear_seconds < recovery.LARGE_STEADY_SETTLE_SECONDS:
      return self.reengage_jerk

    scale = min(1., (speed_gap - recovery.FAST_RECOVERY_MIN_GAP) /
                (recovery.FAST_RECOVERY_FULL_GAP - recovery.FAST_RECOVERY_MIN_GAP))
    fast_jerk = max(recovery.BOOST_RATE + recovery.FAST_RECOVERY_EXTRA_RATE, self.reengage_jerk + .3)
    return self.reengage_jerk + scale * (fast_jerk - self.reengage_jerk)

  def _update_params(self) -> None:
    if self.frame % self.params_frames == 0:
      self.enabled = self._read_enabled()
      if not self.engaged and self.inhibit != Inhibit.disabled:
        # The planner skips update() once Accel Boost takes over.
        self.reset(Inhibit.disabled)

  def _read_enabled(self) -> bool:
    """The setting, off when unset, unreadable or unknown to a params library built before the key existed."""
    try:
      if self.params is None:
        self.params = Params()
      # Add Extra Boost already defers to Set Speed Assist. Honor the assist
      # when both settings are saved on, including on the stock planner.
      return bool(self.params.get_bool(PARAM))
    except Exception:
      return False

  def poll(self) -> bool:
    """Advance one frame and re-read the setting when due. Returns whether the assist is in control:
    on, or switched off with a lift still easing out. The planner hook calls this before choosing
    between this controller and Accel Boost; the next update() then uses the same frame."""
    self.frame += 1
    self._update_params()
    self._polled = True
    return self.engaged

  @property
  def engaged(self) -> bool:
    return self.enabled or self.lift != 0.

  def update(self, sm, a_model: float, a_chill: float, is_e2e: bool, reset_state: bool,
             steer_lat_accel: float = 0., lead_gate: bool = False, *, should_stop: bool = False, launch_bias_cap: float = 0.,
             speed_gap: float = 0., a_cruise: float = 0., follow_seconds: float | None = None,
             lead_released: bool = False) -> float:
    """Return the e2e candidate; a_model unchanged whenever the feature is off or idle.
    a_chill: the floor, the lower of the planner's lead MPC and cruise candidates and the approach pace.
    steer_lat_accel: lateral acceleration from the measured steering angle.
    lead_gate: fade the lift out toward a closing or braking lead (accel_boost.lead_slowing).
    should_stop: clear the lift while a stop is requested."""
    if not self._polled:
      self.poll()
    self._polled = False

    # switched off with a lift on: it eases out below, then the controller idles
    if not self.enabled and self.lift == 0.:
      self.reset(Inhibit.disabled)
      return a_model
    if not is_e2e or reset_state:
      self.reset(Inhibit.inactive)
      return a_model

    md = sm['modelV2']
    car_state = sm['carState']
    v_ego = car_state.vEgo
    if should_stop:
      self.reset(Inhibit.stopping)
      return a_model

    vel = np.asarray(md.velocity.x, dtype=float)
    yaw_rate = np.asarray(md.orientationRate.z, dtype=float)
    if (len(vel) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N or
        not (np.isfinite(vel).all() and np.isfinite(yaw_rate).all()) or
        ((car_state.standstill or v_ego < STANDSTILL_V) and abs(vel[0] - v_ego) > MAX_LAUNCH_SPEED_ERROR) or
        not all(math.isfinite(x) for x in (v_ego, a_model, a_chill, steer_lat_accel))):
      self.reset(Inhibit.invalid)
      return a_model

    # the road's geometry at the current speed, not the plan's speeds, which flicker. The path
    # reads a sustained bend 10-20% low, so the measured one counts too
    kappa_ahead = float(np.max((np.abs(yaw_rate) / np.maximum(vel, 1.))[CURVE_LOOKAHEAD_MASK]))
    lat_ahead = max(abs(steer_lat_accel), kappa_ahead * v_ego ** 2)

    self.floor = a_chill
    # the model's decision, now and over its plan: a gentle coast toward a stop still lets go
    radar_state = sm['radarState']
    self.preview_fade = preview_fade(v_ego, vel)
    self.near_fade = float(np.interp(-planned_decel(v_ego, vel, radar_state.leadOne), GAIN_BP, [0., 1.]))
    self.plan_fade = min(self.near_fade, self.preview_fade)
    speed_gain = float(np.interp(v_ego, [MIN_SPEED, FULL_SPEED], [0., 1.]))
    launch_gain = float(np.interp(a_model, [0., FULL_LAUNCH_ACCEL], [0., 1.]))
    gap = max(0., self.floor - a_model)
    prompt_lift = 0.
    if v_ego < FULL_SPEED and 0. <= a_model < FULL_LAUNCH_ACCEL and gap > 0.:
      bias = launch_plan_bias(md.position, v_ego, launch_bias_cap) if launch_bias_cap > 0. else 0.
      moving_soon = bool(np.all(np.interp(PROMPT_LAUNCH_TIMES, T_IDXS, vel) - v_ego >= PROMPT_LAUNCH_SPEED_GAIN))
      lead1, lead2 = radar_state.leadOne, radar_state.leadTwo
      lead1_depart = (lead1.present and lead1.radar and
                      math.isfinite(lead1.vLead) and math.isfinite(lead1.aLeadK) and lead1.aLeadK >= -.2 and
                      (pulling_away(lead1, v_ego) or
                       (lead_released and lead1.vLead >= RELEASE_GROWTH_LEAD_V and lead1.vLead > v_ego + .15)))
      lead2_clear = (not lead2.present or (math.isfinite(lead2.yRel) and abs(lead2.yRel) > 1.75) or
                     (lead2.radar and math.isfinite(lead2.vLead) and math.isfinite(lead2.aLeadK) and
                      lead2.aLeadK >= -.2 and pulling_away(lead2, v_ego)))
      radar_lead_go = lead1_depart and lead2_clear
      if not car_state.standstill and (a_model >= 0.04 or v_ego >= STANDSTILL_V) and (moving_soon or radar_lead_go):
        # Already rolling with a rising short-term velocity forecast or departing radar lead: keep full launch gain.
        launch_gain = 1.
      elif car_state.standstill or v_ego < STANDSTILL_V:
        if (moving_soon or radar_lead_go) and 0. <= v_ego < STANDSTILL_V:
          # Minimum first-frame launch lift through standstill and initial creep, bounded by gap.
          prompt_lift = min(max(0., PROMPT_LAUNCH_ACCEL - a_model), gap)
        if not moving_soon and bias > 0.:
          # A distant departure at the end of the plan cannot launch the car.
          # Behind a lead require the short velocity forecast or verified radar departure.
          if ((lead1.present or lead2.present) and not radar_lead_go) or (
              not (lead1.present or lead2.present) and not position_predicts_launch(md.position, v_ego)):
            bias = 0.
      launch_gain = max(launch_gain, min(max(bias, prompt_lift), gap) / gap)
    # When both the immediate request and the near plan call for braking, combine
    # their reductions. Each alone keeps its original response. The distant preview
    # can only lower the result, without counting the same speed loss twice.
    model_gain = float(np.interp(a_model, GAIN_BP, [0., 1.]))
    braking_gain = max(0., model_gain - (1. - self.near_fade))
    self.gain = min(braking_gain, self.preview_fade) * max(speed_gain, launch_gain)
    fade = float(np.interp(lat_ahead, FADE_LAT_BP, [1., 0.]))
    fade_step = self.fade_jerk * self.dt / max(gap, MIN_GAP)
    self.fade = fade if self._fresh else float(np.clip(fade, self.fade - fade_step, self.fade + fade_step))
    self._fresh = False

    if not self.enabled:
      self.inhibit = Inhibit.disabled
    elif md.meta.laneChangeState != LaneChangeState.off:
      self.inhibit = Inhibit.laneChange
    else:
      self.inhibit = Inhibit.none
    closing = lead_gate and lead_slowing(sm, v_ego)
    recovering = lead_gate and not closing and self.lead_scale < 1.
    closing_limit = opening_limit = 0.
    fast_lead_recovery = False
    if (follow_seconds is not None and self.inhibit == Inhibit.none and self.plan_fade == 1. and
        math.isfinite(a_cruise) and 0. <= a_model < min(self.floor, a_cruise)):
      curve_scale = min(self.fade, fade)
      available = min(gap, a_cruise - a_model)
      if closing or self.closing_lift > 0. or recovering:
        radar_limit = radar_lift_limit(sm, v_ego, follow_seconds, opening=False)
        fast_lead_recovery = recovering and radar_limit > 0. and curve_scale > 0.
        if closing or self.closing_lift > 0.:
          closing_limit = min(radar_limit, available) * curve_scale
      if lead_gate and not closing and (radar_state.leadOne.present or radar_state.leadTwo.present):
        # Restore a bounded lift while the normal lead gate is still recovering, as soon
        # as both radar slots permit it. The MPC, cruise, and curve limits still apply.
        opening_limit = min(radar_lift_limit(sm, v_ego, follow_seconds, opening=True), available) * curve_scale
    if (recovering and not fast_lead_recovery and self.inhibit == Inhibit.none and self.plan_fade == 1. and
        fresh_inputs(sm) and not any(radar_state.radarErrors.to_dict().values())):
      lead1, lead2 = radar_state.leadOne, radar_state.leadTwo
      lead_cleared = not lead1.present and not lead2.present
      lead1_opening = (lead1.present and lead1.radar and
                       math.isfinite(lead1.vLead) and math.isfinite(lead1.aLeadK) and
                       lead1.aLeadK >= -.2 and pulling_away(lead1, v_ego))
      lead2_ok = (not lead2.present or (math.isfinite(lead2.yRel) and abs(lead2.yRel) > 1.75) or
                  (lead2.radar and math.isfinite(lead2.vLead) and math.isfinite(lead2.aLeadK) and
                   lead2.aLeadK >= -.2 and pulling_away(lead2, v_ego)))
      if lead_cleared or (lead1_opening and lead2_ok):
        fast_lead_recovery = True

    if closing:
      self.lead_scale = max(0., self.lead_scale - self.dt / LEAD_GATE_FADE_OUT_S)
    elif lead_gate:
      fade_in_s = RADAR_LEAD_FADE_IN_S if fast_lead_recovery else LEAD_GATE_FADE_IN_S
      self.lead_scale = min(1., self.lead_scale + self.dt / fade_in_s)
    else:
      self.lead_scale = 1.
    authority = self.gain * self.fade * self.lead_scale if self.inhibit == Inhibit.none else 0.
    jerk = self._recovery_jerk(sm, speed_gap, lat_ahead, a_model, a_cruise)
    if fast_lead_recovery:
      jerk = max(jerk, RADAR_RECOVERY_JERK)
    if (self.inhibit == Inhibit.none and self.plan_fade == 1. and v_ego < LAUNCH_JERK_SPEED_BP[1] and
        launch_gain > 0. and (self.lead_scale >= .5 or fast_lead_recovery)):
      launch_jerk = float(np.interp(v_ego, LAUNCH_JERK_SPEED_BP, [LAUNCH_REENGAGE_JERK, self.reengage_jerk]))
      jerk = max(jerk, launch_jerk)
    # The hook limits the combined candidate too, including recovery of a rising floor.
    # Restore the ordinary authority rate only after the existing clear-road checks qualify.
    cruise_jerk = self.reengage_jerk if self.clear_seconds >= recovery.LARGE_STEADY_SETTLE_SECONDS else CANDIDATE_RISE_JERK
    self.rise_jerk = float(np.interp(v_ego, LAUNCH_JERK_SPEED_BP, [jerk, cruise_jerk]))
    self.prompt_lift = 0.
    self.authority = min(authority, self.authority + jerk * self.dt / max(gap, MIN_GAP))
    target = self.authority * gap
    # Normally the lift eases off at LIFT_FALL. When the model starts to brake the gain drops, and
    # the lift may drop with it in one frame, so at gain 0 the model's braking is not delayed.
    fall = max(LIFT_FALL * self.dt, (1. - self.gain) * self.lift)
    self.lift = rate_limit(target, self.lift, -fall, op_long_cruise_jerk(v_ego) * self.dt)
    if prompt_lift > 0. and self.inhibit == Inhibit.none:
      prompt = prompt_lift * self.plan_fade * self.fade * self.lead_scale
      self.prompt_lift = prompt
      self.lift = max(self.lift, prompt)
      # Start the next frame's ramp here so a rising model request cannot cause a dip.
      self.authority = max(self.authority, prompt / gap)
    # Blend back to normal as closing speed crosses the gate, but always
    # honor a falling limit immediately (braking, cut-in, stale radar).
    step = self.reengage_jerk * self.dt
    self.closing_lift = min(closing_limit, self.closing_lift + step if closing else max(0., self.closing_lift - step))
    self.opening_lift = min(opening_limit, self.opening_lift + RADAR_RECOVERY_JERK * self.dt)
    return a_model + max(self.lift, self.closing_lift, self.opening_lift)
