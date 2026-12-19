"""
Where the longitudinal planners meet Set Speed Assist.

Both planners use e2e_candidate() to choose between Accel Boost and Set Speed Assist.
Set Speed Assist owns the candidate while enabled or while its lift returns to zero.
Otherwise the candidate is the model acceleration, with Accel Boost applied when enabled.

Parts of this follow zoompilot's update_e2e_target (commit e6baf0b50, 2e9506a87); see NOTICE.md.
"""
import math

from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost
from openpilot.starpilot.longitudinal.bosch_a_stop_gap import STANDSTILL_V
from openpilot.starpilot.longitudinal.set_speed_assist import stop_go
from openpilot.starpilot.longitudinal.set_speed_assist.approach import approach_accel
from openpilot.starpilot.longitudinal.set_speed_assist.controller import (FULL_LAUNCH_ACCEL, FULL_SPEED, Inhibit,
                                                                        SetSpeedAssistController, launch_ready, rolling_allowance)


def raw_personality(personality) -> int:
  """The enum's raw value: a message reader gives an enum with .raw, a test may give the int."""
  return int(getattr(personality, 'raw', personality))


def e2e_candidate(assist: SetSpeedAssistController, accel_boost, sm, *, a_model: float, a_mpc: float,
                  a_cruise_prev: float, a_cruise: float, v_target: float, is_e2e: bool,
                  reset_state: bool, should_stop: bool, lead_gate: bool = False, curve_offset: float = 0.0,
                  previous_target: float | None = None, curve_active: bool = False,
                  follow_seconds: float | None = None, lead_released: bool = False, accel_boost_enabled: bool = True) -> tuple[float, bool]:
  """The e2e candidate acceleration, and whether Set Speed Assist owns it this frame.

  a_model: the raw model acceleration Accel Boost would have boosted.
  a_mpc: the planner's MPC candidate, at the action time the planner uses for it.
  a_cruise_prev / a_cruise: the cruise candidate of the previous frame (chill's floor, as zoompilot
    takes it: the host builds this frame's after the e2e candidate) and of this frame (Accel Boost's input).
  v_target: the cruise target speed after every ceiling, the speed the cruise candidate aims at.
  is_e2e: the planner takes the e2e candidate into its minimum (experimentalMode).
  reset_state: the planner is not engaged or the driver is controlling the speed.
  should_stop: any active planner candidate still requests a stop.
  lead_gate: the planner's Bosch-A lead-gate flag (bosch_a_toggles.vehicle_supported); gates the lift.
  previous_target: final acceleration target published on the last planner frame.
  curve_active: StarPilot will apply its curve offset downstream.
  follow_seconds: active CR-V MPC headway, including the distance-button override.
  curve_offset: the Curve Speed offset already inside a_model (0.0 where the planner has none); AccelBoost's input.

  The second value is True while the assist is on or still easing its lift out; then Accel Boost was
  not called and the planner must publish accelBoost = 0.
  """
  if not assist.poll():
    return (accel_boost.update(sm, a_model, curve_offset) if accel_boost_enabled else a_model), False
  car = sm['carState']
  v_ego = car.vEgo
  # lateral acceleration from the measured steering: controlsd's curvature from the learned steer ratio,
  # angle offset and roll
  steer_lat_accel = sm['controlsState'].curvature * v_ego ** 2
  # Respect a falling cruise limit immediately and ease into a rising one.
  personality = raw_personality(sm['selfdriveState'].personality)
  approach_limit = approach_accel(v_ego, v_target, personality)
  planner_limit = min(float(a_mpc), float(a_cruise_prev), float(a_cruise))
  a_chill = min(planner_limit, approach_limit)
  reason = Inhibit.none
  if not is_e2e or reset_state:
    reason = Inhibit.inactive
  elif previous_target is not None and not math.isfinite(previous_target):
    reason = Inhibit.invalid
  elif not all(math.isfinite(value) for value in (a_mpc, a_cruise_prev, a_cruise, v_target, approach_limit, curve_offset)):
    reason = Inhibit.invalid
  elif car.brakePressed or car.gasPressed:
    reason = Inhibit.pedal
  elif should_stop or sm['controlsState'].forceDecel or sm['modelV2'].action.shouldStop:
    reason = Inhibit.stopping
  elif curve_active or curve_offset < 0.:
    reason = Inhibit.curve
  elif lead_gate and v_ego < FULL_SPEED and (car.leftBlinker or car.rightBlinker):
    reason = Inhibit.turn
  elif not launch_ready(sm, follow_seconds, lead_released=lead_released):
    reason = Inhibit.inputs

  if reason != Inhibit.none:
    assist.reset(reason)
    candidate = a_model
  else:
    bias, _ = get_accel_boost(sm['selfdriveState'].personality)
    candidate = assist.update(sm, a_model, a_chill, is_e2e, reset_state, steer_lat_accel, bool(lead_gate),
                              launch_bias_cap=bias, follow_seconds=follow_seconds, speed_gap=v_target - v_ego,
                              a_cruise=a_cruise, lead_released=lead_released)
    # Bound residual lift even while switching off. Preserve a stronger model request.
    candidate = min(candidate, max(a_model, a_chill))
  # Only raise a binding approach ceiling after the ordinary lift is fully
  # established. Never carry this increase in the controller's fading lift.
  room = 0.
  if (assist.inhibit == Inhibit.none and assist.enabled and assist.authority == 1. and
      lead_gate and follow_seconds is not None and curve_offset == 0. and v_ego < FULL_SPEED and
      FULL_LAUNCH_ACCEL < a_model < approach_limit < planner_limit and candidate >= approach_limit - 1e-6):
    allowance = rolling_allowance(sm, follow_seconds, steer_lat_accel)
    if allowance > 0.:
      ceiling = approach_accel(v_ego, v_target, personality, pace_increase=allowance)
      # Taper as the model returns to coasting or reaches the ordinary pace.
      room = min(ceiling - approach_limit, planner_limit - approach_limit, 2.5 * (a_model - FULL_LAUNCH_ACCEL), approach_limit - a_model)
  candidate += assist.rolling_increase(sm, room)
  # Both planners supply a valid headway only on an eligible CR-V with a healthy MPC.
  # Include rolling assistance in the limit before finish() records the applied lift.
  if (assist.personalized_stop_go and assist.inhibit == Inhibit.none and lead_gate and candidate > a_model and
      follow_seconds is not None and 1.25 <= follow_seconds <= 1.75 and
      not car.standstill and STANDSTILL_V < v_ego < FULL_SPEED):
    radar = sm['radarState']
    candidate, assist.rise_jerk = stop_go.limit(v_ego, radar.leadOne.present or radar.leadTwo.present,
                                               a_model, candidate, assist.rise_jerk, FULL_SPEED)
  return assist.finish(candidate, model=a_model, previous_target=previous_target, target_speed=v_target,
                       mpc=a_mpc, cruise=a_cruise, previous_cruise=a_cruise_prev, approach=approach_limit,
                       follow_seconds=follow_seconds, lead_released=lead_released), True
