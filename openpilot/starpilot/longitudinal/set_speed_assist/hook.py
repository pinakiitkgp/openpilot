"""
Where the longitudinal planners meet Set Speed Assist.

Both planners (StarPilot's selfdrive/controls/lib/longitudinal_planner.py and the stock one in
starpilot/longitudinal/upstream/planner.py) call e2e_candidate() at the Accel Boost site, so the two
behave the same. With the SetSpeedAssist param off and no lift left to ease out, the call is exactly
the Accel Boost call the planner makes. With it on, Accel Boost is not run at all (its state does
not move and the planner publishes accelBoost = 0), and the e2e candidate is the Set Speed Assist lift
toward chill mode's answer.

Parts of this follow zoompilot's update_e2e_target (commit e6baf0b50, 2e9506a87); see NOTICE.md.
"""
import math

from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost
from openpilot.starpilot.longitudinal.set_speed_assist.approach import approach_accel
from openpilot.starpilot.longitudinal.set_speed_assist.controller import FULL_SPEED, SetSpeedAssistController, launch_ready


def raw_personality(personality) -> int:
  """The enum's raw value: a message reader gives an enum with .raw, a test may give the int."""
  return int(getattr(personality, 'raw', personality))


def e2e_candidate(assist: SetSpeedAssistController, accel_boost, sm, *, a_model: float, a_mpc: float,
                  a_cruise_prev: float, a_cruise: float, v_target: float, is_e2e: bool,
                  reset_state: bool, should_stop: bool, lead_gate: bool = False, curve_offset: float = 0.0,
                  follow_seconds: float | None = None) -> tuple[float, bool]:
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
  follow_seconds: active CR-V MPC headway, including the distance-button override.
  curve_offset: the Curve Speed offset already inside a_model (0.0 where the planner has none); AccelBoost's input.

  The second value is True while the assist is on or still easing its lift out; then Accel Boost was
  not called and the planner must publish accelBoost = 0.
  """
  if not assist.poll():
    return accel_boost.update(sm, a_model, curve_offset), False
  car = sm['carState']
  v_ego = car.vEgo
  # lateral acceleration from the measured steering: controlsd's curvature from the learned steer ratio,
  # angle offset and roll
  steer_lat_accel = sm['controlsState'].curvature * v_ego ** 2
  # Respect a falling cruise limit immediately and ease into a rising one.
  approach_limit = approach_accel(v_ego, v_target, raw_personality(sm['selfdriveState'].personality))
  a_chill = min(float(a_mpc), float(a_cruise_prev), float(a_cruise), approach_limit)
  stopping = should_stop or sm['controlsState'].forceDecel or car.brakePressed or car.gasPressed
  if not all(math.isfinite(value) for value in (a_mpc, a_cruise_prev, a_cruise, v_target, approach_limit, curve_offset)):
    reset_state = True
  if is_e2e and not (reset_state or stopping) and (car.standstill or v_ego < FULL_SPEED):
    reset_state = not launch_ready(sm, follow_seconds)
  bias, _ = get_accel_boost(sm['selfdriveState'].personality)
  # Stock Curve Speed has already reduced a_model. Clear residual lift so it cannot undo that reduction.
  candidate = assist.update(sm, a_model, a_chill, is_e2e, reset_state or curve_offset < 0., steer_lat_accel, bool(lead_gate),
                            should_stop=stopping, launch_bias_cap=bias if curve_offset == 0. else 0.,
                            follow_seconds=follow_seconds, speed_gap=v_target - v_ego if curve_offset == 0. else 0., a_cruise=a_cruise)
  if is_e2e and not (reset_state or stopping):
    # Bound residual lift even while switching off. Preserve a stronger model request.
    candidate = min(candidate, max(a_model, a_chill))
  return candidate, True
