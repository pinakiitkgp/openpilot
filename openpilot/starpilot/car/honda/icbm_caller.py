"""ICBM: on Honda Bosch stock ACC, walk the dash set speed with SCM_BUTTONS presses toward a target.

Ported back from the old pr10 branch (called redneck cruise there). Outputs are in-process attributes on
card.CI.CS (icbm_send_button, icbm_counter_sync, icbm_v_target); nothing is published and no CAN, safety or
capnp definition changes. All target-source reading lives in planner_target().
"""

import math
from time import monotonic

from opendbc.car.honda.values import HondaFlags
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.icbm import (Icbm, IncreaseBlock, close_lead_cap_ms, closing_target_in_path, gas_release_floor_expired,
                                          get_model_only_far_lead_target_ms, is_far_lead_corroborated, is_speed_button_press,
                                          select_icbm_target_speed, update_gas_release_floor, update_launch_state, want_gas_snap)

DECREASE_LOOKAHEAD_POINTS = 10
SERVICES = ("longitudinalPlan", "radarState", "modelV2", "selfdriveState", "starpilotLongitudinalPlan")
MAX_AGE_NS = 150_000_000
REQUIRED = ("longitudinalPlan", "selfdriveState")  # radarState and modelV2 are optional, as in the old pr10 card
V_CRUISE_UNSET_KPH = 255


def eligible(CP) -> bool:
  """Honda Bosch with radar on stock ACC. Radarless and CAN FD Bosch have a different button path."""
  try:
    return bool(CP.brand == "honda" and CP.flags & HondaFlags.BOSCH and not CP.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD)
                and CP.pcmCruise and not CP.openpilotLongitudinalControl)
  except (AttributeError, TypeError):
    return False


_requested_error_logged = False


def requested(params) -> bool:
  try:
    return bool(params.get_bool("ICBM"))
  except Exception:  # key unknown to an older params library: off, logged once
    global _requested_error_logged
    if not _requested_error_logged:
      _requested_error_logged = True
      cloudlog.exception("icbm_caller.requested: ICBM param unreadable, ICBM off")
    return False


def planner_cruise_cap(sm, now_ns: int | None = None):
  """The planner's final cruise speed (m/s) after every speed controller, or None when absent, stale, invalid or not filled."""
  try:
    if not _fresh(sm, now_ns, ("starpilotLongitudinalPlan",)):
      return None
    hold = sm["starpilotLongitudinalPlan"]
    cap = float(hold.plannerCruiseSpeed)
    return cap if hold.plannerCruiseSpeedValid and math.isfinite(cap) and cap >= 0.0 else None
  except (AttributeError, KeyError, TypeError, ValueError):
    return None


def planner_target(sm, CS, ceiling_kph: float, now_ns: int | None = None):
  """The only place that reads target sources: (target_ms | None, lead_present, debug).

  target_ms is the lead-aware target, never above the driver ceiling (the plan may only lower it).
  debug carries what the state machines in update() need: launch_target_ms (ceiling, no plan hold),
  lead_one, lead_two, lead_distance_m, lead_rel_speed_ms, model_leads, model_v_ego.
  Curve, stop and speed-limit targets arrive through plan.aTarget (icbm_planner makes plannerd plan as if op-long).
  """
  plan_speeds, lead_present, allow_plan_decrease = [], False, False
  lead_distance_m = lead_rel_speed_ms = 0.0
  lead_speed_ms, lead_corroborated = None, False
  lookahead = DECREASE_LOOKAHEAD_POINTS
  radar = sm["radarState"] if _fresh(sm, now_ns, ("radarState",)) else None  # stale or absent: skip the lead-path terms
  lead_one, lead_two = (radar.leadOne, getattr(radar, "leadTwo", None)) if radar is not None else (None, None)
  plan = sm["longitudinalPlan"]
  plan_speeds = [float(v) for v in plan.speeds if math.isfinite(float(v))]
  lead_present = bool(plan.hasLead)
  # Stock-ACC plans are not cruise-capped (free flow ramps up), so only a lead, a stop or a non-cruise source may lower the target.
  allow_plan_decrease = bool(lead_present or plan.shouldStop or str(plan.longitudinalPlanSource) != "cruise")
  if lead_present and plan_speeds:
    lookahead = len(plan_speeds)
    if lead_one is not None and lead_one.present:
      lead_distance_m = max(float(lead_one.dRel), 0.0)
      lead_rel_speed_ms = float(lead_one.vRel)
      lead_speed_ms = float(lead_one.vLead)
      lead_corroborated = is_far_lead_corroborated(getattr(lead_one, "radar", False), getattr(lead_one, "modelProb", 0.0))

  cluster = float(CS.cruiseState.speedCluster)
  launch = select_icbm_target_speed(ceiling_kph, cluster, 0.0, plan_speeds, lookahead, allow_plan_decrease=False)
  normal = select_icbm_target_speed(ceiling_kph, cluster, 0.0, plan_speeds, lookahead, allow_plan_decrease=allow_plan_decrease,
                                    lead_present=lead_present, lead_distance_m=lead_distance_m, lead_rel_speed_ms=lead_rel_speed_ms,
                                    lead_speed_ms=lead_speed_ms, lead_corroborated=lead_corroborated)
  normal = min(normal, get_model_only_far_lead_target_ms(lead_one))
  cap = planner_cruise_cap(sm, now_ns)
  if cap is not None:  # never aim above what the planner itself cruises at (SLC, curve, force stop, navigation, coast)
    launch, normal = min(launch, cap), min(normal, cap)
  a_target = float(plan.aTarget)
  if not math.isfinite(a_target):
    return None, lead_present, {}
  # The planner's own acceleration, as in starpilot/car/subaru/software_cruise_caller.py:36 (curve, stops and SLC arrive this way).
  planner_term = max(0.0, float(CS.vEgo) * 1.01 + 3.0 * a_target)
  normal = min(normal, planner_term)
  model = sm["modelV2"] if _fresh(sm, now_ns, ("modelV2",)) else None
  model_v_ego = float(model.velocity.x[0]) if model is not None and len(model.velocity.x) else None
  closing = closing_target_in_path((lead_one, lead_two), model.leadsV3 if model is not None else None, float(CS.vEgo), model_v_ego)
  debug = {"launch_target_ms": launch, "lead_one": lead_one, "closing": closing, "lead_distance_m": lead_distance_m,
               "lead_rel_speed_ms": lead_rel_speed_ms, "planner_term_ms": planner_term, "a_target": a_target, "planner_cruise_ms": cap}
  return normal, lead_present, debug


class _State:
  def __init__(self, CP):
    self.icbm = Icbm(CP)
    self.increase_block = IncreaseBlock()
    self.launch_active = self.was_stopped = self.gas_snap = self.gas_snapped = self.gas_pressed_prev = False
    self.gas_floor = self.gas_floor_age = 0.0
    self.error_count, self.error_log_t = 0, -1e9


def _fresh(sm, now_ns, names=REQUIRED) -> bool:
  if now_ns is None:  # unit callers without a clock: trust the caller
    return True
  return all(sm.seen[n] and sm.valid[n] and sm.alive[n] and 0 < int(sm.logMonoTime[n]) <= now_ns and
             now_ns - int(sm.logMonoTime[n]) <= MAX_AGE_NS and 0 < int(sm.recv_time[n] * 1e9) <= now_ns and
             now_ns - int(sm.recv_time[n] * 1e9) <= MAX_AGE_NS for n in names)


def _shape(state, CS, CC, normal, lead_present, dbg, set_speed, is_metric, ceiling_ms):
  """Launch, gas-release floor and increase block on top of the planner target."""
  v_ego, gas_pressed, enabled = float(CS.vEgo), bool(CS.gasPressed), bool(CC.enabled)
  driver_button = is_speed_button_press(CS.buttonEvents)
  launch, lead_one = dbg["launch_target_ms"], dbg["lead_one"]
  blocked = state.increase_block.update(lead_one, lead_present, dbg["closing"], v_ego)
  close_cap = close_lead_cap_ms(lead_one, v_ego, normal)
  state.launch_active, state.was_stopped = update_launch_state(
    state.launch_active, state.was_stopped, enabled, v_ego, bool(CS.standstill), gas_pressed, driver_button, launch,
    set_speed_ms=set_speed, hold_target_ms=normal, lead_cap_ms=close_cap)

  brake_pressed = bool(CS.brakePressed)
  state.gas_snap = want_gas_snap(enabled, gas_pressed, driver_button, brake_pressed, v_ego, set_speed, launch)
  snapped = state.gas_snapped and gas_pressed or state.gas_snap
  floor = update_gas_release_floor(state.gas_floor, state.gas_pressed_prev, gas_pressed, enabled, v_ego, bool(CS.standstill),
                                   brake_pressed, driver_button, set_speed, is_metric, snapped=state.gas_snapped)
  state.gas_snapped = snapped
  if floor > 0.0:
    new_release = state.gas_pressed_prev and not gas_pressed
    state.gas_floor_age = 0.0 if new_release else state.gas_floor_age + DT_CTRL
    if gas_release_floor_expired(state.gas_floor_age, lead_present, dbg["lead_rel_speed_ms"], normal, min(floor, launch),
                                 dbg["lead_distance_m"], v_ego):
      floor = 0.0
  state.gas_floor, state.gas_pressed_prev = floor, gas_pressed

  if state.launch_active:
    target = min(launch, close_cap)
  elif floor > 0.0:
    target = max(normal, min(floor, launch))
  else:
    target = normal
  # A curve/stop/speed-limit slowdown from the planner beats launch and the gas-release floor (a >= 0 launch stays uncapped).
  if dbg["a_target"] < 0.0:
    target = min(target, dbg["planner_term_ms"])
  # Defensive: nothing here may raise the set above the driver ceiling.
  target = min(IncreaseBlock.apply(target, set_speed, blocked), ceiling_ms)
  cap = dbg.get("planner_cruise_ms")
  return target if cap is None else min(target, cap)


def update(card, CS, CC, now_ns):
  out = card.CI.CS
  out.icbm_send_button, out.icbm_counter_sync, out.icbm_v_target = 0, False, 0.0
  if not getattr(card, "icbm_on", False):
    return
  state = getattr(card, "icbm_state", None)
  if state is None:
    state = card.icbm_state = _State(card.CP)
  try:
    if getattr(getattr(card, "v_cruise_helper", None), "icbm_settling", False):  # dash may still show the pre-SET speed: no presses
      state.icbm._reset()
      return
    ceiling_kph = float(CS.vCruise)
    if not _fresh(card.sm, now_ns) or not math.isfinite(ceiling_kph) or not 0 < ceiling_kph < V_CRUISE_UNSET_KPH:
      state.icbm._reset()
      return
    normal, lead_present, dbg = planner_target(card.sm, CS, ceiling_kph, now_ns)
    if normal is None:
      state.icbm._reset()
      return
    ceiling_ms = ceiling_kph / 3.6
    target = _shape(state, CS, CC, normal, lead_present, dbg, float(CS.cruiseState.speedCluster), card.is_metric, ceiling_ms)
    button, v_target = state.icbm.run(CS, CC, target, card.is_metric, lead_present=lead_present, gas_snap=state.gas_snap,
                                      counter_sync=True)
    out.icbm_send_button, out.icbm_counter_sync, out.icbm_v_target = button, True, float(v_target)
  except (AttributeError, KeyError, TypeError, ValueError, IndexError, OverflowError):
    # Card must not crash, but a swallowed schema error must show in the logs (a missing field once disabled ICBM silently).
    state.error_count += 1
    if monotonic() - state.error_log_t >= 10.0:
      state.error_log_t = monotonic()
      cloudlog.exception("icbm_caller.update failed, ICBM output dropped")
    state.icbm._reset()
