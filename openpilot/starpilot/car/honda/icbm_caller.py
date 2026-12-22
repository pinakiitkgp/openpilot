"""ICBM: on Honda Bosch stock ACC, walk the dash set speed with SCM_BUTTONS presses toward a target.

Ported back from the old pr10 branch (called redneck cruise there). Outputs are in-process attributes on
card.CI.CS (icbm_send_button, icbm_counter_sync, icbm_v_target); nothing is published and no CAN, safety or
capnp definition changes. All target-source reading lives in planner_target().
"""

import math
from time import monotonic

from opendbc.car.honda.values import HondaFlags
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.icbm import (Icbm, IncreaseBlock, close_lead_cap_ms, closing_target_in_path, gas_release_floor_expired,
                                          get_model_only_far_lead_target_ms, is_far_lead_corroborated, is_speed_button_press,
                                          lead_slowing_for_traffic, LEAD_FREE_PLAN_BELOW_LEAD_MS,
                                          select_icbm_target_speed, update_gas_release_floor, update_launch_state, want_gas_snap)

DECREASE_LOOKAHEAD_POINTS = 10
SERVICES = ("longitudinalPlan", "radarState", "modelV2", "selfdriveState", "starpilotLongitudinalPlan")
MAX_AGE_NS = 150_000_000
REQUIRED = ("longitudinalPlan", "selfdriveState")  # radarState and modelV2 are optional, as in the old pr10 card
V_CRUISE_UNSET_KPH = 255
LEAD_FREE_HOLD_S = 1.5  # after a frame that was lead-aware, stay lead-aware this long (replay: lead-free flipped ~20x per lead-minute without it)
LEAD_FREE_MIN_GAP_S = 1.5  # lead-free only when the lead is at least this many seconds ahead (dRel / max(vEgo, 1)); closer, the lead-aware target stays
LEAD_FREE_MIN_VREL_MS = -0.5  # lead-free only when the lead is not closing faster than this (m/s, vRel)
CLOSING_NO_RAISE_VREL_MS = -0.5  # while leadOne closes faster than this (m/s), no path may raise the target above the set speed
LEAD_FREE_CURVE_DIP_CAP_MS = 2.0 * CV.MPH_TO_MS  # a plan minimum more than this under plannerCruiseSpeed is a dip (curve, stop, slowdown) ...
LEAD_FREE_CURVE_DIP_REF_MS = 1.0  # m/s; ... that stays lead-aware unless the lead or ego speed explains it (plan min within this of min(vLead, vEgo))
RAISE_DEADBAND_STEPS = 1.0  # a raise needs the target more than this many grid steps above the set speed (up only, decreases are immediate)
RAISE_MIN_INTERVAL_S = 1.0  # at most one raise step per this long (Icbm already waits 1.0 s after a decrease; a step lands 0.15-0.42 s after its press)
CEILING_MODE = True  # behind a lead, stock ACC's radar follows the lead itself: ICBM sets a ceiling above it instead of tracking the plan
CEILING_MARGIN_MPH = 3.0  # ceiling = round_up_to_grid(vLead + margin); replay-tuned within 2-5 mph
CEILING_HOLD_S = 1.0  # the ceiling moves only when the new value differs by >= 1 grid step and has persisted this long
CEILING_CLOSING_NO_RAISE_VREL_MS = -0.3  # ceiling mode only: a lead closing faster than this (m/s) blocks raises (r5 paths keep -0.5)
CEILING_PLAN_DROP_MS = 2.0 * CV.MPH_TO_MS  # plan minimum this far under vLead (stop, curve, cut-in): drop at once to min(ceiling, plan target)
RAISE_GOAL_TIMEOUT_S = 2.0  # a raise step whose press never showed on the cluster is dropped after this long, then re-evaluated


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


def planner_target(sm, CS, ceiling_kph: float, now_ns: int | None = None, allow_lead_free: bool = True):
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
  lead_ok = lead_one is not None and lead_one.present and math.isfinite(float(lead_one.dRel)) and math.isfinite(float(lead_one.vRel))
  # The plan's hasLead trails radarState by a planner cycle, so on the frame a lead appears the plan still says "no lead" and the no-lead target
  # (above the set speed) would be sent. leadOne is what the gap and closing terms below already read, so it also decides lead presence here.
  lead_present = bool(plan.hasLead) or bool(lead_ok)
  # Stock-ACC plans are not cruise-capped (free flow ramps up), so only a lead, a stop or a non-cruise source may lower the target.
  allow_plan_decrease = bool(lead_present or plan.shouldStop or str(plan.longitudinalPlanSource) != "cruise")
  if lead_present and plan_speeds:
    lookahead = len(plan_speeds)
    if lead_one is not None and lead_one.present:
      lead_distance_m = max(float(lead_one.dRel), 0.0)
      lead_rel_speed_ms = float(lead_one.vRel)
      lead_speed_ms = float(lead_one.vLead)
      lead_corroborated = is_far_lead_corroborated(getattr(lead_one, "radar", False), getattr(lead_one, "modelProb", 0.0))

  cap = planner_cruise_cap(sm, now_ns)
  # Lead-free: a steady or speeding-up lead no longer lowers the set speed (stock ACC keeps the gap). Needs the planner's
  # lead-free cap to carry curve/SLC/force-stop, a readable leadOne, no stop, and a plan that is not dropping well under the lead's
  # speed (that is a light or stop sign the lead is not part of). The reference is min(vLead, vEgo): a lead pulling away must not make
  # an ordinary launch plan (about vEgo+1) look like a stop.
  v_ego = float(CS.vEgo)
  # Time gap and closing speed (leadOne): lead-free only for a lead that is at least LEAD_FREE_MIN_GAP_S ahead and not closing.
  gap_ok = lead_ok and float(lead_one.dRel) / max(v_ego, 1.0) >= LEAD_FREE_MIN_GAP_S and float(lead_one.vRel) >= LEAD_FREE_MIN_VREL_MS
  closing_no_raise = bool(lead_ok and lead_present and float(lead_one.vRel) < CLOSING_NO_RAISE_VREL_MS)
  gap_close = bool(lead_ok and lead_present and float(lead_one.dRel) / max(v_ego, 1.0) < LEAD_FREE_MIN_GAP_S)
  # Plan dip: the planner exposes no curve flag (curve speed only shapes the MPC accel, plannerCruiseSpeed carries SLC/stops), so a dip is a plan
  # minimum clearly under plannerCruiseSpeed that the lead or ego speed does not account for (a lead-following plan sits near min(vLead, vEgo)).
  plan_dip = bool(cap is not None and plan_speeds and lead_ok and min(plan_speeds) < cap - LEAD_FREE_CURVE_DIP_CAP_MS and
                  min(plan_speeds) < min(float(lead_one.vLead), v_ego) - LEAD_FREE_CURVE_DIP_REF_MS)
  lead_free = bool(allow_lead_free and lead_present and cap is not None and lead_ok and gap_ok and not plan_dip and not plan.shouldStop and
                   not lead_slowing_for_traffic(lead_one) and
                   (not plan_speeds or min(plan_speeds) >= min(float(lead_one.vLead), v_ego) - LEAD_FREE_PLAN_BELOW_LEAD_MS))
  if lead_free:
    allow_plan_decrease = False

  cluster = float(CS.cruiseState.speedCluster)
  launch = select_icbm_target_speed(ceiling_kph, cluster, 0.0, plan_speeds, lookahead, allow_plan_decrease=False)
  normal = select_icbm_target_speed(ceiling_kph, cluster, 0.0, plan_speeds, lookahead, allow_plan_decrease=allow_plan_decrease,
                                    lead_present=lead_present, lead_distance_m=lead_distance_m, lead_rel_speed_ms=lead_rel_speed_ms,
                                    lead_speed_ms=lead_speed_ms, lead_corroborated=lead_corroborated)
  normal = min(normal, get_model_only_far_lead_target_ms(lead_one))
  if cap is not None:  # never aim above what the planner itself cruises at (SLC, curve, force stop, navigation, coast)
    launch, normal = min(launch, cap), min(normal, cap)
  a_target = float(plan.aTarget)
  if not math.isfinite(a_target):
    return None, lead_present, {}
  # The planner's own acceleration, as in starpilot/car/subaru/software_cruise_caller.py:36 (curve, stops and SLC arrive this way).
  # Lead-free: aTarget is the lead's gap-following decel, not a curve or stop, so it must not cap the set speed.
  planner_term = float("inf") if lead_free else max(0.0, float(CS.vEgo) * 1.01 + 3.0 * a_target)
  normal = min(normal, planner_term)
  model = sm["modelV2"] if _fresh(sm, now_ns, ("modelV2",)) else None
  model_v_ego = float(model.velocity.x[0]) if model is not None and len(model.velocity.x) else None
  closing = closing_target_in_path((lead_one, lead_two), model.leadsV3 if model is not None else None, float(CS.vEgo), model_v_ego)
  lead_v_ms = float(lead_one.vLead) if lead_ok and math.isfinite(float(getattr(lead_one, "vLead", float("nan")))) else None
  debug = {"lead_v_ms": lead_v_ms, "plan_min_ms": min(plan_speeds) if plan_speeds else None,
           "launch_target_ms": launch, "lead_one": lead_one, "closing": closing, "lead_distance_m": lead_distance_m,
               "lead_rel_speed_ms": lead_rel_speed_ms, "planner_term_ms": planner_term, "a_target": a_target, "planner_cruise_ms": cap, "lead_free": lead_free,
               "closing_no_raise": closing_no_raise, "gap_close": gap_close, "plan_dip": plan_dip}
  return normal, lead_present, debug


class _State:
  def __init__(self, CP):
    self.icbm = Icbm(CP)
    self.increase_block = IncreaseBlock()
    self.launch_active = self.was_stopped = self.gas_snap = self.gas_snapped = self.gas_pressed_prev = False
    self.gas_floor = self.gas_floor_age = 0.0
    self.error_count, self.error_log_t = 0, -1e9
    self.lead_aware_ns = -10**18
    self.raise_idle = int(RAISE_MIN_INTERVAL_S / DT_CTRL)  # frames since the last raise step began
    self.raise_goal, self.raise_age, self.set_prev = 0.0, 0, 0.0
    self.ceiling_ms, self.ceiling_cand, self.ceiling_cand_frames, self.ceiling_dir = 0.0, 0.0, 0, 0  # held ceiling (0 = none), candidate, age, direction
    self.dbg_ceiling_ms = self.dbg_r5_ms = 0.0  # last frame's ceiling and r5 target, for replay (0: mode idle)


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

  # Closing lead or a time gap under LEAD_FREE_MIN_GAP_S: the launch and gas-release levels may not raise the set speed (they stay at most at it).
  hold_set = set_speed > 0.0 and (dbg.get("closing_no_raise", False) or dbg.get("gap_close", False))
  boost = min(floor, launch, set_speed) if hold_set else min(floor, launch)
  launch_level = min(launch, close_cap, set_speed) if hold_set else min(launch, close_cap)
  if lead_present:  # behind any lead the planner's lead-aware target is the ceiling: a gas-release floor or launch may not set above it
    boost, launch_level = min(boost, normal), min(launch_level, normal)
  if state.launch_active:
    target = launch_level
  elif floor > 0.0:
    target = max(normal, boost)
  else:
    target = normal
  # A curve/stop/speed-limit slowdown from the planner beats launch and the gas-release floor (a >= 0 launch stays uncapped).
  if dbg["a_target"] < 0.0:
    target = min(target, dbg["planner_term_ms"])
  # Defensive: nothing here may raise the set above the driver ceiling.
  target = min(IncreaseBlock.apply(target, set_speed, blocked), ceiling_ms)
  cap = dbg.get("planner_cruise_ms")
  target = target if cap is None else min(target, cap)
  if dbg.get("closing_no_raise", False) and set_speed > 0.0:  # a closing lead: no path (launch, floor, lead-free, plan) raises the set speed
    target = min(target, set_speed)
  state.dbg_ceiling_ms = state.dbg_r5_ms = 0.0
  lead_v, plan_min = dbg.get("lead_v_ms"), dbg.get("plan_min_ms")
  if CEILING_MODE and lead_present and lead_v is not None and set_speed > 0.0:
    target = _ceiling_target(state, target, lead_v, plan_min, set_speed, is_metric, ceiling_ms, dbg)
  else:
    state.ceiling_ms, state.ceiling_cand_frames = 0.0, 0
  free = launch_level if state.launch_active else boost if floor > 0.0 else 0.0  # launch / gas-release levels stay unlimited
  return _limit_raise(state, target, set_speed, is_metric, free=free, limit=lead_present)


def _ceiling_target(state, r5_target, lead_v, plan_min, set_speed, is_metric, ceiling_ms, dbg):
  """Lead ceiling: round_up_to_grid(vLead + margin), clamped to the driver max, the planner cruise cap and the lead-free launch target.
  Hysteresis: it moves only to a value >= 1 grid step away that persisted CEILING_HOLD_S. A plan minimum under vLead - 2 mph (stop, curve,
  cut-in) drops at once to min(ceiling, r5 target). Closing / gap < 1.5 s holds still never raise above the set speed."""
  step = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
  limit = min(ceiling_ms, dbg["launch_target_ms"])
  cap = dbg.get("planner_cruise_ms")
  limit = limit if cap is None else min(limit, cap)
  raw = min(math.ceil((lead_v + CEILING_MARGIN_MPH * CV.MPH_TO_MS) / step - 1e-6) * step, limit)
  held = state.ceiling_ms
  if held <= 0.0:
    state.ceiling_ms, state.ceiling_cand_frames = raw, 0
  elif abs(raw - held) < step - 1e-6:
    state.ceiling_cand_frames = 0
  else:  # persisted = on the same side of the held value by >= 1 step for the whole hold; a ramping lead keeps resetting an exact-match test
    direction = 1 if raw > held else -1
    if direction != state.ceiling_dir or state.ceiling_cand_frames == 0:
      state.ceiling_dir, state.ceiling_cand, state.ceiling_cand_frames = direction, raw, 1
    else:
      state.ceiling_cand = min(state.ceiling_cand, raw) if direction > 0 else max(state.ceiling_cand, raw)  # the conservative end of the window
      state.ceiling_cand_frames += 1
    if state.ceiling_cand_frames * DT_CTRL >= CEILING_HOLD_S:
      state.ceiling_ms, state.ceiling_cand_frames = state.ceiling_cand, 0
  ceil_ms = min(state.ceiling_ms, limit)  # the cap / driver max may have dropped under the held value
  state.dbg_ceiling_ms, state.dbg_r5_ms = ceil_ms, r5_target
  new = ceil_ms
  if plan_min is not None and plan_min < lead_v - CEILING_PLAN_DROP_MS:
    new = min(ceil_ms, r5_target)
  lead_one = dbg.get("lead_one")
  closing = lead_one is not None and float(lead_one.vRel) < CEILING_CLOSING_NO_RAISE_VREL_MS
  if closing or dbg.get("closing_no_raise", False) or dbg.get("gap_close", False):
    new = min(new, set_speed)
  return new


def _limit_raise(state, target, set_speed, is_metric, free=0.0, limit=True):
  """Up-only deadband and rate limit on set-speed raises; decreases and holds pass through untouched.
  free: the launch / gas-release level (m/s), which may still be reached at once; anything above it is rate limited.
  limit False (no lead): raises follow the plan at full speed; the in-flight goal is dropped so a lead appearing later starts clean
  (its first raise then steps from the current set speed, never to a stale goal)."""
  if not limit:
    state.raise_idle += 1
    state.raise_goal, state.set_prev = 0.0, set_speed
    return target
  free_t = min(target, free)
  limited = _limit_raise_core(state, target, set_speed, is_metric)
  return max(limited, free_t)


def _limit_raise_core(state, target, set_speed, is_metric):
  state.raise_idle += 1
  step = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
  decreased = set_speed < state.set_prev - 0.5 * step  # the cluster stepped down: any raise in flight is stale
  state.set_prev = set_speed
  if set_speed <= 0.0 or target <= set_speed or decreased:
    state.raise_goal = 0.0
  if set_speed <= 0.0 or target <= set_speed:
    return target
  if state.raise_goal > 0.0:  # a raise step is in flight: keep aiming at it until the cluster shows it (or it times out)
    state.raise_age += 1
    if set_speed < state.raise_goal - 0.5 * step and state.raise_age * DT_CTRL < RAISE_GOAL_TIMEOUT_S:
      return min(target, state.raise_goal)
    state.raise_goal = 0.0
  if target - set_speed <= RAISE_DEADBAND_STEPS * step + 1e-6 or state.raise_idle * DT_CTRL < RAISE_MIN_INTERVAL_S:
    return set_speed
  state.raise_goal, state.raise_age, state.raise_idle = set_speed + step, 0, 0
  return min(target, state.raise_goal)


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
    holding = now_ns - state.lead_aware_ns < LEAD_FREE_HOLD_S * 1e9
    normal, lead_present, dbg = planner_target(card.sm, CS, ceiling_kph, now_ns, allow_lead_free=not holding)
    if lead_present and not holding and not dbg.get("lead_free", False):  # a hold never re-arms itself
      state.lead_aware_ns = now_ns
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
