import math
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.starpilot.car.honda import icbm_caller
from openpilot.starpilot.car.honda.icbm_caller import SERVICES, eligible, planner_target, requested, update

NOW = 10_000_000_000
KPH = 1 / 3.6
ButtonType = car.CarState.ButtonEvent.Type
INCREASE, DECREASE = 1, 2


class FakeSM:
  def __init__(self, plan, lead=None, age_ns=10_000_000, seen=True):
    mono = NOW - age_ns
    self.seen = dict.fromkeys(SERVICES, seen)
    self.valid = dict.fromkeys(SERVICES, True)
    self.alive = dict.fromkeys(SERVICES, True)
    self.logMonoTime = dict.fromkeys(SERVICES, mono)
    self.recv_time = dict.fromkeys(SERVICES, mono / 1e9)
    no_lead = SimpleNamespace(present=False)
    self.d = {
      "longitudinalPlan": plan,
      "radarState": SimpleNamespace(leadOne=lead or no_lead, leadTwo=no_lead),
      "modelV2": SimpleNamespace(velocity=SimpleNamespace(x=[25.0]), leadsV3=[]),
    }

  def __getitem__(self, k):
    return self.d[k]


def _plan(speed_ms, has_lead=False, source="cruise", a_target=1.0):
  return SimpleNamespace(speeds=[speed_ms] * 33, hasLead=has_lead, shouldStop=False, longitudinalPlanSource=source, aTarget=a_target)


def _card(sm, on=True):
  return SimpleNamespace(icbm_on=on, sm=sm, CI=SimpleNamespace(CS=SimpleNamespace()), is_metric=True,
                         CP=SimpleNamespace(brand="honda"))


def _cs(cluster_kph=80.0, ceiling_kph=100.0, events=()):
  return SimpleNamespace(vCruise=ceiling_kph, vEgo=22.0, gasPressed=False, brakePressed=False, standstill=False,
                         buttonEvents=list(events), cruiseState=SimpleNamespace(speedCluster=cluster_kph * KPH))


def _cc():
  return SimpleNamespace(enabled=True, cruiseControl=SimpleNamespace(override=False, cancel=False, resume=False))


def _button_event(pressed):
  return car.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=pressed)


def _run(card, cs_fn, frames):
  out = []
  for i in range(frames):
    update(card, cs_fn(i), _cc(), NOW)
    out.append((card.CI.CS.icbm_send_button, card.CI.CS.icbm_v_target))
  return out


def test_closing_lead_gives_decrease():
  lead = SimpleNamespace(present=True, dRel=30.0, vRel=-6.0, vLead=16.0, radar=True, modelProb=0.9, radarTrackId=3)
  card = _card(FakeSM(_plan(14.0, has_lead=True), lead))
  buttons = {b for b, _ in _run(card, lambda i: _cs(cluster_kph=100.0), 400)}
  assert DECREASE in buttons and INCREASE not in buttons


def test_free_flow_plan_never_raises_target_above_ceiling():
  card = _card(FakeSM(_plan(40.0)))  # plan wants 144 km/h, driver ceiling is 100
  res = _run(card, lambda i: _cs(cluster_kph=80.0, ceiling_kph=100.0), 400)
  assert all(v <= 100.0 for _, v in res)
  assert all(b != DECREASE for b, _ in res)


def test_driver_speed_button_hold_blocks_frames_until_release_plus_half_second():
  card = _card(FakeSM(_plan(40.0)))
  hold, after = 100, 49  # 100 Hz: 0.49 s after the release edge is still blocked
  res = _run(card, lambda i: _cs(events=[_button_event(True)] if i == 0 else [_button_event(False)] if i == hold else []),
             hold + 1 + after)
  assert all(b == 0 for b, _ in res)
  later = _run(card, lambda i: _cs(), 300)
  assert any(b == INCREASE for b, _ in later)


def test_stale_or_unseen_inputs_give_no_frames():
  for sm in (FakeSM(_plan(40.0), age_ns=500_000_000), FakeSM(_plan(40.0), seen=False)):
    card = _card(sm)
    assert all(b == 0 for b, _ in _run(card, lambda i: _cs(), 300))


def test_unset_ceiling_gives_no_frames():
  card = _card(FakeSM(_plan(40.0)))
  assert all(b == 0 for b, _ in _run(card, lambda i: _cs(ceiling_kph=255.0), 300))


def test_flag_off_leaves_outputs_zero_and_nothing_subscribed():
  card = _card(FakeSM(_plan(40.0)), on=False)
  card.CI.CS.icbm_send_button = 2  # stale value must be cleared
  update(card, _cs(), _cc(), NOW)
  assert (card.CI.CS.icbm_send_button, card.CI.CS.icbm_counter_sync, card.CI.CS.icbm_v_target) == (0, False, 0.0)
  assert not hasattr(card, "icbm_state")
  assert requested(SimpleNamespace(get_bool=lambda k: False)) is False
  assert requested(SimpleNamespace(get_bool=lambda k: (_ for _ in ()).throw(KeyError(k)))) is False


def test_eligible_requires_stock_acc_bosch_radar():
  flags = icbm_caller.HondaFlags
  base = {"brand": "honda", "flags": int(flags.BOSCH), "pcmCruise": True, "openpilotLongitudinalControl": False}
  assert eligible(SimpleNamespace(**base))
  assert not eligible(SimpleNamespace(**{**base, "openpilotLongitudinalControl": True}))
  assert not eligible(SimpleNamespace(**{**base, "flags": int(flags.BOSCH | flags.BOSCH_RADARLESS)}))
  assert not eligible(SimpleNamespace(**{**base, "brand": "toyota"}))


def test_a_target_term_lowers_target_without_a_lead():
  # plan speeds are free flow (40 m/s) but the planner wants -2 m/s^2 (curve / stop): 22*1.01 - 6 = 16.2 m/s = 58 km/h
  card = _card(FakeSM(_plan(40.0, a_target=-2.0)))
  res = _run(card, lambda i: _cs(cluster_kph=80.0), 400)
  assert DECREASE in {b for b, _ in res} and res[-1][1] <= 59


def test_planner_target_is_min_of_ceiling_a_target_and_lead_path():
  sm = FakeSM(_plan(40.0, a_target=5.0))
  target, lead, _ = planner_target(sm, _cs(cluster_kph=80.0, ceiling_kph=100.0), 100.0)
  assert target <= 100.0 * KPH + 1e-9 and not lead
  target, _, _ = planner_target(FakeSM(_plan(40.0, a_target=-0.5)), _cs(), 100.0)
  assert abs(target - (22.0 * 1.01 - 1.5)) < 1e-6
  target, _, _ = planner_target(FakeSM(_plan(14.0, has_lead=True, a_target=0.5)), _cs(), 100.0)
  assert target <= 14.0 + 1e-6  # lead path still lowers


def test_non_finite_a_target_gives_no_target():
  assert planner_target(FakeSM(_plan(40.0, a_target=float("nan"))), _cs(), 100.0)[0] is None
  card = _card(FakeSM(_plan(40.0, a_target=float("nan"))))
  assert all(b == 0 for b, _ in _run(card, lambda i: _cs(), 300))


def test_slc_command_lowering_ceiling_lowers_planner_target():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.car.cruise import VCruiseHelper
  h = VCruiseHelper(NS(pcmCruise=True, openpilotLongitudinalControl=False, brand="honda", minEnableSpeed=0.0), icbm=True)
  before = planner_target(FakeSM(_plan(40.0, a_target=5.0)), _cs(), 100.0)[0]
  h.apply_slc_target(15.0, True)  # slcCruiseCommand target 54 km/h
  after = planner_target(FakeSM(_plan(40.0, a_target=5.0)), _cs(), h.v_cruise_kph)[0]
  assert before > after and after <= 54.0 * KPH + 1e-9


def _shape_target(monkeypatch, a_target, launch_active):
  from openpilot.starpilot.car.honda import icbm_caller as ic
  monkeypatch.setattr(ic, "update_launch_state", lambda *a, **k: (launch_active, False))
  monkeypatch.setattr(ic, "update_gas_release_floor", lambda *a, **k: 0.0 if launch_active else 25.0)
  monkeypatch.setattr(ic, "want_gas_snap", lambda *a, **k: False)
  cs = SimpleNamespace(vEgo=22.0, gasPressed=False, brakePressed=False, standstill=False, buttonEvents=[], cruiseState=SimpleNamespace(speedCluster=22.0))
  cc = SimpleNamespace(enabled=True)
  planner_term = max(0.0, 22.0 * 1.01 + 3.0 * a_target)
  dbg = {"launch_target_ms": 27.0, "lead_one": None, "closing": False, "lead_distance_m": 0.0, "lead_rel_speed_ms": 0.0,
             "planner_term_ms": planner_term, "a_target": a_target}
  return ic._shape(ic._State(SimpleNamespace(brand="honda")), cs, cc, min(10.0, planner_term), False, dbg, 22.0, True, 27.0), planner_term


def test_floor_follows_negative_a_target(monkeypatch):
  target, term = _shape_target(monkeypatch, -2.0, False)
  assert target <= term + 1e-9 and target < 22.0


def test_launch_and_floor_unchanged_when_a_target_not_negative(monkeypatch):
  assert _shape_target(monkeypatch, 0.0, True)[0] == 27.0  # launch, not capped by the planner term
  assert _shape_target(monkeypatch, 0.0, False)[0] == 25.0  # floor wins over a low normal, as before


def test_stale_radar_and_model_do_not_reset_state():
  sm = FakeSM(_plan(40.0))
  sm.seen["radarState"] = False
  sm.alive["modelV2"] = False
  card = _card(sm)
  _run(card, lambda i: _cs(cluster_kph=60.0), 300)
  assert card.CI.CS.icbm_counter_sync is True  # ran; a stale plan would reset and stay False
  sm.alive["longitudinalPlan"] = False
  update(card, _cs(), _cc(), NOW)
  assert card.CI.CS.icbm_send_button == 0


class RealSM(FakeSM):
  """Real capnp readers (log.Event), so a field this branch's schema lacks raises like on the car."""
  def __init__(self, lead=True):
    super().__init__(None)
    from openpilot.cereal import log
    ev = log.Event.new_message()
    plan = ev.init("longitudinalPlan")
    plan.speeds = [20.0] * 33
    plan.hasLead, plan.aTarget = lead, 0.5
    ev = log.Event.new_message()
    radar = ev.init("radarState")
    radar.leadOne.present, radar.leadOne.dRel, radar.leadOne.vRel = lead, 30.0, -2.0
    radar.leadOne.vLead, radar.leadOne.radar, radar.leadOne.modelProb = 18.0, True, 0.9
    ev = log.Event.new_message()
    model = ev.init("modelV2")
    model.velocity.x = [22.0]
    self.d = {"longitudinalPlan": plan.as_reader() if hasattr(plan, "as_reader") else plan, "radarState": radar, "modelV2": model}


def test_real_capnp_messages_reach_a_target_and_a_lead():
  sm = RealSM()
  target, lead_present, dbg = planner_target(sm, _cs(), 100.0, NOW)
  assert lead_present and dbg["lead_distance_m"] == 30.0 and dbg["lead_rel_speed_ms"] == -2.0
  card = _card(sm)
  update(card, _cs(), _cc(), NOW)
  assert card.icbm_state.error_count == 0 and card.CI.CS.icbm_v_target > 0.0


def test_swallowed_error_is_counted_and_logged_once_per_window(monkeypatch):
  logged = []
  monkeypatch.setattr(icbm_caller.cloudlog, "exception", lambda *a, **k: logged.append(a))
  sm = RealSM()
  card = _card(sm)
  bad = _cs()
  del bad.vEgo  # SimpleNamespace without the field: AttributeError inside update
  update(card, bad, _cc(), NOW)
  update(card, bad, _cc(), NOW)
  assert card.icbm_state.error_count == 2 and len(logged) == 1


def _cap_sm(plan, cap=None, valid_flag=True, **kw):
  sm = FakeSM(plan, **kw)
  if cap is not None:
    sm.d["starpilotLongitudinalPlan"] = SimpleNamespace(plannerCruiseSpeed=cap, plannerCruiseSpeedValid=valid_flag)
  return sm


def test_planner_cruise_cap_lowers_launch_and_normal():
  base = planner_target(FakeSM(_plan(40.0, a_target=5.0)), _cs(), 100.0, NOW)
  capped = planner_target(_cap_sm(_plan(40.0, a_target=5.0), 15.0), _cs(), 100.0, NOW)
  assert base[0] > 15.0 and base[2]["launch_target_ms"] > 15.0 and base[2]["planner_cruise_ms"] is None
  assert capped[0] <= 15.0 and capped[2]["launch_target_ms"] <= 15.0 and capped[2]["planner_cruise_ms"] == 15.0
  above = planner_target(_cap_sm(_plan(40.0, a_target=5.0), 99.0), _cs(), 100.0, NOW)
  assert above[0] == base[0] and above[2]["launch_target_ms"] == base[2]["launch_target_ms"]


def test_planner_cruise_cap_invalid_stale_missing_equal_no_cap():
  base = planner_target(FakeSM(_plan(40.0, a_target=5.0)), _cs(), 100.0, NOW)
  cases = [_cap_sm(_plan(40.0, a_target=5.0), 15.0, valid_flag=False), _cap_sm(_plan(40.0, a_target=5.0), float("nan")),
           _cap_sm(_plan(40.0, a_target=5.0), -1.0), _cap_sm(_plan(40.0, a_target=5.0), float("inf"))]
  stale = _cap_sm(_plan(40.0, a_target=5.0), 15.0)
  stale.logMonoTime["starpilotLongitudinalPlan"] = NOW - 200_000_000
  stale.recv_time["starpilotLongitudinalPlan"] = (NOW - 200_000_000) / 1e9
  unseen = _cap_sm(_plan(40.0, a_target=5.0), 15.0)
  unseen.seen["starpilotLongitudinalPlan"] = False
  invalid_msg = _cap_sm(_plan(40.0, a_target=5.0), 15.0)
  invalid_msg.valid["starpilotLongitudinalPlan"] = False
  for sm in cases + [stale, unseen, invalid_msg]:
    got = planner_target(sm, _cs(), 100.0, NOW)
    assert got[0] == base[0] and got[2]["launch_target_ms"] == base[2]["launch_target_ms"] and got[2]["planner_cruise_ms"] is None


def test_planner_cruise_cap_in_shape_branches(monkeypatch):
  from openpilot.starpilot.car.honda import icbm_caller as ic
  for launch_active in (True, False):  # launch branch, floor branch
    monkeypatch.setattr(ic, "update_launch_state", lambda *a, launch_active=launch_active, **k: (launch_active, False))
    monkeypatch.setattr(ic, "update_gas_release_floor", lambda *a, launch_active=launch_active, **k: 0.0 if launch_active else 25.0)
    monkeypatch.setattr(ic, "want_gas_snap", lambda *a, **k: False)
    cs = SimpleNamespace(vEgo=22.0, gasPressed=False, brakePressed=False, standstill=False, buttonEvents=[], cruiseState=SimpleNamespace(speedCluster=22.0))
    dbg = {"launch_target_ms": 15.0, "lead_one": None, "closing": False, "lead_distance_m": 0.0, "lead_rel_speed_ms": 0.0,
               "planner_term_ms": 30.0, "a_target": 1.0, "planner_cruise_ms": 15.0}  # caller already capped launch/normal
    got = ic._shape(ic._State(SimpleNamespace(brand="honda")), cs, SimpleNamespace(enabled=True), 15.0, False, dbg, 22.0, True, 27.0)
    assert got <= 15.0
    dbg = dict(dbg, launch_target_ms=27.0, planner_cruise_ms=15.0)  # final min() alone must hold
    got = ic._shape(ic._State(SimpleNamespace(brand="honda")), cs, SimpleNamespace(enabled=True), 20.0, False, dbg, 22.0, True, 27.0)
    assert got <= 15.0


def test_planner_cruise_cap_zero_does_not_raise():
  normal, _, dbg = planner_target(_cap_sm(_plan(40.0, a_target=5.0), 0.0), _cs(), 100.0, NOW)
  assert normal <= 0.0 and dbg["launch_target_ms"] <= 0.0 and dbg["planner_cruise_ms"] == 0.0
  card = _card(_cap_sm(_plan(40.0, a_target=5.0), 0.0))
  res = _run(card, lambda i: _cs(cluster_kph=60.0), 400)
  assert card.icbm_state.error_count == 0 and DECREASE in {b for b, _ in res}
  print("cap 0.0 final v_target", res[-1][1], "buttons", sorted({b for b, _ in res}))


# ---- lead-free set speed (sunnypilot-style): a steady or speeding-up lead does not lower the set speed ----
def _sm_lf(plan, lead, cruise_cap_ms=25.0):
  sm = FakeSM(plan, lead)
  sm.d["starpilotLongitudinalPlan"] = SimpleNamespace(plannerCruiseSpeed=cruise_cap_ms, plannerCruiseSpeedValid=True)
  return sm


def _lead(d=40.0, v_rel=0.0, v_lead=22.0, a=0.0):
  return SimpleNamespace(present=True, dRel=d, vRel=v_rel, vLead=v_lead, aLeadK=a, radar=True, modelProb=0.9, radarTrackId=3)


def _lf_plan(a_target=-0.8, speed_ms=21.0, should_stop=False, source="lead0"):
  p = _plan(speed_ms, has_lead=True, source=source, a_target=a_target)
  p.shouldStop = should_stop
  return p


def _target(sm, cluster_kph=80.0, ceiling_kph=100.0):
  return planner_target(sm, _cs(cluster_kph=cluster_kph, ceiling_kph=ceiling_kph), ceiling_kph, NOW)


def test_lead_free_steady_lead_does_not_lower_set_speed():
  # the plan (speeds 15, aTarget -0.8) is the lead-following plan and would have cut the set speed
  t, _, dbg = _target(_sm_lf(_lf_plan(), _lead(v_rel=0.0)))
  assert dbg["lead_free"] and t == min(100.0 * KPH, 25.0)


def test_lead_free_accelerating_lead_does_not_lower_set_speed():
  t, _, dbg = _target(_sm_lf(_lf_plan(speed_ms=24.0), _lead(v_rel=3.0, v_lead=25.0, a=0.8)))
  assert dbg["lead_free"] and t == min(100.0 * KPH, 25.0)


def test_decelerating_lead_still_lowers_set_speed():
  t, _, dbg = _target(_sm_lf(_lf_plan(), _lead(v_rel=-1.0, v_lead=21.0, a=-1.2)))
  assert not dbg["lead_free"] and t < 80.0 * KPH


def test_fast_closing_lead_still_lowers_set_speed():
  t, _, dbg = _target(_sm_lf(_lf_plan(), _lead(d=30.0, v_rel=-6.0, v_lead=16.0)))
  assert not dbg["lead_free"] and t < 80.0 * KPH


def test_should_stop_with_lead_still_lowers_set_speed():
  t, _, dbg = _target(_sm_lf(_lf_plan(should_stop=True, speed_ms=5.0), _lead(v_rel=0.0)))
  assert not dbg["lead_free"] and t < 80.0 * KPH


def test_lead_free_curve_cap_still_lowers_set_speed():
  t, _, dbg = _target(_sm_lf(_lf_plan(), _lead(v_rel=0.0), cruise_cap_ms=16.0))
  assert dbg["lead_free"] and t == 16.0 and t < 80.0 * KPH


def test_lead_free_never_crosses_ceiling_or_floor():
  sm = _sm_lf(_lf_plan(speed_ms=24.0), _lead(v_rel=3.0, v_lead=25.0, a=0.5), cruise_cap_ms=40.0)
  t, _, _ = _target(sm, ceiling_kph=90.0)
  assert t <= 90.0 * KPH + 1e-9
  card = _card(sm)
  res = _run(card, lambda i: _cs(cluster_kph=80.0, ceiling_kph=90.0), 300)
  assert all(v <= 90.0 for _, v in res)  # icbm_v_target is in km/h on a metric card; the Honda floor is applied in Icbm.run
  assert all(b != DECREASE for b, _ in res)


def test_lead_free_requires_planner_cap_and_readable_lead():
  sm = FakeSM(_lf_plan(), _lead())  # no starpilotLongitudinalPlan: old lead-aware path
  assert not _target(sm)[2]["lead_free"]
  sm = _sm_lf(_lf_plan(source="e2e", speed_ms=10.0), _lead(v_lead=22.0))  # plan far under the lead: a light or sign, keep the plan
  assert not _target(sm)[2]["lead_free"]
  sm = _sm_lf(_lf_plan(source="e2e", speed_ms=21.0), _lead(v_lead=22.0))  # e2e plan tracking the lead: lead-free
  assert _target(sm)[2]["lead_free"]


def test_lead_free_pulling_away_lead_with_launch_plan_near_ego():
  # a lead 8 m/s faster than ego: the launch plan is about vEgo+1, far under vLead-2, which used to read as "slowing for a stop"
  def run(v_lead):
    sm = _sm_lf(_lf_plan(speed_ms=15.0), _lead(v_rel=v_lead - 14.0, v_lead=v_lead))
    cs = _cs(cluster_kph=80.0, ceiling_kph=100.0)
    cs.vEgo = 14.0
    return planner_target(sm, cs, 100.0, NOW)[2]["lead_free"]
  assert run(22.0) is True
  # a lead that is slow (vLead 14 about vEgo) with a plan far below it is still a stop: not lead-free
  sm = _sm_lf(_lf_plan(speed_ms=9.0), _lead(v_rel=0.0, v_lead=14.0))
  cs = _cs(cluster_kph=80.0, ceiling_kph=100.0)
  cs.vEgo = 14.0
  assert planner_target(sm, cs, 100.0, NOW)[2]["lead_free"] is False


# ---- lead-free gate (time gap, closing, plan dip), raise limiter ----
def _cs_ego(v_ego, cluster_kph=80.0, ceiling_kph=100.0):
  cs = _cs(cluster_kph=cluster_kph, ceiling_kph=ceiling_kph)
  cs.vEgo = v_ego
  return cs


def test_closing_lead_at_1p1s_gap_is_lead_aware_and_never_raises():
  sm = _sm_lf(_lf_plan(speed_ms=24.0, a_target=0.2), _lead(d=24.2, v_rel=-0.8, v_lead=21.2, a=0.0))  # 22 m/s ego: gap 1.1 s, closing 0.8 m/s
  t, _, dbg = planner_target(sm, _cs_ego(22.0), 100.0, NOW)
  assert not dbg["lead_free"] and dbg["closing_no_raise"]
  res = _run(_card(sm), lambda i: _cs_ego(22.0, cluster_kph=80.0), 400)
  assert all(b != INCREASE for b, _ in res)  # never raised while closing, whatever the plan wants


def test_opening_lead_at_1p6s_gap_allows_lead_free():
  sm = _sm_lf(_lf_plan(), _lead(d=35.2, v_rel=1.0, v_lead=23.0))  # gap 1.6 s, opening
  assert planner_target(sm, _cs_ego(22.0), 100.0, NOW)[2]["lead_free"]
  sm = _sm_lf(_lf_plan(), _lead(d=35.2, v_rel=-0.6, v_lead=21.4))  # same gap but closing faster than 0.5 m/s: lead-aware
  assert not planner_target(sm, _cs_ego(22.0), 100.0, NOW)[2]["lead_free"]
  sm = _sm_lf(_lf_plan(), _lead(d=31.0, v_rel=1.0, v_lead=23.0))  # opening but only 1.4 s ahead: lead-aware
  assert not planner_target(sm, _cs_ego(22.0), 100.0, NOW)[2]["lead_free"]


def test_closing_never_raises_target_above_set_in_any_path(monkeypatch):
  from openpilot.starpilot.car.honda import icbm_caller as ic
  monkeypatch.setattr(ic, "update_launch_state", lambda *a, **k: (True, False))  # launch path wants 27 m/s
  monkeypatch.setattr(ic, "update_gas_release_floor", lambda *a, **k: 0.0)
  monkeypatch.setattr(ic, "want_gas_snap", lambda *a, **k: False)
  cs = SimpleNamespace(vEgo=22.0, gasPressed=False, brakePressed=False, standstill=False, buttonEvents=[], cruiseState=SimpleNamespace(speedCluster=22.0))
  dbg = {"launch_target_ms": 27.0, "lead_one": None, "closing": False, "lead_distance_m": 0.0, "lead_rel_speed_ms": -0.8,
         "planner_term_ms": 30.0, "a_target": 1.0, "closing_no_raise": True}
  got = ic._shape(ic._State(SimpleNamespace(brand="honda")), cs, SimpleNamespace(enabled=True), 26.0, True, dbg, 22.0, True, 30.0)
  assert got == 22.0
  got = ic._shape(ic._State(SimpleNamespace(brand="honda")), cs, SimpleNamespace(enabled=True), 15.0, True, dict(dbg, launch_target_ms=15.0), 22.0, True, 30.0)
  assert got == 15.0  # a decrease is untouched


ic_mod = icbm_caller


def _limit_state():
  return ic_mod._State(SimpleNamespace(brand="honda"))

STEP = 1.0 * KPH  # metric card: one grid step is 1 km/h


def test_raise_inside_one_step_deadband_is_held():
  st = _limit_state()
  set_ms = 80.0 * KPH
  for target_kph in (80.0, 80.5, 80.99, 81.0):  # up to exactly one step above: deadband
    assert ic_mod._limit_raise(st, target_kph * KPH, set_ms, True) == set_ms
  assert ic_mod._limit_raise(st, 83.0 * KPH, set_ms, True) == set_ms + STEP  # more than one step: a single step up


def test_raise_is_one_step_at_a_time_and_rate_limited():
  st = _limit_state()
  set_ms, target = 80.0 * KPH, 90.0 * KPH
  assert ic_mod._limit_raise(st, target, set_ms, True) == set_ms + STEP
  # the cluster has not moved yet: keep aiming at the step in flight
  for _ in range(30):
    assert ic_mod._limit_raise(st, target, set_ms, True) == set_ms + STEP
  # cluster shows the step; the next raise waits for RAISE_MIN_INTERVAL_S since the first one began
  set_ms += STEP
  held = 0
  while ic_mod._limit_raise(st, target, set_ms, True) == set_ms:
    held += 1
    assert held < 1000
  assert (31 + held) * 0.01 >= ic_mod.RAISE_MIN_INTERVAL_S - 0.011
  assert ic_mod._limit_raise(st, target, set_ms, True) <= set_ms + STEP + 1e-9  # again just one step


def test_decrease_is_immediate_and_resets_the_raise_goal():
  st = _limit_state()
  set_ms = 80.0 * KPH
  assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True) == set_ms + STEP
  assert ic_mod._limit_raise(st, 70.0 * KPH, set_ms, True) == 70.0 * KPH  # no deadband, no delay
  assert ic_mod._limit_raise(st, 79.9 * KPH, set_ms, True) == 79.9 * KPH
  assert st.raise_goal == 0.0


def test_curve_dip_stays_plan_following_not_lead_free():
  # cap 25, ego 22, lead steady at 22 and 3 s ahead, plan dips to 17 (a curve: nothing the lead explains): lead-aware, target follows the plan
  sm = _sm_lf(_lf_plan(speed_ms=17.0, a_target=-0.5, source="cruise"), _lead(d=66.0, v_rel=0.0, v_lead=22.0))
  t, _, dbg = planner_target(sm, _cs_ego(22.0), 100.0, NOW)
  assert dbg["plan_dip"] and not dbg["lead_free"] and t < 20.0
  # same lead, plan equal to the lead-following speed (about vEgo): no dip, lead-free keeps the cap
  sm = _sm_lf(_lf_plan(speed_ms=21.5), _lead(d=66.0, v_rel=0.0, v_lead=22.0))
  t, _, dbg = planner_target(sm, _cs_ego(22.0), 100.0, NOW)
  assert not dbg["plan_dip"] and dbg["lead_free"] and t == 25.0
  # a plan only slightly under the cap (within 2 mph) is not a dip
  sm = _sm_lf(_lf_plan(speed_ms=21.5), _lead(d=66.0, v_rel=0.0, v_lead=22.0), cruise_cap_ms=22.4)
  assert not planner_target(sm, _cs_ego(22.0), 100.0, NOW)[2]["plan_dip"]


def test_raise_above_launch_or_gas_floor_level_is_still_rate_limited():
  st = _limit_state()
  set_ms, floor = 60.0 * KPH, 70.0 * KPH
  got = ic_mod._limit_raise(st, 104.0 * KPH, set_ms, True, free=floor)  # lead-free wants 104 while a gas-release floor holds 70
  assert got == floor  # the floor level is reachable at once, the part above it is one step at a time (max() keeps the floor)
  got = ic_mod._limit_raise(st, 104.0 * KPH, 70.0 * KPH, True, free=floor)
  assert got <= 70.0 * KPH + STEP + 1e-9


# ---- round 3: limiter only with a lead, floor/launch capped behind a closing or close lead, stale goal cleared ----
def _shape_floor(monkeypatch, dbg_extra, lead_present, set_kph=60.0, floor_kph=70.0, normal_kph=60.0, launch_active=False):
  monkeypatch.setattr(ic_mod, "update_launch_state", lambda *a, **k: (launch_active, False))
  monkeypatch.setattr(ic_mod, "update_gas_release_floor", lambda *a, **k: floor_kph * KPH)
  monkeypatch.setattr(ic_mod, "want_gas_snap", lambda *a, **k: False)
  monkeypatch.setattr(ic_mod, "gas_release_floor_expired", lambda *a, **k: False)
  cs = SimpleNamespace(vEgo=set_kph * KPH, gasPressed=False, brakePressed=False, standstill=False, buttonEvents=[],
                       cruiseState=SimpleNamespace(speedCluster=set_kph * KPH))
  dbg = {"launch_target_ms": 104.0 * KPH, "lead_one": None, "closing": False, "lead_distance_m": 0.0, "lead_rel_speed_ms": 0.0,
         "planner_term_ms": 100.0, "a_target": 1.0, "closing_no_raise": False, "gap_close": False}
  dbg.update(dbg_extra)
  return ic_mod._shape(_limit_state(), cs, SimpleNamespace(enabled=True), normal_kph * KPH, lead_present, dbg, set_kph * KPH, True, 110.0 * KPH)


def test_no_lead_raise_is_not_rate_limited():
  st = _limit_state()
  set_ms = 80.0 * KPH
  for _ in range(5):  # no deadband, no rate limit, no step cap: the plan target passes at once
    assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True, limit=False) == 90.0 * KPH
  assert ic_mod._limit_raise(st, 80.5 * KPH, set_ms, True, limit=False) == 80.5 * KPH
  assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True, limit=True) == set_ms + STEP  # with a lead the same raise is one step


def test_lead_present_raise_is_limited_through_shape(monkeypatch):
  monkeypatch.setattr(ic_mod, "update_launch_state", lambda *a, **k: (False, False))
  monkeypatch.setattr(ic_mod, "update_gas_release_floor", lambda *a, **k: 0.0)
  monkeypatch.setattr(ic_mod, "want_gas_snap", lambda *a, **k: False)
  cs = SimpleNamespace(vEgo=22.0, gasPressed=False, brakePressed=False, standstill=False, buttonEvents=[], cruiseState=SimpleNamespace(speedCluster=80.0 * KPH))
  dbg = {"launch_target_ms": 90.0 * KPH, "lead_one": None, "closing": False, "lead_distance_m": 0.0, "lead_rel_speed_ms": 0.0,
         "planner_term_ms": 100.0, "a_target": 1.0}
  for lead, want in ((True, 80.0 * KPH + STEP), (False, 90.0 * KPH)):
    got = ic_mod._shape(_limit_state(), cs, SimpleNamespace(enabled=True), 90.0 * KPH, lead, dbg, 80.0 * KPH, True, 110.0 * KPH)
    assert abs(got - want) < 1e-9


def test_lead_acquisition_and_loss_leave_no_stale_goal_or_jump():
  st = _limit_state()
  set_ms = 80.0 * KPH
  assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True, limit=True) == set_ms + STEP  # raise in flight behind a lead
  assert st.raise_goal > 0.0
  assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True, limit=False) == 90.0 * KPH  # lead lost: plan at full speed, goal dropped
  assert st.raise_goal == 0.0
  # a lead appears mid-raise (set 85 on the way to 90): the first limited raise is one step from the current set, not a jump
  got = ic_mod._limit_raise(st, 90.0 * KPH, 85.0 * KPH, True, limit=True)
  assert got <= 85.0 * KPH + STEP + 1e-9


def test_gas_release_behind_closing_or_close_lead_does_not_raise(monkeypatch):
  for extra in ({"closing_no_raise": True}, {"gap_close": True}):
    got = _shape_floor(monkeypatch, extra, True)
    assert got <= 60.0 * KPH + 1e-9, extra  # floor 70 would raise, capped at the set speed
    got = _shape_floor(monkeypatch, extra, True, launch_active=True)  # launch level (104) capped the same way
    assert got <= 60.0 * KPH + 1e-9, extra


def test_gas_release_without_lead_still_restores_floor(monkeypatch):
  assert abs(_shape_floor(monkeypatch, {}, False) - 70.0 * KPH) < 1e-9  # no lead: the floor is kept as before
  assert _shape_floor(monkeypatch, {}, False, launch_active=True) > 70.0 * KPH  # launch level not capped


def test_gas_release_and_launch_behind_any_lead_are_capped_at_the_plan_target(monkeypatch):
  # 182 at 626-628 s: a far, non-closing lead (59 m) and a gas-release floor of 69 over a 55 set: the planner follows 55, so nothing above it
  got = _shape_floor(monkeypatch, {}, True, set_kph=55.0, floor_kph=69.0, normal_kph=55.0)
  assert got <= 55.0 * KPH + 1e-9
  got = _shape_floor(monkeypatch, {}, True, launch_active=True, set_kph=55.0, normal_kph=55.0)  # launch level 104 capped the same way
  assert got <= 55.0 * KPH + 1e-9
  # a plan target above the set speed is still the ceiling: the floor (70) never goes above it, and the rate limiter applies above the set
  got = _shape_floor(monkeypatch, {}, True, set_kph=55.0, floor_kph=70.0, normal_kph=58.0)
  assert got <= 58.0 * KPH + 1e-9
  assert abs(_shape_floor(monkeypatch, {}, False, set_kph=55.0, floor_kph=70.0, normal_kph=58.0) - 70.0 * KPH) < 1e-9  # no lead: unchanged


# ---- round 5: lead on its first frame, adaptive raise limiter ----
def _acq_sm(v_rel, d):
  # radarState leadOne is present but the plan's hasLead is still False (it trails radarState by a planner cycle)
  plan = _plan(24.0, has_lead=False, source="cruise", a_target=0.5)
  sm = _sm_lf(plan, _lead(d=d, v_rel=v_rel, v_lead=22.0 + v_rel))
  return sm


def test_lead_seen_in_radarstate_counts_on_its_first_frame_even_if_the_plan_has_no_lead():
  # 183 at 345.3 s: lead at 140 m closing 2 m/s; 183 at 360.99 s: lead at 89 m closing 0.9 m/s. Plan hasLead is still False on that frame.
  for d, v_rel in ((140.0, -2.0), (89.0, -0.9)):
    sm = _acq_sm(v_rel, d)
    t, lead_present, dbg = planner_target(sm, _cs_ego(22.0), 100.0, NOW)
    assert lead_present and dbg["closing_no_raise"], (d, v_rel)
    card = _card(sm)
    res = _run(card, lambda i: _cs_ego(22.0, cluster_kph=60.0), 400)  # plan target would be well above the 60 set speed
    assert all(b != INCREASE for b, _ in res), (d, v_rel)  # never raised on the first or any later closing-lead frame
    assert max(v for _, v in res) <= 60.0 + 1e-6  # icbm_v_target is in cluster units (km/h here)


def test_first_lead_frame_is_rate_limited_not_a_jump():
  # non-closing lead whose hasLead is still False: the limiter is already on, so the raise is at most one step above the set speed
  sm = _acq_sm(0.0, 40.0)
  t, lead_present, _ = planner_target(sm, _cs_ego(22.0), 100.0, NOW)
  assert lead_present
  st = _limit_state()
  got = ic_mod._limit_raise(st, 90.0 * KPH, 60.0 * KPH, True, limit=lead_present)
  assert got <= 60.0 * KPH + STEP + 1e-9


def test_no_lead_in_radarstate_and_plan_means_no_lead():
  sm = FakeSM(_plan(24.0, has_lead=False))
  assert planner_target(sm, _cs_ego(22.0), 100.0, NOW)[1] is False


def test_raise_goal_cleared_when_the_cluster_steps_down():
  st = _limit_state()
  set_ms = 80.0 * KPH
  assert ic_mod._limit_raise(st, 90.0 * KPH, set_ms, True) == set_ms + STEP
  assert st.raise_goal > 0.0
  # the dash drops (driver press) while the target is still above it: the in-flight goal is stale and is dropped, not chased
  got = ic_mod._limit_raise(st, 90.0 * KPH, 75.0 * KPH, True)
  assert st.raise_goal == 0.0  # the old goal (81) is gone; the next raise is rate limited from the new set speed, not chased
  assert got == 75.0 * KPH
  assert ic_mod._limit_raise(st, 70.0 * KPH, 75.0 * KPH, True) == 70.0 * KPH
  assert st.raise_goal == 0.0


# ---- ceiling mode: behind a lead the set speed is a ceiling above the lead, not a tracker of the plan ----
def _ceil_kph(v_lead_ms, margin_mph=3.0):
  return math.ceil((v_lead_ms + margin_mph * 0.44704) * 3.6 - 1e-6)


def _drive(sm, lead_fn, dash_kph, frames, ceiling_kph=100.0, v_ego=22.0):
  """Closed loop at 100 Hz with an ideal dash: a press moves the dash one grid step on the next frame."""
  card, dash, log = _card(sm), dash_kph, []
  for i in range(frames):
    sm.d["radarState"] = SimpleNamespace(leadOne=lead_fn(i), leadTwo=SimpleNamespace(present=False))
    cs = _cs(cluster_kph=dash, ceiling_kph=ceiling_kph)
    cs.vEgo = v_ego
    update(card, cs, _cc(), NOW)
    b = card.CI.CS.icbm_send_button
    dash += 1.0 if b == INCREASE else -1.0 if b == DECREASE else 0.0
    log.append((b, dash, card.CI.CS.icbm_v_target))
  return card, log


def test_ceiling_steady_lead_settles_then_no_presses():
  sm = _sm_lf(_lf_plan(a_target=-0.3, speed_ms=21.5), _lead(v_rel=0.0, v_lead=22.0))
  _, log = _drive(sm, lambda i: _lead(v_rel=0.0, v_lead=22.0), 80.0, 2000)
  assert _ceil_kph(22.0) - 1.0 <= log[-1][1] <= _ceil_kph(22.0)  # the raise deadband (> 1 step) leaves it one step under the ceiling at most
  assert all(b == 0 for b, _, _ in log[-1000:])  # settled: no presses in the last 10 s


def test_ceiling_lead_speeding_up_raises_one_step_per_hold():
  sm = _sm_lf(_lf_plan(a_target=-0.3, speed_ms=21.5), _lead(v_rel=0.0, v_lead=22.0))
  t_change = 1500

  def lead_fn(i):
    return _lead(v_rel=0.0, v_lead=22.0 + (3.0 / 3.6 if i >= t_change else 0.0))

  _, log = _drive(sm, lead_fn, 85.0, 1500 + 800)
  new = _ceil_kph(22.0 + 3.0 / 3.6)
  assert new == 88.0 and new - 1.0 <= log[-1][1] <= new
  ups = [i for i in range(1, len(log)) if log[i][1] > log[i - 1][1]]
  assert len(ups) == 2 and all(i >= t_change + 100 for i in ups)  # the ceiling waits CEILING_HOLD_S before it moves
  assert all(ups[k + 1] - ups[k] >= 95 for k in range(len(ups) - 1))  # then one step per raise interval, never a burst


def test_ceiling_follows_a_continuously_accelerating_lead():
  # a lead pulling away from a stop (ramping vLead): the raw ceiling changes every frame, yet the held ceiling must keep up within ~1-2 s
  sm = _sm_lf(_lf_plan(a_target=0.5, speed_ms=8.0), _lead(d=15.0, v_rel=1.0, v_lead=2.0))
  sm.d["longitudinalPlan"].speeds = [30.0] * 33

  def lead_fn(i):
    return _lead(d=15.0 + i * 0.01, v_rel=1.0, v_lead=2.0 + 0.02 * i)  # 2 m/s^2, to 22 m/s over 10 s

  card, log = _drive(sm, lead_fn, 30.0, 1000, v_ego=2.0 + 0.02 * 1000)
  v_lead_end = 2.0 + 0.02 * 1000
  assert card.icbm_state.ceiling_ms >= v_lead_end + 1.34 - 2.0 * 2.5  # lags the lead by at most ~2.5 s of its own acceleration, not stuck at the first value


def test_ceiling_does_not_chase_one_step_jitter():
  sm = _sm_lf(_lf_plan(a_target=-0.3, speed_ms=21.5), _lead(v_rel=0.0, v_lead=22.0))

  def lead_fn(i):  # flips the raw ceiling by a step every 0.4 s
    return _lead(v_rel=0.0, v_lead=22.0 + (0.4 if (i // 40) % 2 else 0.0))

  _, log = _drive(sm, lead_fn, 85.0, 2000)
  assert all(b == 0 for b, _, _ in log[300:])


def test_ceiling_plan_stop_drops_immediately():
  plan = _lf_plan(a_target=-2.0, speed_ms=8.0)  # plan minimum far under vLead - 2 mph: a stop or a curve, not the lead
  sm = _sm_lf(plan, _lead(v_rel=0.0, v_lead=22.0))
  card, log = _drive(sm, lambda i: _lead(v_rel=0.0, v_lead=22.0), 85.0, 30)
  assert DECREASE in [b for b, _, _ in log[:10]] and log[-1][2] < 85.0  # icbm_v_target is in kph
  assert card.icbm_state.dbg_ceiling_ms > log[-1][2] * KPH  # the plan drop, not the ceiling, set this target


def test_ceiling_holds_win_never_raise():
  for lead_fn, v_ego in ((lambda i: _lead(d=60.0, v_rel=-3.0, v_lead=19.0), 22.0),  # closing
                         (lambda i: _lead(d=20.0, v_rel=0.0, v_lead=22.0), 22.0)):  # 0.9 s gap
    sm = _sm_lf(_lf_plan(a_target=-0.3, speed_ms=21.5), lead_fn(0))
    _, log = _drive(sm, lead_fn, 70.0, 600, v_ego=v_ego)
    assert all(b != INCREASE for b, _, _ in log)


def test_ceiling_clamped_to_driver_max_and_planner_cap():
  sm = _sm_lf(_lf_plan(a_target=0.2, speed_ms=29.0), _lead(d=80.0, v_rel=8.0, v_lead=30.0))
  _, log = _drive(sm, lambda i: _lead(d=80.0, v_rel=8.0, v_lead=30.0), 80.0, 1500, ceiling_kph=100.0)
  assert log[-1][1] <= 90.0  # planner cap 25 m/s = 90 kph, under the 100 driver max
  sm.d["starpilotLongitudinalPlan"] = SimpleNamespace(plannerCruiseSpeed=40.0, plannerCruiseSpeedValid=True)
  _, log = _drive(sm, lambda i: _lead(d=80.0, v_rel=8.0, v_lead=30.0), 80.0, 1500, ceiling_kph=95.0)
  assert log[-1][1] <= 95.0


def test_ceiling_mode_leaves_the_no_lead_path_unchanged(monkeypatch):
  def trace():
    sm = FakeSM(_plan(26.0))
    return _drive(sm, lambda i: SimpleNamespace(present=False), 80.0, 600, ceiling_kph=100.0)[1]
  on = trace()
  monkeypatch.setattr(ic_mod, "CEILING_MODE", False)
  assert on == trace()


def test_ceiling_blocks_raises_at_vrel_minus_0p4_but_r5_path_does_not(monkeypatch):
  def lead_fn(i):
    return _lead(d=70.0, v_rel=-0.4, v_lead=21.6)  # gap 3.2 s, closing slower than r5's -0.5 hold

  sm = _sm_lf(_lf_plan(a_target=-0.3, speed_ms=21.5), lead_fn(0))
  _, log = _drive(sm, lead_fn, 70.0, 600)
  assert all(b != INCREASE for b, _, _ in log)
  monkeypatch.setattr(ic_mod, "CEILING_MODE", False)  # r5 behavior: the -0.5 hold does not apply at -0.4
  assert ic_mod.CEILING_CLOSING_NO_RAISE_VREL_MS > ic_mod.CLOSING_NO_RAISE_VREL_MS
