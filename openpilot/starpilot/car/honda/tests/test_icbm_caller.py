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
