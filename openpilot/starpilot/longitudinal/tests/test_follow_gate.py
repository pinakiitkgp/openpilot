"""Follow Distance From Planner (StockFollowMpcWins): follow_gate.FollowGate. Pure python; no MPC or acados. The messages are real
cereal readers built like the Set Speed Assist tests build theirs."""
import math
from pathlib import Path

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.starpilot.car.honda.radar_camera_witness import RADAR_TO_CAMERA
from openpilot.starpilot.longitudinal import follow_gate as fg
from openpilot.starpilot.longitudinal.follow_gate import FollowGate, saved_on
from openpilot.starpilot.longitudinal.set_speed_assist.controller import T_IDXS

DT = 0.05
V = 20.0
TRACK = 7
D_REL = 40.0
MPC = 0.4  # lead MPC candidate
E2E = 0.0  # the e2e candidate (and the model's own accel)
CRUISE = 0.9


class DirParams:
  """What read_saved needs: a params store as files in a directory."""

  def __init__(self, root, value=b"1"):
    self.root = Path(root)
    self.reads = 0
    if value is not None:
      self.set(value)

  def set(self, value):
    (self.root / fg.PARAM).write_bytes(value)

  def get_param_path(self, key):
    self.reads += 1
    return str(self.root / key)


def make_sm(v_ego=V, *, lead=True, radar=True, model_prob=0.9, model_d=D_REL, a_lead=0.0, v_rel=0.0, plan_drop=0.0,
            yaw_rate=0.0, curvature=0.0, should_stop=False, hard_brake=False, blinker=False, lane_change=False,
            stock_fcw=False, gas=False, brake=False, vel=None, leads_v3=True):
  cs = messaging.new_message('carState')
  cs.carState.vEgo = v_ego
  cs.carState.leftBlinker = blinker
  cs.carState.stockFcw = stock_fcw
  cs.carState.gasPressed = gas
  cs.carState.brakePressed = brake
  md = messaging.new_message('modelV2')
  plan = v_ego - plan_drop * np.minimum(T_IDXS, 10.0) / 10.0 if vel is None else vel
  md.modelV2.velocity.x = np.asarray(plan, dtype=float).tolist()
  md.modelV2.orientationRate.z = np.broadcast_to(np.asarray(yaw_rate, dtype=float), T_IDXS.shape).tolist()
  md.modelV2.action.shouldStop = should_stop
  md.modelV2.meta.hardBrakePredicted = hard_brake
  md.modelV2.meta.laneChangeState = log.LaneChangeState.laneChangeStarting if lane_change else log.LaneChangeState.off
  if leads_v3:
    leads = md.modelV2.init('leadsV3', 1)
    leads[0].prob = model_prob
    leads[0].x = [model_d + RADAR_TO_CAMERA]
  rs = messaging.new_message('radarState')
  if lead:
    rs.radarState.leadOne.present = True
    rs.radarState.leadOne.radar = radar
    rs.radarState.leadOne.radarTrackId = TRACK
    rs.radarState.leadOne.dRel = D_REL
    rs.radarState.leadOne.vRel = v_rel
    rs.radarState.leadOne.aLeadK = a_lead
  cc = messaging.new_message('controlsState')
  cc.controlsState.curvature = curvature
  return {'carState': cs.carState.as_reader(), 'modelV2': md.modelV2.as_reader(), 'radarState': rs.radarState.as_reader(),
          'controlsState': cc.controlsState.as_reader()}


def gate(tmp_path, value=b"1"):
  return FollowGate(DirParams(tmp_path, value), dt=DT)


def step(g, sm, *, a_model=E2E, a_e2e=E2E, a_mpc=MPC, a_cruise=CRUISE, reset_state=False, fcw=False):
  return g.update(sm, a_model=a_model, a_e2e=a_e2e, a_mpc=a_mpc, a_cruise=a_cruise, reset_state=reset_state, fcw=fcw)


def settle(g, sm, n=300, **kwargs):
  out = None
  for _ in range(n):
    out = step(g, sm, **kwargs)
  return out


# ---- the setting -------------------------------------------------------------------------------------------------------------

def test_param_key_and_saved_on(tmp_path):
  assert fg.PARAM == "StockFollowMpcWins"
  assert saved_on(DirParams(tmp_path, b"1"))
  for raw in (b"0", b"", b"true", b"2", b"11", b"1\n", b"x" * 100):
    assert not saved_on(DirParams(tmp_path, raw)), raw
  assert not saved_on(DirParams(tmp_path, None))  # unset
  assert not saved_on(None) and not saved_on(object())  # no store / no such API


def test_closed_when_off_unset_unreadable_or_unknown(tmp_path, monkeypatch):
  sm = make_sm()
  assert step(gate(tmp_path), sm) is not None  # the same frame is open when on
  assert step(gate(tmp_path, b"0"), sm) is None
  (tmp_path / fg.PARAM).unlink()
  assert step(FollowGate(DirParams(tmp_path, None), dt=DT), sm) is None  # unset
  (tmp_path / fg.PARAM).mkdir()  # unreadable: not a regular file
  assert step(FollowGate(DirParams(tmp_path, None), dt=DT), sm) is None

  class Broken:  # an unknown key / broken params library
    def get_param_path(self, key):
      raise KeyError(key)
  assert step(FollowGate(Broken(), dt=DT), sm) is None

  def no_params():
    raise OSError("no params")
  monkeypatch.setattr(fg, "_default_params", no_params)
  assert step(FollowGate(None, dt=DT), sm) is None


def test_setting_is_read_at_most_once_a_second_and_applies_live(tmp_path):
  params = DirParams(tmp_path, b"1")
  g = FollowGate(params, dt=DT)
  sm = make_sm()
  for _ in range(10):
    assert step(g, sm) is not None
  assert params.reads == 1
  params.set(b"0")
  for _ in range(10):  # the rest of the second that read "on"
    assert step(g, sm) is not None
  assert params.reads == 1
  assert step(g, sm) is None  # the next read, one second after the first
  assert params.reads == 2
  params.set(b"1")
  for _ in range(19):
    assert step(g, sm) is None
  assert step(g, sm) is not None and params.reads == 3


# ---- the gate conditions, each alone ------------------------------------------------------------------------------------------

CLOSING_CASES = {
  'engaged': {"kw": {"reset_state": True}},
  'speed_7p9': {"sm": {"v_ego": 7.9, "plan_drop": 0.0}},
  'no_lead': {"sm": {"lead": False}},
  'lead_vision_only': {"sm": {"radar": False}},
  'lead_model_low_prob': {"sm": {"model_prob": 0.49}},
  'lead_model_range_disagrees': {"sm": {"model_d": D_REL + 4.5}},
  'lead_no_leads_v3': {"sm": {"leads_v3": False}},
  'cruise_binds': {"kw": {"a_cruise": MPC}},
  'cruise_lower': {"kw": {"a_cruise": MPC - 0.1}},
  'should_stop': {"sm": {"should_stop": True}},
  'hard_brake_predicted': {"sm": {"hard_brake": True}},
  'plan_sheds_2mps': {"sm": {"plan_drop": 2.0}},
  'curve_ahead': {"sm": {"yaw_rate": 0.7 / V}},
  'measured_curve': {"sm": {"curvature": 0.65 / V ** 2}},
  'blinker': {"sm": {"blinker": True}},
  'lane_change': {"sm": {"lane_change": True}},
  'fcw': {"kw": {"fcw": True}},
  'stock_fcw': {"sm": {"stock_fcw": True}},
  'gas': {"sm": {"gas": True}},
  'brake': {"sm": {"brake": True}},
  'lead_braking': {"sm": {"a_lead": -0.6}},
  'closing_fast': {"sm": {"v_rel": -1.1}},
  'model_braking': {"kw": {"a_model": -0.31, "a_e2e": -0.31}},
  'nan_input': {"kw": {"a_mpc": math.nan}},
  'nan_e2e': {"kw": {"a_e2e": math.nan}},
}


@pytest.mark.parametrize('name', sorted(CLOSING_CASES))
def test_each_condition_closes_the_gate_alone(tmp_path, name):
  case = CLOSING_CASES[name]
  assert step(gate(tmp_path), make_sm()) is not None  # the base frame is open
  g = gate(tmp_path)
  assert settle(g, make_sm(), n=30) is not None  # and it is open before the condition arrives
  assert step(g, make_sm(**case.get('sm', {})), **case.get('kw', {})) is None
  assert g.candidate is None and not g.is_open


@pytest.mark.parametrize('name,sm,kw', [
  ('speed_8', {"v_ego": 8.0}, {}),
  ('lead_a_-0.5', {"a_lead": -0.5}, {}),
  ('vrel_-1', {"v_rel": -1.0}, {}),
  ('model_-0.3', {}, {"a_model": -0.3, "a_e2e": -0.3}),
  ('plan_1.9', {"plan_drop": 1.9}, {}),
  ('lat_0.55', {"curvature": 0.55 / V ** 2}, {}),
  ('model_range_within_10pct', {"model_d": D_REL + 3.9}, {}),
])
def test_boundaries_are_open(tmp_path, name, sm, kw):
  assert step(gate(tmp_path), make_sm(**sm), **kw) is not None


def test_missing_services_close(tmp_path):
  sm = make_sm()
  for key in ('controlsState', 'modelV2', 'carState', 'radarState'):
    assert step(gate(tmp_path), {k: v for k, v in sm.items() if k != key}) is None, key
  short = make_sm(vel=np.full(len(T_IDXS) - 1, V))
  assert step(gate(tmp_path), short) is None
  assert step(gate(tmp_path), make_sm(vel=np.full(len(T_IDXS), math.nan))) is None


# ---- the floor ----------------------------------------------------------------------------------------------------------------

def test_open_gate_lifts_e2e_to_the_lead_mpc_at_the_rise_jerk(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  cands = []
  for _ in range(400):
    floor = step(g, sm, a_mpc=1.0, a_cruise=1.5)
    assert floor is not None
    cands.append(max(E2E, floor))  # what the planner puts in its min()
  assert cands[0] == pytest.approx(fg.RISE_JERK * DT)  # the first frame starts at e2e
  assert max(np.diff(cands)) <= fg.RISE_JERK * DT + 1e-9
  assert max(np.diff(cands)) > 0.99 * fg.RISE_JERK * DT  # and it does rise at that rate
  assert cands[-1] == pytest.approx(1.0)  # up to the lead MPC, no further
  assert max(cands) <= 1.0 + 1e-12
  assert fg.RISE_JERK <= 0.2


def test_floor_never_exceeds_the_lead_mpc_even_when_it_moves(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  rng = np.random.default_rng(1)
  for _ in range(600):
    mpc = float(rng.uniform(-0.2, 1.0))
    floor = step(g, sm, a_mpc=mpc, a_cruise=mpc + 0.3)
    assert floor is None or floor <= mpc + 1e-12


def test_floor_drops_at_once_when_the_lead_mpc_target_drops(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  settle(g, sm, n=300, a_mpc=0.8, a_cruise=1.2)
  assert step(g, sm, a_mpc=0.8, a_cruise=1.2) == pytest.approx(0.8)
  assert step(g, sm, a_mpc=0.1, a_cruise=1.2) == pytest.approx(0.1)  # the very next frame
  assert step(g, sm, a_mpc=-0.2, a_cruise=1.2) == pytest.approx(-0.2)


def test_closing_drops_the_floor_at_once_and_a_reopen_starts_from_e2e(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  settle(g, sm, n=300, a_mpc=0.8, a_cruise=1.2)
  assert step(g, make_sm(a_lead=-0.6), a_mpc=0.8, a_cruise=1.2) is None  # no floor: e2e exactly as stock, that frame
  floor = step(g, sm, a_mpc=0.8, a_cruise=1.2)  # reopened: one rise step above e2e, not where it was
  assert floor == pytest.approx(E2E + fg.RISE_JERK * DT)


def test_reset_state_resets_and_disabling_closes(tmp_path):
  params = DirParams(tmp_path, b"1")
  g = FollowGate(params, dt=DT)
  sm = make_sm()
  settle(g, sm, n=100, a_mpc=0.8, a_cruise=1.2)
  assert step(g, sm, a_mpc=0.8, a_cruise=1.2, reset_state=True) is None
  assert g.candidate is None
  assert step(g, sm, a_mpc=0.8, a_cruise=1.2) == pytest.approx(E2E + fg.RISE_JERK * DT)
  g.reset()
  assert g.candidate is None and not g.is_open


def test_model_rise_is_never_held_back_and_e2e_is_never_lowered(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  rng = np.random.default_rng(2)
  e2e = 0.0
  prev_cand = None
  for _ in range(800):
    e2e = float(np.clip(e2e + rng.normal(0, 0.05), -0.25, 1.4))
    mpc = float(rng.uniform(-0.1, 1.0))
    cruise = mpc + float(rng.uniform(-0.1, 0.5))
    floor = step(g, sm, a_model=e2e, a_e2e=e2e, a_mpc=mpc, a_cruise=cruise)
    cand = e2e if floor is None else max(e2e, floor)  # the planner's line
    assert cand >= e2e  # never lowered
    # the planner's min() with the gate can never exceed what it gave without it
    assert min(mpc, cruise, cand) <= min(mpc, cruise)
    assert min(mpc, cruise, cand) == min(mpc, cruise, e2e) or min(mpc, cruise, e2e) < min(mpc, cruise)
    if floor is not None and prev_cand is not None:
      assert cand - prev_cand <= fg.RISE_JERK * DT + max(0.0, e2e - prev_cand) + 1e-9  # rises on the jerk, or with the model itself
    prev_cand = None if floor is None else cand


def test_open_gate_leaves_the_min_unchanged_or_raises_it_only_up_to_the_lead_mpc(tmp_path):
  g = gate(tmp_path)
  sm = make_sm()
  e2e, mpc, cruise = -0.1, 0.5, 1.0
  stock = min(mpc, cruise, e2e)
  outs = []
  for _ in range(200):
    floor = step(g, sm, a_model=e2e, a_e2e=e2e, a_mpc=mpc, a_cruise=cruise)
    outs.append(min(mpc, cruise, max(e2e, floor)))
  assert outs[0] > stock and outs[-1] == pytest.approx(min(mpc, cruise))
  assert all(b >= a for a, b in zip(outs, outs[1:], strict=False))


def test_planner_without_params_reads_nothing_saved():
  assert step(FollowGate(None, dt=DT), make_sm()) is None  # conftest: _default_params has nothing saved


def test_stock_planner_only_raises_the_e2e_candidate_before_the_min():
  source = (Path(__file__).parents[1] / 'upstream' / 'planner.py').read_text()
  line = "output_a_target_e2e = max(output_a_target_e2e, follow_floor)"
  assert source.count("self.follow_gate.update(") == 1 and source.count(line) == 1
  assert source.index("self.follow_gate.update(") < source.index(line) < source.index("min(candidates, key=")
  assert source.index("(lead_a, self.mpc.source, output_should_stop_mpc)") < source.index("self.follow_gate.update(")  # a_mpc is lead_a
