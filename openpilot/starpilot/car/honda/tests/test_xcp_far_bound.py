"""XCP_FAR_BOUND: an XCP range well beyond a confident camera lead is bounded, never deleted. Static unit tests only, not road tested."""
import random
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams
import openpilot.starpilot.car.honda.radar as radar_mod
from openpilot.starpilot.car.honda.radar import RADAR_TO_CAMERA, XCP_RANGE_BLEND_FRAMES, Track, XcpRangeAuthority

V_EGO = 8.0
NO_LEAD = {'present': False}
KALMAN_PARAMS = KalmanParams(DT_MDL)


def lead(d, tid=7, y=0.1):
  return {'present': True, 'radar': True, 'radarTrackId': tid, 'dRel': d, 'yRel': y, 'vRel': -3.0, 'vLead': V_EGO - 3.0,
          'vLeadK': V_EGO - 3.0, 'aLeadK': -0.5, 'aLeadTau': 0.4, 'modelProb': 1.0, 'deprecated': {'fcw': False}}


def model(d, prob=1.0, y=0.1):
  m = SimpleNamespace(prob=prob, x=[d + RADAR_TO_CAMERA], y=[-y], v=[V_EGO - 3.0], a=[0.0])
  return [m, SimpleNamespace(prob=0.0, x=[0.0], y=[0.0], v=[0.0], a=[0.0])]


def track(xcp_d, bank_d, *, tid=7, hold=False):
  t = Track(tid, V_EGO - 3.0, KALMAN_PARAMS)
  t.update(xcp_d, 0.1, -3.0, V_EGO - 3.0, True, True, hist_d_rel=bank_d)
  t.xcp_active = not hold
  t.xcp_hold_age = 0.05 if hold else -1.0
  return t


def settle(xcp_d, vision, trk, xr=None):
  xr = xr or XcpRangeAuthority()
  for _ in range(XCP_RANGE_BLEND_FRAMES + 3):
    out = xr.apply([lead(xcp_d, tid=trk.identifier), dict(NO_LEAD)], {trk.identifier: trk}, None, V_EGO, vision, V_EGO)
  return xr, out[0]


@pytest.mark.parametrize('hold', [False, True])
def test_van_step_is_bounded_and_the_lead_stays(hold):
  xr, out = settle(20.6, model(15.5), track(20.6, 12.7, hold=hold))  # 000001db t=1005.5
  assert xr.far_bound[0]
  assert out['present'] and out['radar'] and out['radarTrackId'] == 7
  assert out['dRel'] == pytest.approx(15.5)  # the farther of the two cameras, not the nearest reading
  assert out['vRel'] == -3.0  # only the range changes


@pytest.mark.parametrize('xcp_d,vision,bank', [
  (17.0, model(15.5), 12.7),             # inside the margin
  (12.0, model(15.5), 12.7),             # XCP nearer: never pushed farther
  (20.6, model(15.5, prob=0.8), 12.7),   # vision not sure
  (20.6, model(15.5, y=1.6), 12.7),      # vision looks at something else
  (45.0, model(35.0), 34.0),             # beyond the range the camera is trusted at
])
def test_unchanged_without_clear_disagreement(xcp_d, vision, bank):
  xr, out = settle(xcp_d, vision, track(xcp_d, bank))
  assert not xr.far_bound[0]
  assert out['dRel'] == pytest.approx(xcp_d)


def test_without_a_list_point_vision_alone_bounds():
  native = radar_mod._lead_policy.XCP_NATIVE_TRACK_ID_BASE + 3
  assert settle(20.6, model(15.5), track(20.6, 20.6, tid=native))[1]['dRel'] == pytest.approx(15.5)


def test_a_list_point_that_agrees_with_xcp_wins():
  assert settle(20.6, model(15.5), track(20.6, 20.0))[1]['dRel'] == pytest.approx(20.0)  # the farther camera: hardly any change


def test_losing_the_list_point_does_not_step():
  xr, out = settle(20.6, model(13.0), track(20.6, 17.2))
  assert out['dRel'] == pytest.approx(17.2)
  native = radar_mod._lead_policy.XCP_NATIVE_TRACK_ID_BASE + 3
  trk, seen = track(20.6, 20.6, tid=native), [17.2]
  for _ in range(XCP_RANGE_BLEND_FRAMES + 3):
    seen.append(xr.apply([lead(20.6, tid=native), dict(NO_LEAD)], {native: trk}, None, V_EGO, model(13.0), V_EGO)[0]['dRel'])
  assert seen[-1] == pytest.approx(13.0)
  assert min(b - a for a, b in zip(seen, seen[1:], strict=False)) > -0.6


def test_hysteresis_holds_to_half_the_margin():
  trk = track(20.6, 12.7)
  xr, _ = settle(20.6, model(15.5), trk)
  xr, _ = settle(17.5, model(15.5), trk, xr)  # 2.0 m: under the 3 m entry, over the 1.5 m exit
  assert xr.far_bound[0]
  xr, _ = settle(16.5, model(15.5), trk, xr)
  assert not xr.far_bound[0]


def test_flag_off_is_the_prior_behaviour(monkeypatch):
  monkeypatch.setattr(radar_mod, 'XCP_FAR_BOUND', False)
  assert settle(20.6, model(15.5), track(20.6, 12.7))[1]['dRel'] == pytest.approx(20.6)


def test_never_farther_than_without_any_bound():
  rnd = random.Random(3)
  full, plain = XcpRangeAuthority(), XcpRangeAuthority()
  for k in range(3000):
    d = 8.0 + rnd.uniform(-1, 12) if k % 50 < 35 else 32.0
    bank, vis = d - rnd.uniform(-2, 8), model(max(d - rnd.uniform(-2, 8), 0.5), prob=rnd.choice([1.0, 1.0, 0.5]))
    out = []
    for xr, on in ((full, True), (plain, False)):
      with pytest.MonkeyPatch.context() as mp:
        mp.setattr(radar_mod, 'XCP_FAR_BOUND', on)
        mp.setattr(radar_mod, 'XCP_LOWSPEED_NEARER', on)
        out.append(xr.apply([lead(d), dict(NO_LEAD)], {7: track(d, bank)}, None, V_EGO, vis, V_EGO)[0])
    assert out[0]['present'] and out[0]['dRel'] <= out[1]['dRel'] + 1e-9


def test_handover_to_the_low_speed_guard_blends_and_is_never_farther_than_the_guard_alone(monkeypatch):
  # 000001db 8909.48: the bound sat on the list point (17.2), then the lead slowed under XCP_LOWSPEED_VLEAD with vision at 13.1
  def run(far_bound):
    monkeypatch.setattr(radar_mod, 'XCP_FAR_BOUND', far_bound)
    xr, out = settle(20.0, model(13.1), track(20.0, 17.2))
    slow, seen = model(13.1), [out['dRel']]
    slow[0].v = [0.1]
    for _ in range(XCP_RANGE_BLEND_FRAMES + 2):
      seen.append(xr.apply([lead(20.0), dict(NO_LEAD)], {7: track(20.0, 17.2)}, None, V_EGO, slow, V_EGO)[0]['dRel'])
    return seen
  bound, guard_only = run(True), run(False)
  assert bound[0] == pytest.approx(17.2) and bound[-1] == pytest.approx(13.1)
  assert min(b - a for a, b in zip(bound, bound[1:], strict=False)) > -0.6
  assert all(b <= g + 1e-9 for b, g in zip(bound, guard_only, strict=True))


def test_a_settled_low_speed_guard_is_not_restarted_by_the_bound():
  # 000001db 7659.23: vision steps 1.6 m nearer while the guard holds; published at once, as before the bound existed
  slow = model(20.4)
  slow[0].v = [0.1]
  xr, out = settle(26.0, slow, track(26.0, 20.4))
  assert out['dRel'] == pytest.approx(20.4)
  slow = model(18.8)
  slow[0].v = [0.1]
  assert xr.apply([lead(26.0), dict(NO_LEAD)], {7: track(26.0, 20.4)}, None, V_EGO, slow, V_EGO)[0]['dRel'] == pytest.approx(18.8)
