"""EB1: a released XCP target is refused re-entry while the near-release condition holds. Replay-only flag, default off; static tests, not road tested.

Shape: route A t=417-424. A locked XCP target is released (vision lead >5 m nearer than XCP) but the camera-list point sits within the normal entry band
of the XCP range, so the next frame re-qualifies and the farther XCP range keeps publishing."""
from collections import deque
from types import SimpleNamespace

from opendbc.car.honda.bosch_a_radar import BOSCH_A_FREQ_HZ
from openpilot.starpilot.car.honda import radar as R
from openpilot.starpilot.car.honda.radar import BoschALeadPolicy

T0 = 10_000_000_000
DT = 50_000_000
PD, XD = 40.0, 44.0  # camera-list point / XCP range: dd 4 m, inside the 0.12*pd entry band (4.8 m)


class _KP:
  def __init__(self, dt):
    from openpilot.selfdrive.controls.radard import KalmanParams
    kp = KalmanParams(dt)
    self.A, self.C, self.K = kp.A, kp.C, kp.K


def _target(xd, ts):
  return {"slot": 33, "rtid": 403, "age": 40, "stage": "measured", "ghost": False, "flags": 0xE0C0, "dRel_m": xd, "yRel_m": 0.2,
          "vRel_mps": -1.0, "ax_mps2": 0.0, "kin_age_ms": 20.0, "kin_updated_ns": ts, "lat_valid": True, "trust_accel": True}


class Rig:
  def __init__(self):
    self.pol = BoschALeadPolicy(xcp_assist=True, xcp_path=None)
    self.rad = SimpleNamespace(ready=True, v_ego=20.0, v_ego_hist=deque([20.0], maxlen=4), tracks={}, kalman_params=_KP(1.0 / BOSCH_A_FREQ_HZ))
    self.n = 0

  def step(self, vision_d=None, xd=XD, pd=PD):
    self.n += 1
    ts = T0 + self.n * DT
    t = _target(xd, ts)
    self.pol.set_xcp_snapshot({"mono_ns": ts, "tracks_by_op_id": {"22": t}, "targets": [t]})
    leads = [] if vision_d is None else [SimpleNamespace(x=[vision_d + R.RADAR_TO_CAMERA], prob=0.99)]
    leads += [SimpleNamespace(x=[300.0], prob=0.0)] * (2 - len(leads))
    sm = type("SM", (dict,), {})({"carState": SimpleNamespace(aEgo=0.0, standstill=False), "modelV2": SimpleNamespace(leadsV3=leads)})
    sm.recv_frame, sm.logMonoTime = {"radarTracks": self.n}, {"radarTracks": ts, "modelV2": ts}
    pt = SimpleNamespace(trackId=22, dRel=pd, yRel=0.2, vRel=-1.0, deprecated=SimpleNamespace(measured=True))
    self.pol.update_tracks(sm, SimpleNamespace(points=[pt]), self.rad)
    return self.rad.tracks[22]


def _run_release(monkeypatch, eb1):
  monkeypatch.setattr(R, "LEAD_STAB_XCP_HYST", True)
  monkeypatch.setattr(R, "LEAD_STAB_XCP_RELEASED_NO_REENTRY", eb1)
  rig = Rig()
  for _ in range(10):
    tr = rig.step()
  assert tr.xcp_active  # locked on the XCP target
  active = []
  for _ in range(14):  # vision lead 10 m nearer than XCP, 0.7 s
    active.append(rig.step(vision_d=34.0).xcp_active)
  return rig, active


def test_eb1_released_target_is_refused_reentry(monkeypatch):
  rig, active = _run_release(monkeypatch, True)
  assert active[-1] is False and not any(active[7:])  # released after 0.3 s persistence and stays out
  assert rig.rad.tracks[22].xcp_released_key == (33, 403)
  # condition clears (vision agrees with XCP again): the mark clears and the target may re-enter via the normal band
  tr = rig.step(vision_d=None)
  assert rig.rad.tracks[22].xcp_released_key is None
  assert tr.xcp_active


def test_eb1_flag_off_reenters_as_before(monkeypatch):
  rig, active = _run_release(monkeypatch, False)
  assert all(active)  # the bug: the release has no effect, XCP range keeps publishing
  assert rig.rad.tracks[22].xcp_released_key is None
