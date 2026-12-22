"""LEAD_STAB_XCP_HYST exit thresholds must not hold a locked XCP target that is >5 m farther than the camera point."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.car.honda import radar as R


def _t(xd):
  return {"stage": "measured", "lat_valid": True, "lat_updated_ns": 1, "kin_age_ms": 50.0, "flags": 0, "age": 20,
          "dRel_m": xd, "yRel_m": 0.2, "vRel_mps": 0.0, "slot": 3, "rtid": 7}


def _pt(pd):
  return SimpleNamespace(dRel=pd, yRel=0.2, vRel=0.0, trackId=1)


@pytest.fixture
def hyst(monkeypatch):
  monkeypatch.setattr(R, "LEAD_STAB_XCP_HYST", True)


def test_locked_far_xcp_released_when_camera_nearer(hyst):
  # B route t=1313: XCP 76.6 m, camera bank 64 m. Old exit band (0.18*64=11.5 m) held the far XCP.
  ok, _ = R._xcp_target_qualifies(_t(76.6), _pt(64.0), 20.0, locked_slot_key=(3, 7))
  assert not ok


def test_locked_nearer_xcp_keeps_hysteresis(hyst):
  # XCP nearer than camera: exit band still applies (entry band 5.1 m would reject dd=6 m).
  ok, _ = R._xcp_target_qualifies(_t(58.0), _pt(64.0), 20.0, locked_slot_key=(3, 7))
  assert ok
  ok_unlocked, _ = R._xcp_target_qualifies(_t(58.0), _pt(64.0), 20.0, locked_slot_key=None)
  assert not ok_unlocked


# --- persistence (0.3 s) and vision release -------------------------------------------------------------------------------------------------

def _frames(tr, cond_seq, dt_ns=50_000_000, t0=1_000_000_000):
  return [R._xcp_release_persist(tr, c, t0 + i * dt_ns) for i, c in enumerate(cond_seq)]


def test_single_frame_does_not_release():
  tr = SimpleNamespace(xcp_rel_since_ns=0)
  assert not any(_frames(tr, [True, False, False, False, False, False, False, False]))


def test_sustained_release_after_0p3s():
  tr = SimpleNamespace(xcp_rel_since_ns=0)
  out = _frames(tr, [True] * 9)  # 50 ms frames: 0.3 s elapsed at index 6
  assert out[:6] == [False] * 6 and out[6] and out[8]


def test_interrupted_release_restarts_timer():
  tr = SimpleNamespace(xcp_rel_since_ns=0)
  out = _frames(tr, [True] * 5 + [False] + [True] * 5)
  assert not any(out)


def test_persistence_negative_control(monkeypatch):
  # with persistence disabled (0 s) the single >5 m frame releases immediately: the persistence tests above are not vacuous
  monkeypatch.setattr(R, "LEAD_STAB_XCP_HYST_NEAR_RELEASE_S", 0.0)
  tr = SimpleNamespace(xcp_rel_since_ns=0)
  assert _frames(tr, [True, False])[0]


def test_vision_nearer_releases_without_camera_point():
  # route A t=417-424: XCP 62 m held, camera point agrees with XCP (no nearer point), vision lead 50 m
  assert R._xcp_near_release_cond(62.0, 61.0, [50.0])


def test_camera_point_outlier_with_vision_agreeing_with_xcp_holds():
  # route B t=1607.76: bank point 43.9, XCP 52.7, vision 55.7-1.52: vision corroborates XCP, the bank point is the outlier
  assert not R._xcp_near_release_cond(52.7, 43.9, [55.7 - 1.52])


def test_camera_point_nearer_with_no_vision_releases():
  # route B t=1313: XCP 76.6, camera 64, no corroborating vision
  assert R._xcp_near_release_cond(76.6, 64.0, [])
  assert R._xcp_near_release_cond(76.6, 64.0, [64.5])


def test_one_metre_difference_stays_locked(hyst):
  assert not R._xcp_near_release_cond(52.7, 51.8, [51.0])
  ok, _ = R._xcp_target_qualifies(_t(52.7), _pt(51.8), 20.0, locked_slot_key=(3, 7), hyst_release=False)
  assert ok


def test_caller_release_flag_overrides_geometry(hyst):
  # hyst_release=True drops the exit band even when the camera point is only 6 m away (entry band 5.1 m rejects dd=6)
  ok, _ = R._xcp_target_qualifies(_t(58.0), _pt(64.0), 20.0, locked_slot_key=(3, 7), hyst_release=True)
  assert not ok
  ok, _ = R._xcp_target_qualifies(_t(58.0), _pt(64.0), 20.0, locked_slot_key=(3, 7), hyst_release=False)
  assert ok
