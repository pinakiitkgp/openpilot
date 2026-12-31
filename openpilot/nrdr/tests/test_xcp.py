"""Synthetic, local telemetry only. No vehicle connection or diagnostic sender."""
import time

import numpy as np
import pytest

from opendbc.car.honda import pbm_long
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.values import CAR
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.nrdr.features.radar import xcp, xcp_policy, xcp_tracks
from openpilot.nrdr.features.radar.radar_camera_witness import RADAR_TO_CAMERA
from openpilot.nrdr.tests.radar_replay import ReplaySubMaster
from openpilot.nrdr.tests.test_pbm_advanced import messages
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner
from openpilot.selfdrive.controls.radard import RadarD


def configured(params, mode=Mode.STAGING, radar=True, long=True):
  ci = interface(long=long)
  params.put("PbmLongMode", int(mode), block=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": int(mode), "PbmRadar": radar})
  return ci


def enabled(params, mode=Mode.STAGING, anchor=False):
  key = xcp.KEYS[mode]
  for name, value in ((key, True), (key+"AnchorOnly", anchor), (key+"Points", True)):
    params.put_bool(name, value, block=True)
  ci = configured(params, mode)
  return RadarD(ci.CP.as_reader(), ci.CP_SP, ci.CP.radarDelay, params=params)


class Feed(ReplaySubMaster):
  def __init__(self):
    super().__init__(['modelV2', 'carState', 'radarTracks', 'xcpRadar'])
    self.valid = dict.fromkeys(self.data, True)
    self.now = 5_000_000_000

  def step(self, *radars, track=True, send=True, model_prob=.98, d=31., v=-2., mutate=None, can_valid=True, fault=False,
           camera_d=30., camera_y=.2, camera_v=-1., model_x=32.):
    self.now += 50_000_000
    events = [messaging.new_message(service) for service in self.data if service != 'xcpRadar' or send]
    for event in events:
      event.logMonoTime = self.now
    cs = events[1].carState
    cs.canValid, cs.vEgo = can_valid, 16.
    events[2].radarTracks.errors.radarFault = fault
    model = events[0].modelV2
    model.velocity.x = [16.] * 33
    model.position.x = [float(i * 4) for i in range(33)]
    model.position.y = [0.] * 33
    for i, lead in enumerate(model.init('leadsV3', 2)):
      lead.prob = model_prob if not i else 0.
      lead.x, lead.y = [model_x] * 6, [-.2] * 6
      lead.xStd, lead.yStd, lead.vStd = [2.] * 6, [.5] * 6, [1.] * 6
      lead.v, lead.a = [14.] * 6, [0.] * 6
    if track:
      point = events[2].radarTracks.init("points", 1)[0]
      point.trackId, point.dRel, point.yRel, point.vRel = 22, camera_d, camera_y, camera_v
      point.deprecated.measured = True
    if send:
      msg = events[3].xcpRadar
      msg.monoNs, msg.vEgo = self.now, 16.
      slot = msg.init("targets", 1)[0]
      slot.slot, slot.radarTrackId, slot.opTrackId, slot.age = 5, 10, 22 if track else -1, 20
      slot.measured, slot.stage, slot.flags = True, "measured", 0xe000
      slot.dRelM, slot.vRelMps, slot.yRelM = d, v, .2
      slot.kinUpdatedNs = slot.kinChangedNs = slot.latUpdatedNs = self.now
      if mutate:
        mutate(msg, slot)
    self.update_msgs(self.now * 1e-9, [e.as_reader() for e in events])
    for rd in radars:
      rd.update(self, self['radarTracks'])
    return radars[0].radar_state


@pytest.mark.parametrize('mode', list(xcp.KEYS))
@pytest.mark.parametrize('anchor', [False, True])
def test_received(tmp_path, mode, anchor):
  params = Params(str(tmp_path))
  rd = enabled(params, mode, anchor)
  sm = Feed()
  for _ in range(24):
    state = sm.step(rd)
  assert state.xcp.receiving and state.xcp.active and state.xcp.pairedTracks == 1
  assert state.xcp.anchorOnly == anchor
  assert state.leadOne.radar and state.leadOne.radarTrackId == 22
  assert state.leadOne.dRel == pytest.approx(31.)
  assert state.leadOne.vRel == pytest.approx(-2.)
  assert len(state.xcp.camera) == len(state.xcp.radar) == 1
  assert not state.leadTwo.present
  assert state.leadOne.deprecated.fcw


def test_mode_isolation(tmp_path):
  params = Params(str(tmp_path))
  for mode, key in xcp.KEYS.items():
    assert all(not params.get_bool(key + suffix) for suffix in ("", "AnchorOnly", "Points"))
    assert xcp.settings(configured(params, mode).CP, params) is None
  for mode, key in xcp.KEYS.items():
    params.put_bool(key, True, block=True)
    for active in Mode:
      config = xcp.settings(configured(params, active).CP, params)
      assert config == (xcp.XcpSettings(False, False) if active == mode else None)
    config = xcp.settings(configured(params, mode, radar=False).CP, params)
    assert (config is not None) == (mode == Mode.BOSCH_A)
    params.put_bool(key, False, block=True)


def test_ineligible_or_changed_configuration(tmp_path):
  params = Params(str(tmp_path))
  for key in xcp.KEYS.values():
    params.put_bool(key, True, block=True)
  assert xcp.settings(configured(params, long=False).CP, params) is None
  assert xcp.settings(configured(params, Mode.STANDARD).CP, params) is None
  cp = configured(params).CP
  for flag in ("passive", "dashcamOnly", "notCar"):
    setattr(cp, flag, True)
    assert xcp.settings(cp, params) is None
    setattr(cp, flag, False)
  cp.carFingerprint = CAR.HONDA_CIVIC_BOSCH
  assert xcp.settings(cp, params) is None
  cp = configured(params, Mode.BOSCH_A).CP
  params.put("PbmLongMode", int(Mode.MVL), block=True)
  assert xcp.settings(cp, params) is None
  params.put_bool("IsReleaseBranch", True, block=True)
  assert xcp.settings(configured(params).CP, params) is None


def assert_fallback(rd, normal):
  assert not rd.radar_state.xcp.active
  assert not rd.xcp_fusion.tracks and rd.xcp_fusion.policy is None
  assert rd.radar_state_valid == normal.radar_state_valid
  full = rd.radar_state.to_dict()
  full.pop("xcp")
  assert full == normal.radar_state.to_dict()


@pytest.mark.parametrize('mode', list(xcp.KEYS))
@pytest.mark.parametrize('anchor', [False, True])
def test_uninterrupted_fallback(tmp_path, mode, anchor):
  rd = enabled(Params(str(tmp_path)), mode, anchor)
  normal = RadarD(rd.CP, rd.CP_SP, rd.CP.radarDelay)
  sm = Feed()
  for _ in range(6):
    sm.step(rd, normal, send=False)
    assert_fallback(rd, normal)
  for _ in range(24):
    sm.step(rd, normal)
  assert rd.radar_state.leadOne.vRel != normal.radar_state.leadOne.vRel
  for _ in range(4):
    sm.step(rd, normal, send=False)
  assert rd.radar_state.xcp.active
  sm.step(rd, normal, send=False)
  assert not rd.radar_state.xcp.receiving
  assert_fallback(rd, normal)
  assert sm.step(rd, normal).xcp.active
  for kwargs in ({"can_valid": False}, {"fault": True}):
    sm.step(rd, normal, **kwargs)
    assert_fallback(rd, normal)
    assert sm.step(rd, normal).xcp.active
  sm.valid['xcpRadar'] = False
  sm.step(rd, normal)
  assert_fallback(rd, normal)


@pytest.mark.parametrize("mutation", [
  lambda x, s: setattr(x, "monoNs", x.monoNs - 50_000_000),
  lambda x, s: setattr(x, "monoNs", x.monoNs - 100_000_000),
  lambda x, s: setattr(x, "monoNs", x.monoNs + 61_000_000),
  lambda x, s: setattr(x, "consecutiveF4Timeouts", 1),
  lambda x, s: setattr(x, "vEgo", 30.),
  lambda x, s: setattr(x, "targets", [s.to_dict(), s.to_dict()]),
  lambda x, s: x.init("targets", 0),
  lambda x, s: setattr(s, "ghost", True),
  lambda x, s: setattr(s, "flags", 0x20),
  lambda x, s: setattr(s, "stage", "birth"),
  lambda x, s: setattr(s, "kinAgeMs", 400.),
  lambda x, s: setattr(s, "kinUpdatedNs", x.monoNs + 1),
  lambda x, s: setattr(s, "latUpdatedNs", 0),
  lambda x, s: setattr(s, "dRelM", float("nan")),
  lambda x, s: setattr(s, "vRelMps", float("inf")),
  lambda x, s: setattr(s, "slot", 40),
])
def test_bad_sample(tmp_path, mutation):
  rd = enabled(Params(str(tmp_path)))
  normal = RadarD(rd.CP, rd.CP_SP, rd.CP.radarDelay)
  sm = Feed()
  assert sm.step(rd, normal).xcp.active
  sm.step(rd, normal, mutate=mutation)
  assert_fallback(rd, normal)
  assert sm.step(rd, normal).xcp.active


def test_native_tracks_need_anchor_and_vision_to_acquire(tmp_path):
  params = Params(str(tmp_path))
  assist, anchor = enabled(params), enabled(params, anchor=True)
  sm = Feed()
  for _ in range(15):
    sm.step(assist, anchor, track=False, model_prob=0.)
  assert not anchor.radar_state.leadOne.present
  for _ in range(16):
    sm.step(assist, anchor, track=False)
  assert not assist.radar_state.leadOne.radar
  assert anchor.radar_state.leadOne.radarTrackId == 10005
  assert anchor.radar_state.xcp.nativeTracks == 1
  for _ in range(20):
    sm.step(assist, anchor, track=False, model_prob=0.)
  assert anchor.radar_state.xcp.heldLead
  assert not anchor.radar_state.leadOne.deprecated.fcw
  for _ in range(50):
    sm.step(assist, anchor, track=False, model_prob=0.)
  assert not anchor.radar_state.leadOne.present


def test_points_and_wire_format(tmp_path):
  from openpilot.selfdrive.ui.sunnypilot.onroad.xcp_radar_points import RadarPoints
  rd = enabled(Params(str(tmp_path)))
  sm = Feed()
  points = RadarPoints()
  event = messaging.new_message("radarState")
  event.radarState = sm.step(rd)
  with log.Event.from_bytes(event.to_bytes()) as msg:
    assert msg.radarState._has("xcp")
    status = msg.radarState.xcp
    assert status.showPoints
    assert [len(layer) for layer in points.layers(status, sm.now)] == [0, 0, 1]
    assert [len(layer) for layer in points.layers(status, sm.now + 200_000_001)] == [0, 0, 0]
  state = sm.step(rd, d=60.)
  assert [len(layer) for layer in points.layers(state.xcp, sm.now)] == [1, 1, 0]


@pytest.mark.parametrize("mode", list(xcp.KEYS))
@pytest.mark.parametrize("anchor", [False, True])
def test_planner_accepts_fused_and_fallback_leads(tmp_path, mode, anchor):
  rd = enabled(Params(str(tmp_path)), mode, anchor)
  planner = make_longitudinal_planner(rd.CP, convert_to_capnp(rd.CP_SP))
  feed, sm = Feed(), messages()
  sm['carState'].vEgo = 16.
  for frame in range(32):
    # Biscuit-Labs #441. Keep all sensors on the same object during both steps.
    distance = 41.88 if 4 <= frame < 14 else 35.98
    state = feed.step(rd, send=frame < 16, d=distance, camera_d=distance - .2, model_x=distance + RADAR_TO_CAMERA)
    if frame < 16:
      expected = 35.98 + .59 * (frame - 3) if 4 <= frame < 14 else 35.98
      assert state.xcp.pairedTracks == 1 and state.leadOne.radarTrackId == 22
      assert state.leadOne.dRel == pytest.approx(expected)
      assert state.leadOne.vRel == pytest.approx(-2.)
    sm.data['radarState'] = state
    sm['modelV2'].timestampEof = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    for key in ('carState', 'modelV2', 'radarState'):
      sm.logMonoTime[key] = time.monotonic_ns()
      sm.recv_time[key] = time.monotonic()
      sm.freq_ok[key] = True
    planner.update(sm)
    assert np.isfinite(planner.v_desired_trajectory).all()
    assert planner.mpc.solution_status == 0
    assert sm["radarState"].xcp.active == (frame < 20)


def test_farther_step_threshold_moving_target_and_interrupted_ramp(tmp_path):
  rd = enabled(Params(str(tmp_path)))
  feed = Feed()

  def distance(d):
    return feed.step(rd, d=d, camera_d=d - .2, model_x=d + RADAR_TO_CAMERA).leadOne.dRel

  assert distance(31.) == pytest.approx(31.)
  assert distance(34.5) == pytest.approx(34.5)  # exactly 3.5 m
  assert distance(40.5) == pytest.approx(35.1)
  assert distance(41.5) == pytest.approx(35.9)  # follow the new measurement without restarting
  assert distance(24.) == pytest.approx(24.)  # closer before the ramp finished
  assert distance(24.1) == pytest.approx(24.1)
  assert distance(30.1) == pytest.approx(24.7)
  assert not feed.step(rd, send=False, can_valid=False).xcp.active
  assert distance(40.) == pytest.approx(40.)  # no interpolation from before a reset


def test_camera_dropout_bridge_is_not_a_new_outward_step(tmp_path):
  rd = enabled(Params(str(tmp_path)))
  feed = Feed()
  feed.step(rd)
  state = feed.step(rd, track=False, d=37., model_x=37. + RADAR_TO_CAMERA)
  assert rd.xcp_fusion.policy.xcp_range.active[0]
  assert state.leadOne.dRel == pytest.approx(37.)


def test_moving_restart_does_not_seed_a_hold_from_zero_ego_speed(tmp_path):
  rd = enabled(Params(str(tmp_path)))
  baseline = RadarD(rd.CP, rd.CP_SP, rd.CP.radarDelay)
  feed = Feed()
  for frame in range(8):
    # Lose just the pairing on the second frame, before the delayed speed history fills.
    state = feed.step(rd, baseline, d=48. if frame else 28.2, v=-3.2, camera_d=28., camera_v=-2.,
                      model_x=28. + RADAR_TO_CAMERA)
    assert state.xcp.pairedTracks == int(frame == 0)
    assert state.leadOne.radarTrackId == 22
    assert state.leadOne.vLeadK == pytest.approx(12.8)
    assert state.leadOne.vRel == pytest.approx(-3.2)
  feed.step(rd, baseline, can_valid=False)
  assert_fallback(rd, baseline)
  assert not rd.xcp_fusion.v_ego_hist


def test_outward_smoothing_respects_nearer_vision_and_camera(tmp_path):
  rd = enabled(Params(str(tmp_path)))
  feed = Feed()
  for d in [25.] * 4 + [31.] * 15:
    state = feed.step(rd, camera_d=25., model_x=25. + RADAR_TO_CAMERA, d=d)
    assert state.leadOne.present
    assert state.leadOne.dRel <= 25.01


@pytest.mark.parametrize("case", ["expired_link", "older_kinematics", "range_cap", "link_disabled", "off_path", "nearer_vision"])
@pytest.mark.parametrize("far_cluster", [False, True])
def test_link_retention_and_independent_far_match(tmp_path, monkeypatch, case, far_cluster):
  """Separate ATM's fallback-link expectations from primary matching and the post-loss speed hold."""
  monkeypatch.setattr(xcp_tracks, "XCP_R2_FAR_CLUSTER", far_cluster)
  monkeypatch.setattr(xcp_policy, "LEAD_STAB_XCP_LINK_KEEP", case != "link_disabled")
  rd = enabled(Params(str(tmp_path)))
  feed = Feed()

  def step(initial=False):
    def set_target(msg, slot):
      slot.yRelM = 2.5 if case == "off_path" else .4
      if not initial:
        slot.opTrackId = -1
        if case == "older_kinematics":
          slot.kinAgeMs = 160.  # over the 150 ms link limit, inside the 200 ms measurement limit
          slot.kinChangedNs = slot.kinUpdatedNs = msg.monoNs - 160_000_000

    d = 41. if case == "range_cap" else 38.
    return feed.step(rd, camera_d=28., camera_y=2.5 if case == "off_path" else .2, camera_v=-2.,
                     model_x=30. + RADAR_TO_CAMERA, model_prob=.95 if case == "nearer_vision" else 0.,
                     d=28.2 if initial else d, v=-3.2, mutate=set_target)

  assert step(initial=True).xcp.pairedTracks == 1
  # The expired-link fixture gets 1 s of link grace. With R2, disagreement must then
  # persist for 300 ms, evaluated against the previous match at the 20 Hz model rate.
  unpair_frame = 8 if far_cluster else 1
  if case == "expired_link":
    unpair_frame = 27 if far_cluster else 21
  for frame in range(1, unpair_frame + 22):
    status = step().xcp
    assert status.receiving and status.active
    assert status.pairedTracks == int(frame < unpair_frame)
    track = rd.xcp_fusion.tracks[22]
    if frame == unpair_frame:
      assert track.xcp_hold_age == pytest.approx(.05)
      assert track.vRel == pytest.approx(-3.2)  # the speed hold survives loss of pairing
    if frame == unpair_frame + 14:
      assert track.vRel == pytest.approx(-2.6)  # halfway through the ramp back to camera speed
  assert track.xcp_hold_age < 0 and track.vRel == pytest.approx(-2.)


def test_offline_replay(tmp_path):
  import zstandard
  from openpilot.nrdr.tests.replay_xcp import replay
  sm = Feed()
  rd = enabled(Params(str(tmp_path)))
  events = []
  for i in range(26):
    sm.step(rd, send=i < 12)
    for key in sm.data:
      if sm.recv_frame[key] == sm.frame:
        evt = messaging.new_message(key, valid=True, logMonoTime=sm.now)
        setattr(evt, key, sm[key])
        events.append(evt.to_bytes())
  path = tmp_path / "rlog.zst"
  path.write_bytes(zstandard.compress(b''.join(events)))
  result = replay(path)
  assert result["xcp_messages"] == 12
  assert result["active"] == result["paired"] == 16
  assert result["fallback"] == 10
  assert result["lead_one_changed"] > 0
  assert result["fallback_mismatch"] == result["skipped"] == 0


def test_early_confirm_requires_persistence_and_vision(tmp_path):
  sm = Feed()
  rd = enabled(Params(str(tmp_path)))
  for _ in range(10):
    assert not sm.step(rd, model_prob=.25).leadOne.present
  state = sm.step(rd, model_prob=.25)
  assert state.xcp.earlyLead and state.leadOne.radar and not state.leadOne.deprecated.fcw
  sm = Feed()
  rd = enabled(Params(str(tmp_path)))
  for _ in range(20):
    assert not sm.step(rd, model_prob=.10).leadOne.present


def test_overlay_optional_and_independent(tmp_path):
  params = Params(str(tmp_path))
  rd = enabled(params, Mode.MVL, anchor=True)
  enabled(params, Mode.STAGING, anchor=False)
  params.put_bool("PbmMvlXcpPoints", False, block=True)
  ci = configured(params, Mode.MVL)
  hidden = RadarD(ci.CP.as_reader(), ci.CP_SP, ci.CP.radarDelay, params=params)
  sm = Feed()
  for _ in range(16):
    visible = sm.step(rd, hidden)
    status = hidden.radar_state.xcp
    assert status.active and status.anchorOnly and not status.showPoints
    assert len(status.camera) == len(status.radar) == 0
    assert visible.xcp.showPoints
    assert hidden.radar_state.leadOne.to_dict() == visible.leadOne.to_dict()
