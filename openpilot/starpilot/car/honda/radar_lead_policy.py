"""Based on Edward (EdwardApollo)'s XCP Lead Policy, Biscuit-Labs/openpilot PR #283.

Alpha lead policy for the Bosch-A XCP assist (radar.py XCP_LEAD_POLICY): the R1-R6 speed rules, lead tweaks, Bosch hold, early
confirm and lead vote. Armed by radard only when the combined XCP Radar Assist toggle is on and unlocked (lead_policy_enabled); with it off,
none of this runs and radar.py is the upstream assist exactly. Kept out of radar.py for the 120 KiB file limit. Every radar.py
constant is read through R (radar.py binds it at the end of its import), so tests and radard set them on radar as before."""
from __future__ import annotations

from collections import deque
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
  from openpilot.starpilot.car.honda.radar import Track

R: Any = None  # the radar module

# T2 gate: the lead-speed floor only acts while the ego drives at least this fast. Below it (creep / stop-and-go) the floor moved the
# published speed off the XCP read for no gain (replay: lead ground speed < -0.3 m/s counted 18 vs 19 frames at v_ego < 0.5 m/s with and
# without it, but mean |vRel err| 0.023 vs 0.010); at 2-5 m/s it halves those frames (44 -> 21, 50 -> 27).
XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS = 2.0

# T1d: newborn-track high-side pairing gate (prevents camera-bank low-vRel newborn glitches from refusing XCP pairing).
XCP_HIGH_SIDE_NEWBORN_S = 4.0
XCP_HIGH_SIDE_NEWBORN_MAX_DV_MPS = 6.0
XCP_HIGH_SIDE_URGENT_D_M = 30.0
XCP_HIGH_SIDE_URGENT_TTC_S = 4.0

# Anchor-only native XCP tracks and short stale/coasting grace (eliminates cam-bank drift/drop bounces).
XCP_NATIVE_TRACK_ID_BASE = 10000
XCP_ANCHOR_MAX_KIN_AGE_MS = 300.0   # matches XCP_R1_FRESH_MAX_S (0.3 s) for measured/stale(bit 14) poll jitter
XCP_ANCHOR_COAST_GRACE_S = 0.35     # brief coasting hysteresis for already-locked tracks only
XCP_MEASURED_FLAG_BIT = 0x4000

# Native lead gate. Replay of route 000001d0 seg 20 t=1253.6: a stopped roadside object 3.1 m right of the path became a
# native track, and on its first frame (cnt=1) won leadOne through match_vision_to_track's 10 m/s speed tolerance while
# confident vision had the departing lead at 7.06 m/s. Seg 1 t=99.4: a native track held from before a launch published
# a stopped lead 7 m ahead while vision, camera point 16 and its own linked XCP slot had the car pulling away at ~5.5 m/s.
# This gates lead SELECTION only: native tracks stay in self.tracks and the published track list; a gated track just
# cannot become leadOne/leadTwo, and selection falls back to exactly what it was before native tracks existed.
# Replay, 8 on-device routes (000001c0/c3/c4/ca/cb/cc/cf/d0, 88,849 moving-lead frames), candidate -> gated:
# stopped-vs-moving native leads 21 frames / 5 episodes -> 0; native lead |dv|>4 vs vision 162 -> 31 frames;
# radar/vision transitions 401 -> 382; bounces <=1s 143 -> 135; moving radar coverage 59.0% -> 58.8%.
XCP_NATIVE_GATE = True
XCP_NATIVE_GATE_VISION_PROB = 0.35      # the speed rules apply only with a model lead at the lead-detection threshold
XCP_NATIVE_GATE_MIN_CNT = 2             # takeover: >= 2 frames old (3 cost +16 transitions on 000001d0; 0 vs 2 was noise)
XCP_NATIVE_GATE_TAKEOVER_DV_MPS = 3.0   # takeover: |native vLead - vision vLead| (000001d0 candidate r2v |dv| p90 = 1.74)
XCP_NATIVE_GATE_STOPPED_MPS = 1.0       # always, also for the held lead: a native track below this ...
XCP_NATIVE_GATE_VISION_MOVING_MPS = 3.0 # ... cannot be the lead while confident vision says the lead moves above this
# Release rule. The 31 frames above split 27 faster than vision / 4 slower. The faster ones that mattered were all a
# native track on a DIFFERENT object than vision's lead, 10-22 m apart: 000001cc seg 7 t=470.5, an adjacent-lane car
# (y=-3.0) pacing at 39 m read +5..+7.8 m/s over a slowing lead at 55-60 m; 000001cf seg 5 t=336.4 (y=-4.4, 39 vs 53 m);
# 000001c0 seg 5/6 (y=-4.6..-6.5) and seg 20 t=1212 (71 vs 60 m). Where the two agree on range (<6 m) a speed gap is
# either noise or vision being wrong: 000001ca seg 37 t=2235, creeping at 1.5 m/s, vision reads the lead stopped while
# its own range falls 8 m in 1.6 s; the native range fits a lead at ~3 m/s, so speed alone must not release there.
# Replay, 000001c0/ca/cc/cf/d0, gate -> gate+release: native |dv|>4 frames 31 -> 15, of which faster-than-vision on a
# different object 27 -> 2 (the 3-frame debounce); 000001ca and 000001d0 unchanged; 000001c0 transitions 52 -> 55.
XCP_NATIVE_GATE_RELEASE = True          # always, also for the held lead: a native track that confident vision places
XCP_NATIVE_GATE_RELEASE_DD_M = 8.0      # elsewhere, |native dRel - vision range| > max(this, frac * vision range), ...
XCP_NATIVE_GATE_RELEASE_DD_FRAC = 0.15
XCP_NATIVE_GATE_RELEASE_DV_MPS = 3.0    # ... AND reads faster than vision by more than this ...
XCP_NATIVE_GATE_RELEASE_FRAMES = 3      # ... for this many consecutive frames (per lead index) is released from the lead
# 2026-12-21 (REPLAY evidence only, not yet driven). Without a confident model lead every rule above is skipped,
# so a native track (no camera point behind it) took the lead on cnt alone. 000001cf seg 5 t=283.4: native 10003,
# stopped (vLead ~0.3 m/s) 25 -> 17 m in path, model prob 0.03, no camera-bank lead, no logged lead, 2.2 s engaged
# while the car pulled away from 3 to 6.5 m/s. v1 blocked every stopped native take without vision and delayed real
# stopped objects (000001c0 s20 2-4 m, c4 6 m, cc 7-8 m, c3 11-13 m, d0 2.6/13.5 m, cb 18-21 m while braking 4 -> 1 m/s).
# v2 blocks the take only when the track is farther than NOVISION_STOPPED_MIN_D_M AND the ego is not slowing
# (v_ego drop over the last NOVISION_SLOW_FRAMES frames < NOVISION_SLOW_DV_MPS): phantoms cf 283 (17-24 m, ego +1.7 m/s^2)
# and c0 29.9 (19-23 m, ego steady). A native lead already held is not released by this rule. Selection only: the
# track stays in self.tracks and the published list.
# Konik replay vs 57920d89a0, 12 routes, 144.9 moving min: LOST vs anchor-off identical (58 eps, 42.2 s, 0 model-
# confirmed while engaged); closing onsets missed 35 -> 35; anchor-only phantom frames 732 -> 560, engaged 77 -> 0;
# never adds a lead. The 6 real stopped-object windows above are identical frame for frame. It drops 22 episodes
# (11.0 s, 4.4 s engaged): all native leads at >= 15 m, mostly 1-3 frames; the engaged ones never appear in the car's
# logged lead. Known cost: 000001c0 s20 t=1231.5 a probably real object at 15.1 m (ego 1.7 m/s, ~9 s away, not
# engaged) is not taken for 3 frames, which BASE itself dropped after 0.3 s. Lead agreement with the car's log on
# d2/d4 (driven anchor-on): 99.3 / 99.3 % of frames, same as BASE.
XCP_NATIVE_GATE_NOVISION_STOPPED = True
XCP_NATIVE_GATE_NOVISION_MIN_D_M = 15.0      # closer than this a stopped native may take the lead (real cases <= 13.5 m)
XCP_NATIVE_GATE_NOVISION_SLOW_FRAMES = 10    # 0.5 s of v_ego history at DT_MDL
XCP_NATIVE_GATE_NOVISION_SLOW_DV_MPS = 0.25  # v_ego drop over that window counted as slowing (0.5 m/s^2 mean)


def _xcp_anchor_stage_kin_ok(t: dict[str, Any], *, is_locked: bool = False, coast_elapsed_s: float = 0.0) -> bool:
  """Anchor-only stage + kinematic-age check: accepts measured, fresh bit-14 stale blips (<=300 ms),
  and brief coasting blips (<=0.35 s) on already-locked tracks."""
  stage = str(t.get("stage", ""))
  try:
    kin_age_ms = float(t.get("kin_age_ms", 9999.0))
    flags = int(t.get("flags", 0))
  except (TypeError, ValueError):
    return False
  if not R.math.isfinite(kin_age_ms) or kin_age_ms > XCP_ANCHOR_MAX_KIN_AGE_MS:
    return False
  if stage == "measured":
    return True
  if stage == "stale" and (flags & XCP_MEASURED_FLAG_BIT) != 0:
    return True
  if stage == "coasting" and is_locked and coast_elapsed_s <= XCP_ANCHOR_COAST_GRACE_S:
    return True
  return False


def _xcp_anchor_native_qualifies(t: dict[str, Any], *, is_locked: bool = False, coast_elapsed_s: float = 0.0) -> bool:
  """Check if an unhosted XCP target qualifies as a native Anchor-Only track."""
  if not _xcp_anchor_stage_kin_ok(t, is_locked=is_locked, coast_elapsed_s=coast_elapsed_s):
    return False
  if "lat_valid" in t and not bool(t.get("lat_valid")):
    return False
  if "lat_updated_ns" in t and int(t.get("lat_updated_ns") or 0) <= 0:
    return False
  if "yRel_m" not in t or t.get("yRel_m") is None:
    return False
  try:
    flags = int(t.get("flags", 0))
    age = int(t.get("age", 0))
    xd = float(t["dRel_m"])
    xy = float(t["yRel_m"])
    xv = float(t["vRel_mps"])
  except (KeyError, TypeError, ValueError):
    return False
  if not (R.math.isfinite(xd) and R.math.isfinite(xy) and R.math.isfinite(xv)) or xd <= 0.0:
    return False
  if "lat_valid" not in t and "lat_updated_ns" not in t and xy == 0.0:
    return False
  if bool(t.get("ghost", False)) or (flags & 0x0020) != 0:
    return False
  return age >= R.XCP_ASSIST_MIN_AGE


def _xcp_dv_bounds(
  pd: float,
  xd: float,
  pv: float,
  xv: float,
  pure_off: bool,
  model_leads: list[tuple[float, float]] | None,
  track_age_s: float | None,
) -> tuple[float, float]:
  """Return (low_side_dv, high_side_dv) speed-gate allowances for T1, T1b, T1c, and T1d."""
  if not (R.XCP_LEAD_POLICY and R.XCP_LEAD_TWEAKS and not pure_off):
    return 0.0, 0.0
  low_side_dv = R.XCP_LOW_SIDE_MAX_DV_MPS if pd <= R.XCP_LOW_SIDE_MAX_D_M else 0.0
  if (low_side_dv > 0.0 or R.XCP_LOW_SIDE_MODEL_FAR) and R.XCP_LOW_SIDE_MODEL_MAX_DV_MPS > low_side_dv and model_leads and xv < pv - low_side_dv:
    # T1b (<=70 m) / T1c (>70 m): XCP reads more closing than camera; allow up to 10 m/s when a confident model lead witnesses it.
    tol_d = max(10.0, R.XCP_LOW_SIDE_MODEL_D_FRAC * xd)
    for md, mv in model_leads:
      if abs(md - xd) <= tol_d and mv <= pv - R.XCP_LOW_SIDE_MODEL_MARGIN_MPS and xv >= mv - R.XCP_LOW_SIDE_MODEL_XCP_TOL_MPS:
        low_side_dv = R.XCP_LOW_SIDE_MODEL_MAX_DV_MPS
        break
  high_side_dv = 0.0
  if (
    R.XCP_HIGH_SIDE_NEWBORN
    and track_age_s is not None
    and track_age_s <= XCP_HIGH_SIDE_NEWBORN_S
    and pd >= XCP_HIGH_SIDE_URGENT_D_M
    and (pv >= 0.0 or (-pd / pv) >= XCP_HIGH_SIDE_URGENT_TTC_S)
    and model_leads
    and xv > pv
  ):
    # T1d: newborn camera-bank track reading too low while XCP + confident model lead agree it is faster and not urgent.
    tol_d = max(10.0, R.XCP_LOW_SIDE_MODEL_D_FRAC * xd)
    for md, mv in model_leads:
      if abs(md - xd) <= tol_d and mv >= pv + R.XCP_LOW_SIDE_MODEL_MARGIN_MPS and xv <= mv + R.XCP_LOW_SIDE_MODEL_XCP_TOL_MPS:
        high_side_dv = XCP_HIGH_SIDE_NEWBORN_MAX_DV_MPS
        break
  return low_side_dv, high_side_dv


def _xcp_velocity_fresh(xcp_match: dict[str, Any], now_ns: int) -> bool:
  """R1: age of the velocity read a target carries, from the fields the code already has.
  Uses kin_changed_ns (the last time the kinematics changed) when present, else kin_age_ms.
  Fresh while younger than XCP_R1_FRESH_MAX_S."""
  kin_chg = R._parse_ns_int(xcp_match.get("kin_changed_ns"))
  if kin_chg > 0 and now_ns > 0:
    age_s = (now_ns - kin_chg) * 1e-9
  else:
    try:
      age_s = float(xcp_match.get("kin_age_ms", 9999.0)) / 1000.0
    except (TypeError, ValueError):
      age_s = float("inf")
  return age_s < R.XCP_R1_FRESH_MAX_S


def _advance_hold(track: Track, now_ns: int, limit: float) -> float | None:
  """Return elapsed seconds for range prediction, bounded by the last successful pairing."""
  if track.xcp_hold_age < 0.0 or track.xcp_last_pair_ns <= 0:
    return None
  age = (now_ns - track.xcp_last_pair_ns) / 1e9
  if age < track.xcp_hold_age or age > limit:
    return None
  dt = age - track.xcp_hold_age
  track.xcp_hold_age = age
  return dt


class LeadPolicyMixin:
  def _raw_cam_lead(self, track: Track, lead_prob: float) -> dict[str, Any]:
    """R4: the assist-off lead dict for this track: the raw camera vRel and the camera-KF
    vLeadK/aLeadK (base_kf tracks the camera speed, as the off path's KF does)."""
    lead = track.get_RadarState(lead_prob)
    if track.base_cnt > 0:
      cam_vlead = float(track.base_kf.x[R.SPEED][0])
      cam_alead = float(track.base_kf.x[R.ACCEL][0])
    else:
      cam_vlead = track.cam_vrel + self.v_ego
      cam_alead = 0.0
    if R.XCP_LEAD_VOTE:
      # lead vote: the unpaired shadow's published aLeadK takes the main filter's published clamp
      # (BOSCH_A_LEAD_ACCEL_MIN, the Track.update clamp below); base_kf itself is not clamped.
      cam_alead = max(cam_alead, R.BOSCH_A_LEAD_ACCEL_MIN)
    lead['vRel'] = track.cam_vrel
    lead['vLead'] = cam_vlead
    lead['vLeadK'] = cam_vlead
    lead['aLeadK'] = cam_alead
    return lead

  def _path_left_at(self, position, d_rel: float) -> float | None:
    """The model path sideways position (left-positive like yRel) at a radar dRel, linearly interpolated.
    The model x is measured from the camera (RADAR_TO_CAMERA ahead of dRel's origin) and yRel = -model y
    (see get_RadarState_from_vision). None if the path is missing or shorter than the range."""
    x = getattr(position, 'x', None)
    y = getattr(position, 'y', None)
    if x is None or y is None or len(x) < 2 or len(y) < len(x):
      return None
    target = d_rel + R.RADAR_TO_CAMERA
    if target > float(x[-1]):
      return None
    if target <= float(x[0]):
      return -float(y[0])
    for i in range(1, len(x)):
      if target <= float(x[i]):
        x0, x1 = float(x[i - 1]), float(x[i])
        frac = (target - x0) / (x1 - x0) if x1 > x0 else 0.0
        return -(float(y[i - 1]) * (1.0 - frac) + float(y[i]) * frac)
    return -float(y[-1])

  def _apply_lead_hold(self, sm, radar, output: list[dict[str, Any]], now_ns: int, gate_rejected: frozenset[int] = frozenset()) -> None:
    """Bosch leadOne rules (assist switch on), evaluated before the later stages (post-standstill filter,
    held-vRel bound, witness, slow bound) so a kept lead is a list lead to them: first the hold (keep a
    dropped list leadOne for up to LEAD_HOLD_MAX_S while the same track is in lane), then the early
    confirm (publish the nearest persistent in-lane list track when a vision lead tags it).
    Both publish without going through get_lead, so neither may use a track the native gate rejected this cycle (gate_rejected)."""
    self.lead_hold_active = False
    self.lead_early_active = False
    if not (self.xcp_assist and R.XCP_LEAD_POLICY):
      self.lead_hold_age_s = 0.0
      self._lead_hold_started_ns = 0
      return
    if R.LEAD_EARLY_ENABLED:
      self._update_lead_early_tracker(sm, now_ns)  # the persistence clock runs every cycle
    base = output[0]
    if base.get('present', False):
      self.lead_hold_age_s = 0.0
      self._lead_hold_started_ns = 0
      return
    if R.LEAD_HOLD_ENABLED:
      # no base lead this cycle: the hold clock starts (or runs) from the first such cycle
      if self._lead_hold_started_ns == 0:
        self._lead_hold_started_ns = now_ns
      elapsed_ns = now_ns - self._lead_hold_started_ns
      self.lead_hold_age_s = elapsed_ns * 1e-9
      prev = self._last_published_lead_one
      track: Track | None = None
      if (prev is not None and prev.get('present', False) and prev.get('radar', False)
          and elapsed_ns <= int(R.LEAD_HOLD_MAX_S * 1e9)
          and self.v_ego >= R.LEAD_HOLD_MIN_V_EGO):
        candidate = self.tracks.get(int(prev.get('radarTrackId', -1)))
        if candidate is not None and R.XCP_ANCHOR_ONLY and not (candidate.xcp_active or 0.0 <= candidate.xcp_hold_age < R.XCP_ANCHOR_HOLD_S):
          candidate = None
        if candidate is not None and candidate.identifier in gate_rejected:
          candidate = None
        if candidate is not None:
          dt_s = max(0.0, (now_ns - self._last_published_lead_one_ns) * 1e-9)
          prev_drel = float(prev.get('dRel', 0.0))
          predicted_drel = prev_drel + float(prev.get('vRel', 0.0)) * dt_s
          range_gate = max(R.LEAD_HOLD_RANGE_M, R.LEAD_HOLD_RANGE_FRAC * prev_drel)
          if abs(candidate.dRel - predicted_drel) <= range_gate:
            path_left = self._path_left_at(getattr(sm['modelV2'], 'position', None), candidate.dRel)
            if path_left is not None and abs(candidate.yRel - path_left) < R.LEAD_HOLD_LANE_M:
              track = candidate
      if track is not None:
        output[0] = track.get_RadarState(radar.lead_prob_filters[0].x)
        self.lead_hold_active = True
        return
      # released: the base result stands, and the hold cannot restart until a base lead is present again
      self._last_published_lead_one = None
      self._lead_hold_started_ns = 0
      self.lead_hold_age_s = 0.0
    if R.LEAD_EARLY_ENABLED:
      self._apply_lead_early(sm, radar, output, now_ns, gate_rejected)

  def _nearest_early_candidate(self, sm) -> Track | None:
    """Early-confirm condition 1: the nearest list track with dRel >= LEAD_EARLY_MIN_RANGE_M in the
    widened lane. None if the model path is missing or shorter than a track's range."""
    position = getattr(sm['modelV2'], 'position', None)
    best: Track | None = None
    for track in self.tracks.values():
      if R.XCP_ANCHOR_ONLY and not track.xcp_active:
        continue
      if track.dRel < R.LEAD_EARLY_MIN_RANGE_M:
        continue
      path_left = self._path_left_at(position, track.dRel)
      if path_left is None:
        continue
      if abs(track.yRel - path_left) < R.LEAD_EARLY_LANE_M + R.LEAD_EARLY_LANE_SLOPE * track.dRel:
        if best is None or track.dRel < best.dRel:
          best = track
    return best

  def _update_lead_early_tracker(self, sm, now_ns: int) -> None:
    """Early-confirm condition 2: keep the persistence run of the nearest in-lane track (same id and the
    range continuous through the hold's position-continuity gate); any break restarts the clock."""
    candidate = self._nearest_early_candidate(sm)
    if candidate is None:
      self._lead_early_id = -1
      self._lead_early_start_ns = 0
      return
    continuous = False
    if candidate.identifier == self._lead_early_id and self._lead_early_id >= 0:
      dt_s = max(0.0, (now_ns - self._lead_early_last_ns) * 1e-9)
      predicted_drel = self._lead_early_drel + self._lead_early_vrel * dt_s
      range_gate = max(R.LEAD_HOLD_RANGE_M, R.LEAD_HOLD_RANGE_FRAC * self._lead_early_drel)
      continuous = abs(candidate.dRel - predicted_drel) <= range_gate
    if not continuous:
      self._lead_early_start_ns = now_ns
    self._lead_early_id = candidate.identifier
    self._lead_early_drel = float(candidate.dRel)
    self._lead_early_vrel = float(candidate.vRel)
    self._lead_early_last_ns = now_ns

  def _apply_lead_early(self, sm, radar, output: list[dict[str, Any]], now_ns: int, gate_rejected: frozenset[int] = frozenset()) -> None:
    """Early confirm (leadOne only): with no base lead and no hold active, publish the tracked nearest
    in-lane list track when it has persisted for LEAD_EARLY_MIN_S, a vision lead (slot 0/1) tags it
    this cycle, and v_ego is above LEAD_EARLY_MIN_V_EGO. The tag checks range only, so a native track must also have passed the
    native gate: a stopped object ahead at 94 km/h was taken on one 0.21 vision frame that read a 26 m/s lead."""
    if self._lead_early_id < 0:
      return
    if self._lead_early_start_ns <= 0 or (now_ns - self._lead_early_start_ns) < int(R.LEAD_EARLY_MIN_S * 1e9):
      return
    if self.v_ego < R.LEAD_EARLY_MIN_V_EGO:
      return
    candidate = self.tracks.get(self._lead_early_id)
    if candidate is None or candidate.identifier in gate_rejected:
      return
    range_gate = max(R.LEAD_EARLY_RANGE_M, R.LEAD_EARLY_RANGE_FRAC * candidate.dRel)
    tagged = False
    for slot in (0, 1):
      lead = sm['modelV2'].leadsV3[slot]
      if float(lead.prob) > R.LEAD_EARLY_VISION_PROB and abs(float(lead.x[0]) - R.RADAR_TO_CAMERA - candidate.dRel) <= range_gate:
        tagged = True
        break
    if not tagged:
      return
    output[0] = candidate.get_RadarState(radar.lead_prob_filters[0].x)
    self.lead_early_active = True

  def _lead_policy_track_ages(self, points: dict[int, Any], now_ns: int) -> dict[int, float]:
    """Age in seconds per point id for T1d newborn check (0.0 for unseen tracks, inf if first_seen_ns unknown)."""
    if not (R.XCP_LEAD_POLICY and R.XCP_LEAD_TWEAKS and R.XCP_HIGH_SIDE_NEWBORN):
      return {}
    out: dict[int, float] = {}
    for ident in points:
      tr = self.tracks.get(ident)
      if tr is None:
        out[ident] = 0.0
      elif tr.first_seen_ns > 0:
        out[ident] = max(0.0, (now_ns - tr.first_seen_ns) * 1e-9)
      else:
        out[ident] = R.math.inf
    return out

  def _lead_policy_candidates(self, leads, model_v_ego: float) -> dict[int, Track]:
    """Anchor-only mode: expose only XCP-active tracks or 1 s held tracks bounded by camera speed to get_lead."""
    if not (self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_ANCHOR_ONLY):
      return self.tracks
    cam_vleads = [
      self.v_ego + float(ld.v[0]) - model_v_ego
      for ld in leads
      if float(ld.prob) >= R.CAMERA_PROB_MIN
    ]
    cam_floor = min(cam_vleads) + R.XCP_ANCHOR_HOLD_CAM_DV_MPS if cam_vleads else -R.math.inf
    return {
      ident: tr for ident, tr in self.tracks.items()
      if tr.xcp_active or (0.0 <= tr.xcp_hold_age < R.XCP_ANCHOR_HOLD_S and tr.vLead <= cam_floor)
    }

  def _lead_policy_native_gate(self, candidates: dict[int, Track], lead_msg, model_v_ego: float, preferred_id: int,
                                lead_index: int = 0) -> dict[int, Track]:
    """Lead-selection gate for NATIVE (camera-uncorroborated) XCP tracks; camera-bank tracks pass untouched."""
    if not XCP_NATIVE_GATE or not any(k >= XCP_NATIVE_TRACK_ID_BASE for k in candidates):
      rel_cnt = self._lead_policy_native_release_cnt()
      for k in [k for k in rel_cnt if k[0] == lead_index]:
        del rel_cnt[k]
      return candidates
    vision_ok = float(lead_msg.prob) >= XCP_NATIVE_GATE_VISION_PROB
    vis_vlead = self.v_ego + float(lead_msg.v[0]) - model_v_ego
    rel_cnt = self._lead_policy_native_release_cnt()
    new_cnt: dict[tuple[int, int], int] = {}
    out: dict[int, Track] = {}
    for ident, tr in candidates.items():
      if ident < XCP_NATIVE_TRACK_ID_BASE:
        out[ident] = tr
        continue
      held = ident == preferred_id
      if vision_ok and tr.vLead < XCP_NATIVE_GATE_STOPPED_MPS and vis_vlead > XCP_NATIVE_GATE_VISION_MOVING_MPS:
        continue
      if XCP_NATIVE_GATE_RELEASE:
        bad = False
        if vision_ok:
          vis_d = float(lead_msg.x[0]) - R.RADAR_TO_CAMERA
          dd_lim = max(XCP_NATIVE_GATE_RELEASE_DD_M, XCP_NATIVE_GATE_RELEASE_DD_FRAC * vis_d)
          bad = abs(float(tr.dRel) - vis_d) > dd_lim and (tr.vLead - vis_vlead) > XCP_NATIVE_GATE_RELEASE_DV_MPS
        n = rel_cnt.get((lead_index, ident), 0) + 1 if bad else 0
        new_cnt[(lead_index, ident)] = n
        if n >= XCP_NATIVE_GATE_RELEASE_FRAMES:
          continue
      if not held:
        if tr.cnt < XCP_NATIVE_GATE_MIN_CNT:
          continue
        if (XCP_NATIVE_GATE_NOVISION_STOPPED and not vision_ok and tr.vLead < XCP_NATIVE_GATE_STOPPED_MPS
            and float(tr.dRel) > XCP_NATIVE_GATE_NOVISION_MIN_D_M and not self._lead_policy_ego_slowing()):
          continue
        if vision_ok and abs(tr.vLead - vis_vlead) > XCP_NATIVE_GATE_TAKEOVER_DV_MPS:
          continue
      out[ident] = tr
    for k in [k for k in rel_cnt if k[0] == lead_index]:
      del rel_cnt[k]
    rel_cnt.update(new_cnt)
    return out

  def _lead_policy_note_v_ego(self) -> None:
    """Once per frame (leads()): short v_ego history for the no-vision stopped-native rule."""
    hist = getattr(self, '_gate_v_ego_hist', None)
    if hist is None:
      hist = self._gate_v_ego_hist = deque(maxlen=XCP_NATIVE_GATE_NOVISION_SLOW_FRAMES + 1)
    hist.append(float(self.v_ego))

  def _lead_policy_ego_slowing(self) -> bool:
    """True when v_ego fell by at least NOVISION_SLOW_DV_MPS over the full history window; unknown counts as not slowing."""
    hist = getattr(self, '_gate_v_ego_hist', None)
    if hist is None or len(hist) < hist.maxlen:
      return False
    return hist[0] - hist[-1] >= XCP_NATIVE_GATE_NOVISION_SLOW_DV_MPS

  def _lead_policy_native_release_cnt(self) -> dict[tuple[int, int], int]:
    """Consecutive release-condition frames per (lead index, native track id)."""
    cnt = getattr(self, '_native_release_cnt', None)
    if cnt is None:
      cnt = self._native_release_cnt = {}
    return cnt

  def _lead_policy_prev_vs(self) -> dict[int, float]:
    """Last paired XCP vRel per track (the R2 far-cluster speed reference)."""
    out: dict[int, float] = {}
    if R.XCP_LEAD_POLICY:
      for ident, tr in self.tracks.items():
        m = tr.last_xcp_match
        if m is not None and tr.xcp_active:
          try:
            out[ident] = float(m["vRel_mps"])
          except (KeyError, TypeError, ValueError):
            pass
    return out

  def _xcp_lead_vote_vrel(self, d_rel: float, v_rel: float, vlead, now_ns: int, track_id=None) -> float:
    """Lead vote: the 2-of-3 vote on the list vRel MEASUREMENT of an UNPAIRED track (the caller applies it
    where the list speed enters the track: the new-track KF seed, the track.update vRel/vLead, the base_kf
    update, the published camera fallback): when the gated vision-lead ref and the NEAREST measured in-path
    XCP row within XCP_VOTE_XCP_RANGE_M both exist and agree within XCP_VOTE_AGREE_MPS, raise the measurement
    to at least min(refA, refB) - XCP_VOTE_MARGIN_MPS. Never lowers; returns v_rel unchanged otherwise
    (incl. nan)."""
    if not (self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_LEAD_VOTE) or not R.math.isfinite(v_rel):
      return v_rel
    ref_a: float | None = None
    if vlead is not None and float(vlead.prob) >= R.XCP_VOTE_VISION_PROB and abs(float(vlead.x[0]) - d_rel) <= max(R.XCP_VOTE_VISION_RANGE_M,
                                                                                                          R.XCP_VOTE_VISION_RANGE_FRAC * d_rel):
      ref_a = float(vlead.v[0]) - self.v_ego
    ref_b: float | None = None
    best_dd = float("inf")
    snap = self._xcp_snapshot_now  # this cycle's snapshot (sm/replay/shm, age-gated at now_ns), the one the pairing uses
    if snap is not None:
      for t in snap.get("targets") or ():
        if t.get("stage") != "measured" or t.get("ghost", False):
          continue
        try:
          td, ty, tv = float(t["dRel_m"]), float(t["yRel_m"]), float(t["vRel_mps"])
        except (KeyError, TypeError, ValueError):
          continue
        dd = abs(td - d_rel)
        op = t.get("op_track_id")
        if op is not None and track_id is not None and int(op) != int(track_id):
          continue  # linked to another camera object
        same = op is not None or dd <= R.XCP_VOTE_XCP_RANGE_M + R.XCP_VOTE_XCP_RANGE_FRAC * d_rel
        if same and abs(ty) <= R.XCP_VOTE_INPATH_Y_M and dd < best_dd:
          best_dd = dd
          ref_b = tv
    if ref_a is None or ref_b is None:
      return v_rel
    if abs(ref_a - ref_b) > R.XCP_VOTE_AGREE_MPS:
      return v_rel
    return max(v_rel, min(ref_a, ref_b) - R.XCP_VOTE_MARGIN_MPS)

  def _lead_policy_update_track(self, identifier, point, radar, now_ns, matches, existing_track, v_lead_base, measured_base, vote_vrel, vote_vlead_base):
    if existing_track is None:
      existing_track = R.Track(identifier, vote_vlead_base, radar.kalman_params)  # lead vote: bounded seed
      existing_track.first_seen_ns = now_ns
      self.tracks[identifier] = existing_track
    track = existing_track
    xcp_match = matches.get(identifier)
    # R1: a target dictates speed only while its velocity read is fresh; otherwise unpaired for speed.
    if xcp_match is not None and R.XCP_R1_FRESH_ONLY and not _xcp_velocity_fresh(xcp_match, now_ns):
      xcp_match = None
    if measured_base:
      # lead vote: the camera KF of an UNPAIRED track (the source of its published vLead/vLeadK/aLeadK
      # via the R4 shadow) tracks the bounded measurement; a paired track keeps the raw one.
      if track.base_cnt > 0:
        track.base_kf.update(vote_vlead_base if xcp_match is None else v_lead_base)
      track.base_cnt += 1
    track.xcp_speed_applied = False
    track.xcp_publishing_fallback = False
    if xcp_match is not None:
      v_rel_raw = float(xcp_match["vRel_mps"])
      slot_key = (xcp_match.get("slot"), xcp_match.get("rtid", xcp_match.get("radar_track_id")))
      try:
        if xcp_match.get("op_track_id") is not None and int(xcp_match["op_track_id"]) == int(identifier):
          track.xcp_link_ns = now_ns  # LINK_KEEP: link seen on this very match
      except (TypeError, ValueError):
        pass
      d_pub = float(xcp_match["dRel_m"]) if R.XCP_RANGE_AUTHORITY else float(point.dRel)  # XCP owns dRel on a matched lead
      if (not track.xcp_active) or (track.xcp_slot_key != slot_key):
        track.xcp_rel_since_ns = 0
        if track.xcp_released_key != slot_key:
          track.xcp_released_key = None
        track.xcp_lock_ns = now_ns
        track.xcp_dv_onset_ns = 0
      else:
        dv_bank_closer = v_rel_raw - float(point.vRel)
        if dv_bank_closer <= 0.5 * R.XCP_ASSIST_MAX_DV_MPS:
          track.xcp_dv_onset_ns = 0
        elif dv_bank_closer > R.XCP_ASSIST_MAX_DV_MPS and track.xcp_dv_onset_ns == 0:
          track.xcp_dv_onset_ns = now_ns
      kin_poll_ts_int = R._parse_ns_int(xcp_match.get("kin_updated_ns"))
      kin_chg_ts_int = R._parse_ns_int(xcp_match.get("kin_changed_ns"))
      kin_ts_int = kin_chg_ts_int if kin_chg_ts_int > 0 else kin_poll_ts_int
      kin_sig = (
        (slot_key, kin_chg_ts_int)
        if kin_chg_ts_int > 0
        else (slot_key, xcp_match.get("dRel_m"), xcp_match.get("vRel_mps"), xcp_match.get("ax_mps2"))
      )
      v_lead_raw = v_rel_raw + float(radar.v_ego_hist[0])
      if R.XCP_LEAD_TWEAKS and R.XCP_LEAD_SPEED_FLOOR and v_lead_raw < 0.0 and float(radar.v_ego_hist[0]) >= XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS:
        floor = min(0.0, float(point.vRel) + float(radar.v_ego_hist[0])) if bool(point.deprecated.measured) else 0.0
        if v_lead_raw < floor:
          v_lead_raw = floor
          v_rel_raw = v_lead_raw - float(radar.v_ego_hist[0])
      handoff = (not track.xcp_active) or (track.xcp_slot_key != slot_key)
      flat_heartbeat = (
        not handoff
        and kin_sig == track.xcp_kin_sig
        and kin_poll_ts_int > 0
        and track.xcp_last_kin_ts_ns > 0
        and (kin_poll_ts_int - track.xcp_last_kin_ts_ns) >= int(R.XCP_ASSIST_KF_MAX_DT_S * 1e9)
      )
      if handoff:
        init_a = float(track.base_kf.x[R.ACCEL][0]) if (track.cnt > 0 and not R.XCP_ANCHOR_ONLY) else 0.0
        track.xcp_var_kf.reset(v_lead_raw, init_a)
        track.kf.set_x([[float(v_lead_raw)], [init_a]])
        track.xcp_slot_key = slot_key
        track.xcp_kin_sig = kin_sig
        # seeded now: an old kin_changed_ns here would fire a dt=0.2 flat heartbeat next cycle and decay init_a
        track.xcp_last_kin_ts_ns = max(kin_poll_ts_int, kin_ts_int)
        track.xcp_v_lead = float(v_lead_raw)
        track.xcp_active = True
        track.last_xcp_match = xcp_match
        track.update(d_pub, point.yRel, v_rel_raw, v_lead_raw, measured_base, False, count=measured_base, hist_d_rel=point.dRel)
        if track.cnt == 0 and measured_base:
          track.cnt = 1
      elif kin_sig != track.xcp_kin_sig or flat_heartbeat:
        step_ts_int = kin_poll_ts_int if flat_heartbeat else kin_ts_int
        if step_ts_int > 0 and track.xcp_last_kin_ts_ns > 0 and step_ts_int > track.xcp_last_kin_ts_ns:
          dt_real = max(
            R.XCP_ASSIST_KF_MIN_DT_S,
            min(R.XCP_ASSIST_KF_MAX_DT_S, (step_ts_int - track.xcp_last_kin_ts_ns) * 1e-9),
          )
        else:
          dt_real = R.DT_MDL
        max_neg_step = max(
          R.XCP_ASSIST_MAX_STEP_DV_MPS,
          min(R.XCP_ASSIST_MAX_STEP_DV_CAP_MPS, R.XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt_real),
        )
        vk, ak = track.xcp_var_kf.update(v_lead_raw, dt_real, max_neg_step=max_neg_step)
        track.xcp_kin_sig = kin_sig
        track.xcp_last_kin_ts_ns = step_ts_int
        track.xcp_v_lead = float(v_lead_raw)
        track.xcp_active = True
        track.last_xcp_match = xcp_match
        track.update(d_pub, point.yRel, v_rel_raw, v_lead_raw, measured_base, True,
                     xcp_kf_state=(vk, ak), count=measured_base, hist_d_rel=point.dRel)
      else:
        v_lead_hold = float(track.xcp_v_lead)
        v_rel_hold = v_lead_hold - float(radar.v_ego_hist[0])
        track.xcp_active = True
        track.last_xcp_match = xcp_match
        track.update(d_pub, point.yRel, v_rel_hold, v_lead_hold, measured_base, False, count=measured_base, hist_d_rel=point.dRel)
      track.xcp_speed_applied = True
      track.xcp_hold_age = -1.0
      track.xcp_last_pair_ns = now_ns
      if str(xcp_match.get("stage", "")) == "coasting":
        if track.xcp_coast_since_ns == 0:
          track.xcp_coast_since_ns = now_ns
      else:
        track.xcp_coast_since_ns = 0
      a_base = float(track.base_kf.x[R.ACCEL][0]) if track.base_cnt > 0 else 0.0
      if a_base > -2.0 and track.aLeadK <= -2.0:
        track.aLeadK = R.XCP_ASSIST_LATCH_GUARD_ACCEL
    else:
      just_lost = track.xcp_active
      track.xcp_coast_since_ns = 0
      hold_enabled = R.XCP_ANCHOR_ONLY or R.XCP_R3_HOLD
      if hold_enabled and just_lost:
        # R3 / Anchor-only: pairing just dropped; start the hold from the last radar ground speed and range
        track.xcp_hold_vlead = float(track.xcp_v_lead)
        track.xcp_hold_d = float(track.dRel)
        track.xcp_hold_age = 0.0
        track.xcp_active = False
        track.last_xcp_match = None
        track.xcp_slot_key = None
        track.xcp_rel_since_ns = 0
        track.xcp_lock_ns = 0
        track.xcp_dv_onset_ns = 0
        track.xcp_kin_sig = None
        track.xcp_last_kin_ts_ns = 0
      hold_limit = R.XCP_ANCHOR_HOLD_S if R.XCP_ANCHOR_ONLY else (R.XCP_R3_HOLD_S + R.XCP_R3_RAMP_S)
      hold_dt = _advance_hold(track, now_ns, hold_limit) if hold_enabled else None
      if hold_dt is not None:
        v_ego_now = float(radar.v_ego_hist[0])
        if R.XCP_ANCHOR_ONLY:
          v_lead_eff = track.xcp_hold_vlead
          track.xcp_hold_d = max(0.0, track.xcp_hold_d + (v_lead_eff - v_ego_now) * hold_dt)
          track.kf.set_x([[float(v_lead_eff)], [0.0]])
          track.update(track.xcp_hold_d, point.yRel, v_lead_eff - v_ego_now, v_lead_eff,
                       measured_base, False, count=measured_base, hist_d_rel=point.dRel)
        else:
          if track.xcp_hold_age < R.XCP_R3_HOLD_S:
            v_lead_eff = track.xcp_hold_vlead
          else:
            frac = (track.xcp_hold_age - R.XCP_R3_HOLD_S) / R.XCP_R3_RAMP_S
            v_lead_eff = track.xcp_hold_vlead * (1.0 - frac) + v_lead_base * frac
          a_base = float(track.base_kf.x[R.ACCEL][0]) if track.base_cnt > 0 else 0.0
          track.kf.set_x([[float(v_lead_eff)], [a_base]])
          track.update(point.dRel, point.yRel, v_lead_eff - v_ego_now, v_lead_eff,
                       measured_base, False, count=measured_base)
      else:
        track.xcp_hold_age = -1.0
        track.xcp_active = False
        track.xcp_publishing_fallback = True
        if just_lost and not R.XCP_R3_HOLD:
          # the current assist's drop: reset the KF to the camera state, no measurement update
          track.kf.set_x([[float(track.base_kf.x[R.SPEED][0])], [float(track.base_kf.x[R.ACCEL][0])]])
          track.last_xcp_match = None
          track.xcp_slot_key = None
          track.xcp_rel_since_ns = 0
          track.xcp_lock_ns = 0
          track.xcp_dv_onset_ns = 0
          track.xcp_kin_sig = None
          track.xcp_last_kin_ts_ns = 0
          track.update(point.dRel, point.yRel, vote_vrel, vote_vlead_base, measured_base, False, count=measured_base)
          if track.cnt == 0 and measured_base:
            track.cnt = 1
        else:
          # never paired (or the R3 hold expired): the camera fallback, KF tracks the camera
          track.last_xcp_match = None
          track.update(point.dRel, point.yRel, vote_vrel, vote_vlead_base, measured_base, measured_base)
    return track

  def _lead_policy_coast_elapsed_map(self, now_ns: int) -> dict[int, float]:
    """Elapsed coasting time (s) per active track for Anchor-Only coasting hysteresis."""
    if not (self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_ANCHOR_ONLY):
      return {}
    out: dict[int, float] = {}
    for ident, tr in self.tracks.items():
      if tr.xcp_active and tr.xcp_coast_since_ns > 0 and now_ns > tr.xcp_coast_since_ns:
        out[ident] = (now_ns - tr.xcp_coast_since_ns) * 1e-9
    return out

  def _lead_policy_capture_prev_slots(self) -> dict[tuple[Any, Any], tuple[int, float, float, int]]:
    """Snapshot active slot_key -> (owner_id, xcp_v_lead, aLeadK, coast_since_ns) before camera-bank updates."""
    if not (self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_ANCHOR_ONLY):
      return {}
    out: dict[tuple[Any, Any], tuple[int, float, float, int]] = {}
    for ident, tr in self.tracks.items():
      if tr.xcp_active and tr.xcp_slot_key is not None:
        out[tr.xcp_slot_key] = (ident, float(tr.xcp_v_lead), float(tr.aLeadK), int(tr.xcp_coast_since_ns))
    return out

  def _lead_policy_sync_native_xcp_tracks(
    self,
    xcp_snapshot: dict[str, Any] | None,
    matches: dict[int, dict[str, Any]],
    radar,
    now_ns: int,
    prev_slot_state: dict[tuple[Any, Any], tuple[int, float, float, int]],
  ) -> None:
    """Anchor-only native XCP tracks: promote unhosted XCP targets directly into self.tracks so
    camera-bank drops or dRel/vRel drift cannot force a vision fallback while XCP is healthy."""
    if not (self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_ANCHOR_ONLY):
      for ident in [k for k in self.tracks if k >= XCP_NATIVE_TRACK_ID_BASE]:
        del self.tracks[ident]
      return
    matched_slots: set[int] = set()
    for m in matches.values():
      slot_raw = m.get("slot")
      if slot_raw is not None:
        try:
          matched_slots.add(int(slot_raw))
        except (TypeError, ValueError):
          pass
    v_ego_now = float(radar.v_ego_hist[0])
    active_native_ids: set[int] = set()
    if xcp_snapshot is not None:
      for t in xcp_snapshot.get("targets") or ():
        if not isinstance(t, dict) or t.get("slot") is None:
          continue
        try:
          slot = int(t["slot"])
        except (TypeError, ValueError):
          continue
        if slot < 0 or slot in matched_slots:
          continue
        slot_key = (slot, t.get("rtid", t.get("radar_track_id")))
        native_id = XCP_NATIVE_TRACK_ID_BASE + slot
        existing = self.tracks.get(native_id)
        prev_info = prev_slot_state.get(slot_key)
        is_locked = (existing is not None and existing.xcp_active and existing.xcp_slot_key == slot_key) or (prev_info is not None)
        coast_since = 0
        if existing is not None and existing.xcp_active and existing.xcp_slot_key == slot_key:
          coast_since = existing.xcp_coast_since_ns
        elif prev_info is not None:
          coast_since = prev_info[3]
        coast_elapsed_s = max(0.0, (now_ns - coast_since) * 1e-9) if (coast_since > 0 and now_ns > coast_since) else 0.0
        if not _xcp_anchor_native_qualifies(t, is_locked=is_locked, coast_elapsed_s=coast_elapsed_s):
          continue
        if R.XCP_R1_FRESH_ONLY and not _xcp_velocity_fresh(t, now_ns):
          continue
        v_rel_raw = float(t["vRel_mps"])
        v_lead_raw = v_rel_raw + v_ego_now
        if R.XCP_LEAD_TWEAKS and R.XCP_LEAD_SPEED_FLOOR and v_lead_raw < 0.0 and v_ego_now >= XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS:
          v_lead_raw = 0.0
          v_rel_raw = -v_ego_now
        d_pub = float(t["dRel_m"])
        y_pub = float(t["yRel_m"])
        if existing is None:
          seed_v = prev_info[1] if prev_info is not None else v_lead_raw
          seed_a = prev_info[2] if prev_info is not None else 0.0
          existing = R.Track(native_id, seed_v, radar.kalman_params)
          existing.first_seen_ns = now_ns
          if prev_info is not None:
            existing.xcp_var_kf.reset(seed_v, seed_a)
            existing.kf.set_x([[float(seed_v)], [float(seed_a)]])
            existing.cnt = 1
          self.tracks[native_id] = existing
        track = existing
        # Clear any stale hold on a camera-bank track that previously owned this exact slot to prevent duplicates.
        if prev_info is not None and prev_info[0] != native_id:
          prev_tr = self.tracks.get(prev_info[0])
          if prev_tr is not None and not prev_tr.xcp_active:
            prev_tr.xcp_hold_age = -1.0
        kin_poll_ts_int = R._parse_ns_int(t.get("kin_updated_ns"))
        kin_chg_ts_int = R._parse_ns_int(t.get("kin_changed_ns"))
        kin_ts_int = kin_chg_ts_int if kin_chg_ts_int > 0 else kin_poll_ts_int
        kin_sig = (
          (slot_key, kin_chg_ts_int)
          if kin_chg_ts_int > 0
          else (slot_key, t.get("dRel_m"), t.get("vRel_mps"), t.get("ax_mps2"))
        )
        handoff = (not track.xcp_active) or (track.xcp_slot_key != slot_key)
        flat_heartbeat = (
          not handoff
          and kin_sig == track.xcp_kin_sig
          and kin_poll_ts_int > 0
          and track.xcp_last_kin_ts_ns > 0
          and (kin_poll_ts_int - track.xcp_last_kin_ts_ns) >= int(R.XCP_ASSIST_KF_MAX_DT_S * 1e9)
        )
        track.cam_vrel = v_rel_raw
        track.xcp_publishing_fallback = False
        if handoff:
          init_a = prev_info[2] if prev_info is not None else 0.0
          track.xcp_var_kf.reset(v_lead_raw, init_a)
          track.kf.set_x([[float(v_lead_raw)], [float(init_a)]])
          track.xcp_slot_key = slot_key
          track.xcp_kin_sig = kin_sig
          track.xcp_last_kin_ts_ns = max(kin_poll_ts_int, kin_ts_int)
          track.xcp_v_lead = float(v_lead_raw)
          track.xcp_active = True
          track.xcp_lock_ns = now_ns
          track.last_xcp_match = t
          track.update(d_pub, y_pub, v_rel_raw, v_lead_raw, True, False, count=True, hist_d_rel=d_pub)
          if track.cnt == 0:
            track.cnt = 1
        elif kin_sig != track.xcp_kin_sig or flat_heartbeat:
          step_ts_int = kin_poll_ts_int if flat_heartbeat else kin_ts_int
          if step_ts_int > 0 and track.xcp_last_kin_ts_ns > 0 and step_ts_int > track.xcp_last_kin_ts_ns:
            dt_real = max(
              R.XCP_ASSIST_KF_MIN_DT_S,
              min(R.XCP_ASSIST_KF_MAX_DT_S, (step_ts_int - track.xcp_last_kin_ts_ns) * 1e-9),
            )
          else:
            dt_real = R.DT_MDL
          max_neg_step = max(
            R.XCP_ASSIST_MAX_STEP_DV_MPS,
            min(R.XCP_ASSIST_MAX_STEP_DV_CAP_MPS, R.XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt_real),
          )
          vk, ak = track.xcp_var_kf.update(v_lead_raw, dt_real, max_neg_step=max_neg_step)
          track.xcp_kin_sig = kin_sig
          track.xcp_last_kin_ts_ns = step_ts_int
          track.xcp_v_lead = float(v_lead_raw)
          track.xcp_active = True
          track.last_xcp_match = t
          track.update(d_pub, y_pub, v_rel_raw, v_lead_raw, True, True, xcp_kf_state=(vk, ak), count=True, hist_d_rel=d_pub)
        else:
          v_lead_hold = float(track.xcp_v_lead)
          v_rel_hold = v_lead_hold - v_ego_now
          track.xcp_active = True
          track.last_xcp_match = t
          track.update(d_pub, y_pub, v_rel_hold, v_lead_hold, True, False, count=True, hist_d_rel=d_pub)
        track.xcp_speed_applied = True
        track.xcp_hold_age = -1.0
        track.xcp_last_pair_ns = now_ns
        if str(t.get("stage", "")) == "coasting":
          track.xcp_coast_since_ns = coast_since if coast_since > 0 else now_ns
        else:
          track.xcp_coast_since_ns = 0
        active_native_ids.add(native_id)
    for ident in [k for k in self.tracks if k >= XCP_NATIVE_TRACK_ID_BASE and k not in active_native_ids]:
      slot = ident - XCP_NATIVE_TRACK_ID_BASE
      if slot in matched_slots:
        del self.tracks[ident]
        continue
      tr = self.tracks[ident]
      tr.xcp_coast_since_ns = 0
      if tr.xcp_active:
        tr.xcp_hold_vlead = float(tr.xcp_v_lead)
        tr.xcp_hold_d = float(tr.dRel)
        tr.xcp_hold_age = 0.0
        tr.xcp_active = False
        tr.last_xcp_match = None
        tr.xcp_slot_key = None
        tr.xcp_kin_sig = None
        tr.xcp_last_kin_ts_ns = 0
      hold_dt = _advance_hold(tr, now_ns, R.XCP_ANCHOR_HOLD_S)
      if hold_dt is not None:
        v_lead_eff = tr.xcp_hold_vlead
        tr.xcp_hold_d = max(0.0, tr.xcp_hold_d + (v_lead_eff - v_ego_now) * hold_dt)
        tr.kf.set_x([[float(v_lead_eff)], [0.0]])
        tr.update(tr.xcp_hold_d, tr.yRel, v_lead_eff - v_ego_now, v_lead_eff, False, False, count=False, hist_d_rel=tr.xcp_hold_d)
      else:
        del self.tracks[ident]

  def _lead_policy_warm_shadow(self, output, lead_tracks, lead_probs, leads, model_v_ego):
    # R4: run the shadow witness/slow-bound on the raw-camera lead every cycle so their state stays
    # warm (as in the assist-off path); a track publishing the fallback takes their output below.
    raw_output = [
      self._raw_cam_lead(track, lead_probs[index]) if track is not None else lead
      for index, (lead, track) in enumerate(zip(output, lead_tracks, strict=False))
    ]
    shadow = self.camera_witness_shadow.apply(
      raw_output,
      leads,
      self.v_ego,
      model_v_ego,
      lead_probs,
      self.tracks,
      [track.objectStatus if track is not None else 0 for track in lead_tracks],
      [R.weak_lead_distance_ratio(track, leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      [R.weak_lead_contradiction(track, self.camera_ranges[index], leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      self.camera_ranges,
      [R.urgency_v_rel(track) for track in lead_tracks],
    )
    shadow = self.camera_slow_bound_shadow.apply(shadow, leads, self.v_ego, model_v_ego, lead_probs)
    self._shadow_published = list(shadow)


  def _lead_policy_apply_shadow(self, output, lead_tracks):
    if self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_R4_OFF_FALLBACK:
      # R4: an unpaired track publishing the fallback takes the shadow's (assist-off) value
      output = [
        self._shadow_published[index]
        if (lead_tracks[index] is not None and lead_tracks[index].xcp_publishing_fallback
            and self._shadow_published[index] is not None)
        else lead
        for index, lead in enumerate(output)
      ]
    if self.xcp_assist and R.XCP_LEAD_POLICY and R.XCP_R3_CAP_OFF and not R.XCP_ANCHOR_ONLY:
      # R3 cap: in the hold/ramp the published value never ends up LESS closing than the assist-off
      # value; a more-closing off value applies at once. Needs R4's shadow (warmed only while XCP_R4_OFF_FALLBACK
      # is on; with it off _shadow_published stays None and this is a no-op).
      output = [
        self._shadow_published[index]
        if (lead_tracks[index] is not None and lead_tracks[index].xcp_hold_age >= 0.0
            and self._shadow_published[index] is not None
            and float(self._shadow_published[index].get("vRel", float("inf")))
            < float(lead.get("vRel", float("-inf"))) - 1e-9)
        else lead
        for index, lead in enumerate(output)
      ]
    return output
