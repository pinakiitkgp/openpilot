"""Honda Bosch-A XCP fusion from Honda-ATM-Testing-pbm f182881, adapted for decoded telemetry.
Lead policy based on Edward (EdwardApollo), Biscuit-Labs/openpilot PR #283. See LICENSE.md.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Any

import capnp

from openpilot.common.realtime import DT_MDL
from openpilot.nrdr.features.radar import radar_point_status
from openpilot.nrdr.features.radar.radar_camera_slow_bound import CameraSlowBound
from openpilot.nrdr.features.radar.radar_camera_witness import CAMERA_PROB_MIN, RADAR_TO_CAMERA, CameraWitness
from openpilot.nrdr.features.radar.bosch_a_lead_policy import (
  SPEED, ACCEL, NEAR_NEWBORN_BOUND,
  BOSCH_A_LEAD_ACCEL_MIN,
  BoschALeadPolicy,
  HELD_VREL_SLOPE_BOUND_ENABLED,
  HONDA_BOSCH_A_CHALLENGER_STALE_CYCLES,
  HONDA_BOSCH_A_GROSS_DISTANCE_M,
  HONDA_BOSCH_A_GROSS_DISTANCE_STALE_CYCLES,
  held_vrel_active,
  held_vrel_bound,
  in_path_radar_keep,
  urgency_v_rel,
  weak_lead_contradiction,
  weak_lead_distance_ratio,
)
from openpilot.nrdr.features.radar.xcp_tracks import (
  LEAD_EARLY_ENABLED,
  LEAD_EARLY_LANE_M,
  LEAD_EARLY_LANE_SLOPE,
  LEAD_EARLY_MIN_RANGE_M,
  LEAD_EARLY_MIN_S,
  LEAD_EARLY_MIN_V_EGO,
  LEAD_EARLY_RANGE_FRAC,
  LEAD_EARLY_RANGE_M,
  LEAD_EARLY_VISION_PROB,
  LEAD_HOLD_ENABLED,
  LEAD_HOLD_LANE_M,
  LEAD_HOLD_MAX_S,
  LEAD_HOLD_MIN_V_EGO,
  LEAD_HOLD_RANGE_FRAC,
  LEAD_HOLD_RANGE_M,
  LEAD_STAB_VISION_HYST,
  LEAD_STAB_XCP_HYST,
  LEAD_STAB_XCP_LINK_GRACE_S,
  LEAD_STAB_XCP_LINK_KEEP,
  LEAD_STAB_XCP_RELEASED_NO_REENTRY,
  Track,
  XCP_ANCHOR_HOLD_CAM_DV_MPS,
  XCP_ANCHOR_HOLD_S,
  XCP_ASSIST_GLITCH_HOLD_S,
  XCP_ASSIST_GLITCH_LOCK_S,
  XCP_ASSIST_KF_MAX_DT_S,
  XCP_ASSIST_KF_MIN_DT_S,
  XCP_ASSIST_LATCH_GUARD_ACCEL,
  XCP_ASSIST_MAX_DV_MPS,
  XCP_ASSIST_MAX_STEP_DECEL_MPS2,
  XCP_ASSIST_MAX_STEP_DV_CAP_MPS,
  XCP_ASSIST_MAX_STEP_DV_MPS,
  XCP_HIGH_SIDE_NEWBORN,
  XCP_LEAD_SPEED_FLOOR,
  XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS,
  XCP_LEAD_TWEAKS,
  XCP_LEAD_VOTE,
  XCP_NATIVE_GATE,
  XCP_NATIVE_GATE_MIN_CNT,
  XCP_NATIVE_GATE_NOVISION_MIN_D_M,
  XCP_NATIVE_GATE_NOVISION_SLOW_DV_MPS,
  XCP_NATIVE_GATE_NOVISION_SLOW_FRAMES,
  XCP_NATIVE_GATE_NOVISION_STOPPED,
  XCP_NATIVE_GATE_RELEASE,
  XCP_NATIVE_GATE_RELEASE_DD_FRAC,
  XCP_NATIVE_GATE_RELEASE_DD_M,
  XCP_NATIVE_GATE_RELEASE_DV_MPS,
  XCP_NATIVE_GATE_RELEASE_FRAMES,
  XCP_NATIVE_GATE_STOPPED_MPS,
  XCP_NATIVE_GATE_TAKEOVER_DV_MPS,
  XCP_NATIVE_GATE_VISION_MOVING_MPS,
  XCP_NATIVE_GATE_VISION_PROB,
  XCP_NATIVE_TRACK_ID_BASE,
  XCP_R1_FRESH_ONLY,
  XCP_R3_CAP_OFF,
  XCP_R3_HOLD,
  XCP_R3_HOLD_S,
  XCP_R3_RAMP_S,
  XCP_R4_OFF_FALLBACK,
  XCP_RANGE_AUTHORITY,
  XCP_VOTE_AGREE_MPS,
  XCP_VOTE_INPATH_Y_M,
  XCP_VOTE_MARGIN_MPS,
  XCP_VOTE_RESEED_S,
  XCP_VOTE_VISION_PROB,
  XCP_VOTE_VISION_RANGE_FRAC,
  XCP_VOTE_VISION_RANGE_M,
  XCP_VOTE_XCP_RANGE_FRAC,
  XCP_VOTE_XCP_RANGE_M,
  XcpRangeAuthority,
  _advance_hold,
  _parse_ns_int,
  _vision_scorer,
  _xcp_anchor_native_qualifies,
  _xcp_link_keep_ok,
  _xcp_near_release_cond,
  _xcp_release_persist,
  _xcp_target_qualifies,
  _xcp_velocity_fresh,
  get_lead,
  held_vrel_condition,
  track_matches_vision,
  vision_braking_priority,
)


class XcpPolicy(BoschALeadPolicy):
  def _update_honda_bosch_a_preferred_staleness(self, lead_index: int, lead: capnp._DynamicStructReader, lead_prob: float) -> None:
    preferred_id = self.prev_lead_track_ids[lead_index]
    if self.preferred_stale_track_ids[lead_index] != preferred_id:
      self._reset_preferred_stale_evidence(lead_index, preferred_id)
    lead_detection_probability = float(getattr(self.lead_toggles, 'lead_detection_probability', 0.35))
    preferred_track = self.tracks.get(preferred_id)
    if preferred_id < 0 or preferred_track is None or (not self.ready) or (lead_prob <= lead_detection_probability):
      self._reset_preferred_stale_evidence(lead_index, preferred_id)
      return
    strict_match = track_matches_vision(preferred_track, lead, self.v_ego, dist_scale=0.25, dist_floor=5.0, vel_limit=10.0, y_std_scale=1.0, y_floor=1.0)
    relaxed_match = track_matches_vision(preferred_track, lead, self.v_ego, dist_scale=0.4, dist_floor=8.0, vel_limit=13.0, y_std_scale=2.0, y_floor=1.5)
    if relaxed_match:
      self.preferred_challenger_stale_counts[lead_index] = 0
    else:
      score = _vision_scorer(lead, self.v_ego)
      best_track = max(self.tracks.values(), key=score)
      preferred_score = score(preferred_track)
      best_score = score(best_track)
      # A challenger that only scores better (no strict match) must not retire a track the in-path keep holds; a
      # challenger that matches strictly already wins in match_vision_to_track.
      if best_track.identifier != preferred_id and best_score > preferred_score and not in_path_radar_keep(preferred_track, lead):
        self.preferred_challenger_stale_counts[lead_index] += 1
      else:
        self.preferred_challenger_stale_counts[lead_index] = 0
    distance_mismatch = abs(preferred_track.dRel - (lead.x[0] - RADAR_TO_CAMERA))
    if strict_match:
      self.preferred_gross_distance_stale_counts[lead_index] = 0
    elif ((not relaxed_match or preferred_track.vLead <= 3.0 or vision_braking_priority(preferred_track, lead)) and
          (distance_mismatch > HONDA_BOSCH_A_GROSS_DISTANCE_M or
           (not relaxed_match and lead.x[0] - RADAR_TO_CAMERA > preferred_track.dRel)) and
          not in_path_radar_keep(preferred_track, lead)):
      # Gross-distance staleness is exactly "vision disagrees with the track by a lot"; that is the case the
      # in-path keep exists for, so it must not count against the track while the keep conditions hold.
      self.preferred_gross_distance_stale_counts[lead_index] += 1
    else:
      self.preferred_gross_distance_stale_counts[lead_index] = 0
    challenger_stale = self.preferred_challenger_stale_counts[lead_index] >= HONDA_BOSCH_A_CHALLENGER_STALE_CYCLES
    distance_stale = self.preferred_gross_distance_stale_counts[lead_index] >= HONDA_BOSCH_A_GROSS_DISTANCE_STALE_CYCLES
    if challenger_stale or distance_stale:
      self.prev_lead_track_ids[lead_index] = -1
      self._reset_preferred_stale_evidence(lead_index)

  def __init__(self, *, anchor_only: bool):
    super().__init__()
    self.anchor_only = anchor_only
    self._stab_pub = [-1, -1]
    self._xcp_snapshot_now: dict[str, Any] | None = None
    self.xcp_range = XcpRangeAuthority()
    # R4: shadow witness/slow-bound that always see the raw camera lead, so an unpaired track can
    # publish exactly the assist-off value (their state kept warm through the paired stretches).
    self.camera_witness_shadow = CameraWitness()
    self.camera_slow_bound_shadow = CameraSlowBound()
    self._shadow_published: list[dict[str, Any] | None] = [None, None]
    # Bosch hold (leadOne only): the previously published leadOne is the only state the hold may remember
    self.lead_hold_active = False          # this cycle leadOne is a held list track (exposed for logging/tests)
    self.lead_hold_age_s = 0.0             # s since the first cycle without a base lead (exposed for logging/tests)
    self._lead_hold_started_ns = 0         # mono_ns of the first cycle without a base lead; 0 = the clock is not running
    self._last_published_lead_one: dict[str, Any] | None = None  # the previous cycle's published leadOne
    self._last_published_lead_one_ns = 0   # mono_ns of that publication cycle
    # Early confirm (leadOne only): the persistence run of the nearest in-lane list track
    self.lead_early_active = False         # this cycle leadOne is an early-confirmed list track (exposed for logging/tests)
    self._lead_early_id = -1               # track id of the currently tracked nearest in-lane track
    self._lead_early_drel = 0.0            # its dRel at the last tracked cycle (for the continuity prediction)
    self._lead_early_vrel = 0.0            # its vRel at the last tracked cycle
    self._lead_early_last_ns = 0           # mono_ns of the last tracked cycle
    self._lead_early_start_ns = 0          # mono_ns when the current continuous run started; 0 = no run

  @staticmethod
  def _xcp_snapshot_xd(xcp_snapshot: dict[str, Any], key: tuple[Any, Any]) -> float | None:
    """dRel_m of the snapshot target with slot key `key` (same candidate set as the matcher), or None."""
    cands = [t for t in (xcp_snapshot.get("targets") or ()) if isinstance(t, dict)]
    by_id = xcp_snapshot.get("tracks_by_op_id")
    if isinstance(by_id, dict):
      cands += [dt for dt in by_id.values() if isinstance(dt, dict) and dt.get("slot") is not None]
    for t in cands:
      if (t.get("slot"), t.get("rtid", t.get("radar_track_id"))) == key:
        try:
          return float(t["dRel_m"])
        except (KeyError, TypeError, ValueError):
          return None
    return None

  @staticmethod
  def _match_xcp_targets_one_to_one(
    points: dict[int, Any],
    xcp_snapshot: dict[str, Any] | None,
    v_ego: float,
    *,
    anchor_only: bool = False,
    locked_slot_keys: dict[int, tuple[Any, Any]] | None = None,
    release_ids: set[int] | None = None,
    refuse_keys: dict[int, tuple[Any, Any]] | None = None,
    dv_grace_ids: set[int] | None = None,
    link_keep_ids: set[int] | None = None,
    vision_ds: list[float] | None = None,
    prev_vs: dict[int, float] | None = None,
    model_leads: list[tuple[float, float]] | None = None,
    track_ages: dict[int, float] | None = None,
    coast_elapsed_map: dict[int, float] | None = None,
  ) -> dict[int, dict[str, Any]]:
    if xcp_snapshot is None or not points:
      return {}
    targets_raw = [t for t in (xcp_snapshot.get("targets") or ()) if isinstance(t, dict)]
    candidates_list: list[dict[str, Any]] = list(targets_raw)
    seen_keys: set[tuple[Any, Any]] = {
      (t.get("slot"), t.get("rtid", t.get("radar_track_id")))
      for t in candidates_list
      if t.get("slot") is not None
    }
    by_id = xcp_snapshot.get("tracks_by_op_id")
    if isinstance(by_id, dict):
      for tid_str, dt in by_id.items():
        if not isinstance(dt, dict):
          continue
        skey = (dt.get("slot"), dt.get("rtid", dt.get("radar_track_id")))
        if dt.get("slot") is not None and skey in seen_keys:
          continue
        dt_copy = dict(dt)
        if dt_copy.get("op_track_id") is None:
          try:
            dt_copy["op_track_id"] = int(tid_str)
          except (TypeError, ValueError):
            pass
        candidates_list.append(dt_copy)
        if dt_copy.get("slot") is not None:
          seen_keys.add(skey)

    pairs: list[tuple[int, float, int, int]] = []
    for identifier, point in points.items():
      locked_sk = locked_slot_keys.get(identifier) if locked_slot_keys else None
      for ti, t in enumerate(candidates_list):
        ok, cost = _xcp_target_qualifies(
          t, point, v_ego, anchor_only=anchor_only, locked_slot_key=locked_sk,
          hyst_release=None if release_ids is None else identifier in release_ids,
          refuse_key=refuse_keys.get(identifier) if refuse_keys else None, prev_v=prev_vs.get(identifier) if prev_vs else None,
          dv_grace=bool(dv_grace_ids) and identifier in dv_grace_ids,
          model_leads=model_leads, track_age_s=track_ages.get(identifier) if track_ages else None,
          coast_elapsed_s=coast_elapsed_map.get(identifier, 0.0) if coast_elapsed_map else 0.0,
        )
        if (
          not ok
          and LEAD_STAB_XCP_LINK_KEEP
          and link_keep_ids
          and identifier in link_keep_ids
          and locked_sk is not None
          and (t.get("slot"), t.get("rtid", t.get("radar_track_id"))) == locked_sk
          and not (refuse_keys and refuse_keys.get(identifier) == locked_sk)
          and _xcp_link_keep_ok(t, point, vision_ds)
        ):
          ok, cost = True, 1e6  # kept link: last resort, any normally-qualifying target wins
        if not ok:
          continue
        op_tid = t.get("op_track_id")
        try:
          op_confirmed = op_tid is not None and int(op_tid) == int(identifier)
        except (TypeError, ValueError):
          op_confirmed = False
        pairs.append((0 if op_confirmed else 1, cost, int(identifier), ti))
    pairs.sort(key=lambda item: item)

    used_points: set[int] = set()
    used_targets: set[int] = set()
    used_slots: set[Any] = set()
    matched: dict[int, dict[str, Any]] = {}
    for _, _, identifier, ti in pairs:
      if identifier in used_points or ti in used_targets:
        continue
      t = candidates_list[ti]
      slot = t.get("slot")
      if slot is not None and slot in used_slots:
        continue
      used_points.add(identifier)
      used_targets.add(ti)
      if slot is not None:
        used_slots.add(slot)
      matched[identifier] = t
    return matched

  def update_tracks(self, sm, rr, radar, xcp_snapshot, now_ns):
    self.ready = radar.ready
    self.v_ego = radar.v_ego
    self.tracks = radar.tracks
    self._prepare_post_standstill_gate(bool(sm['carState'].standstill))
    fresh = sm.recv_frame['radarTracks'] != self._last_tracks_frame
    self._last_tracks_frame = sm.recv_frame['radarTracks']
    points = {point.trackId: point for point in rr.points}
    statuses = radar_point_status.read(sm)
    prev_slot_state = self._lead_policy_capture_prev_slots()
    for identifier in list(self.tracks):
      if identifier not in points and not (self.anchor_only and identifier >= XCP_NATIVE_TRACK_ID_BASE):
        del self.tracks[identifier]
    if len(sm['modelV2'].leadsV3) < 2:
      self._remember_post_standstill_state(bool(sm['carState'].standstill), False)
    self.now_ns = now_ns
    self._xcp_snapshot_now = xcp_snapshot
    locked_slot_keys = (
      {
        ident: tr.xcp_slot_key
        for ident, tr in self.tracks.items()
        if tr.xcp_active and tr.xcp_slot_key is not None
      }
      if xcp_snapshot is not None
      else None
    )
    vision_ds: list[float] = []
    if xcp_snapshot is not None and (LEAD_STAB_XCP_HYST or LEAD_STAB_XCP_LINK_KEEP):
      vision_ds = [float(ld.x[0]) - RADAR_TO_CAMERA for ld in sm['modelV2'].leadsV3 if float(ld.prob) >= CAMERA_PROB_MIN]
    model_leads: list[tuple[float, float]] = []
    if xcp_snapshot is not None:
      try:
        model_leads = [
          (float(ld.x[0]) - RADAR_TO_CAMERA, float(ld.v[0]) - self.v_ego) for ld in sm['modelV2'].leadsV3 if float(ld.prob) >= CAMERA_PROB_MIN
        ]
      except (AttributeError, IndexError, TypeError, ValueError):
        model_leads = []
    link_keep_ids: set[int] | None = None
    keep_hold_ids: set[int] = set()
    if LEAD_STAB_XCP_LINK_KEEP and xcp_snapshot is not None and locked_slot_keys:
      link_keep_ids = set()
      cands = [t for t in (xcp_snapshot.get("targets") or ()) if isinstance(t, dict)]
      for ident, lk in locked_slot_keys.items():
        tr = self.tracks.get(ident)
        if tr is None:
          continue
        tgt = None
        for t in cands:
          if (t.get("slot"), t.get("rtid", t.get("radar_track_id"))) == lk:
            try:
              if t.get("op_track_id") is not None and int(t["op_track_id"]) == int(ident):
                tr.xcp_link_ns = now_ns
            except (TypeError, ValueError):
              pass
            tgt = t
            break
        if tr.xcp_link_ns > 0 and now_ns - tr.xcp_link_ns <= LEAD_STAB_XCP_LINK_GRACE_S * 1e9:
          link_keep_ids.add(ident)
          if ident in points and tgt is not None and _xcp_link_keep_ok(tgt, points[ident], vision_ds):
            keep_hold_ids.add(ident)  # held by the link: the near-release logic below must not drop it
    release_ids: set[int] | None = None
    refuse_keys: dict[int, tuple[Any, Any]] | None = None
    if LEAD_STAB_XCP_HYST and xcp_snapshot is not None:
      release_ids = set()
      if LEAD_STAB_XCP_RELEASED_NO_REENTRY:
        refuse_keys = {}
        for ident, tr in self.tracks.items():
          if tr.xcp_released_key is None:
            continue
          xd_rel = self._xcp_snapshot_xd(xcp_snapshot, tr.xcp_released_key)
          cond = False
          if xd_rel is not None and ident in points:
            cond = _xcp_near_release_cond(xd_rel, float(points[ident].dRel), vision_ds)
          if cond:
            refuse_keys[ident] = tr.xcp_released_key
          else:
            tr.xcp_released_key = None  # first frame the condition is false (or target/point gone)
      for ident, tr in self.tracks.items():
        lm = tr.last_xcp_match
        if not (tr.xcp_active and tr.xcp_slot_key is not None and lm is not None and ident in points):
          tr.xcp_rel_since_ns = 0
          continue
        try:
          cond = _xcp_near_release_cond(float(lm["dRel_m"]), float(points[ident].dRel), vision_ds)
        except (KeyError, TypeError, ValueError):
          cond = False
        if ident in keep_hold_ids:
          tr.xcp_rel_since_ns = 0
          continue
        if _xcp_release_persist(tr, cond, now_ns):
          release_ids.add(ident)
          if LEAD_STAB_XCP_RELEASED_NO_REENTRY and refuse_keys is not None:
            tr.xcp_released_key = tr.xcp_slot_key
            refuse_keys[ident] = tr.xcp_slot_key
    dv_grace_ids = {
      ident
      for ident, tr in self.tracks.items()
      if tr.xcp_active
      and tr.xcp_lock_ns > 0
      and now_ns - tr.xcp_lock_ns >= XCP_ASSIST_GLITCH_LOCK_S * 1e9
      and (tr.xcp_dv_onset_ns == 0 or now_ns - tr.xcp_dv_onset_ns <= XCP_ASSIST_GLITCH_HOLD_S * 1e9)
    }
    matches = (
      self._match_xcp_targets_one_to_one(
        points, xcp_snapshot, self.v_ego, anchor_only=self.anchor_only, locked_slot_keys=locked_slot_keys, release_ids=release_ids, refuse_keys=refuse_keys,
        dv_grace_ids=dv_grace_ids, link_keep_ids=link_keep_ids, vision_ds=vision_ds,
        prev_vs=self._lead_policy_prev_vs(), model_leads=model_leads,
        track_ages=self._lead_policy_track_ages(points, now_ns),
        coast_elapsed_map=self._lead_policy_coast_elapsed_map(now_ns),
      )
      if xcp_snapshot is not None
      else {}
    )
    for identifier, point in points.items():
      v_lead_base = float(point.vRel + radar.v_ego_hist[0])
      measured_base = bool(point.deprecated.measured and fresh)
      leads_v3 = sm['modelV2'].leadsV3
      # lead vote: the vision reference is the slot-0 model lead; None when the lead list is empty (tests)
      vote_vrel = self._xcp_lead_vote_vrel(float(point.dRel), float(point.vRel), leads_v3[0] if len(leads_v3) > 0 else None, now_ns, point.trackId)
      vote_vlead_base = vote_vrel + float(radar.v_ego_hist[0])
      existing_track = self.tracks.get(identifier)
      if (XCP_LEAD_VOTE and existing_track is not None and not existing_track.vote_reseeded
          and existing_track.first_seen_ns > 0
          and now_ns - existing_track.first_seen_ns < int(XCP_VOTE_RESEED_S * 1e9)
          and math.isfinite(vote_vrel) and vote_vrel > float(point.vRel) + 1e-9):
        # lead vote: the vote bounded this cycle's measurement of a track younger than XCP_VOTE_RESEED_S:
        # re-seed base_kf and the main kf (both seeded (v_lead, 0.0) at Track init) at the bounded speed
        # with zero acceleration, once per track, so the creation-seed step is not read as a lead deceleration.
        existing_track.base_kf.set_x([[float(vote_vlead_base)], [0.0]])
        existing_track.kf.set_x([[float(vote_vlead_base)], [0.0]])
        existing_track.vote_reseeded = True
      track = self._lead_policy_update_track(identifier, point, radar, now_ns, matches, existing_track, v_lead_base, measured_base,
                                             vote_vrel, vote_vlead_base)
      track.cam_vrel = vote_vrel if track.xcp_publishing_fallback else float(point.vRel)  # lead vote: the R4 shadow publishes this as vRel
      track.direct = bool(point.deprecated.measured)
      if not track.direct:
        # A range-based coast can close faster than its frozen velocity filter.
        track.vLeadK = min(track.vLeadK, track.vLead)
      if track.direct:
        track.last_direct_vrel = float(point.vRel)
        track.direct_age = 0
      else:
        track.direct_age += 1
      track.held_vrel_cycles = track.held_vrel_cycles + 1 if held_vrel_condition(track) else 0
      track.age_cycles += 1
      self.tracks[identifier].objectStatus = statuses.get(identifier, 0)
    self._lead_policy_sync_native_xcp_tracks(xcp_snapshot, matches, radar, now_ns, prev_slot_state)

  def leads(self, sm, radar, model_v_ego):
    leads = sm['modelV2'].leadsV3
    for index in range(2):
      self._update_honda_bosch_a_preferred_staleness(index, leads[index], radar.lead_prob_filters[index].x)
      self.camera_ranges[index].append(float(leads[index].x[0]) if leads[index].prob >= CAMERA_PROB_MIN else math.nan)
    lead_candidates = self._lead_policy_candidates(leads, model_v_ego)
    self._lead_policy_note_v_ego()
    gated = [self._lead_policy_native_gate(lead_candidates, leads[index], model_v_ego, self.prev_lead_track_ids[index], index) for index in range(2)]
    output = [
      get_lead(
        self.v_ego,
        self.ready,
        gated[index],
        leads[index],
        model_v_ego,
        self.lead_toggles,
        low_speed_override=index == 0,
        lead_prob=radar.lead_prob_filters[index].x,
        preferred_track_id=self.prev_lead_track_ids[index],
        vision_state=self.vision_state,
        preferred_hyst=LEAD_STAB_VISION_HYST and self._stab_pub[index] == self.prev_lead_track_ids[index] >= 0,
      )
      for index in range(2)
    ]
    now_ns = self.now_ns
    # before the later stages: a held lead is a list lead to them
    self._apply_lead_hold(sm, radar, output, now_ns, frozenset(lead_candidates.keys() - gated[0].keys()))
    output[0] = self._filter_post_standstill_lead(output[0])
    lead_probs = [radar.lead_prob_filters[index].x for index in range(2)]
    lead_tracks = [self.tracks.get(int(lead.get('radarTrackId', -1))) if lead.get('present', False) and lead.get('radar', False)
                   else None for lead in output]
    if XCP_R4_OFF_FALLBACK:
      self._lead_policy_warm_shadow(output, lead_tracks, lead_probs, leads, model_v_ego)
    if HELD_VREL_SLOPE_BOUND_ENABLED:
      # Before the witness stages see the lead; track.vRel stays raw (the witness's camera_contradiction reads it).
      output = [held_vrel_bound(lead, track) if held_vrel_active(track) else lead for lead, track in zip(output, lead_tracks, strict=False)]  # ty: ignore[invalid-argument-type]
    urgent_v_rels = [urgency_v_rel(track) for track in lead_tracks]
    output = self.camera_witness.apply(
      output,
      leads,
      self.v_ego,
      model_v_ego,
      lead_probs,
      self.tracks,
      [track.objectStatus if track is not None else 0 for track in lead_tracks],
      [weak_lead_distance_ratio(track, leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      [weak_lead_contradiction(track, self.camera_ranges[index], leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      self.camera_ranges,
      urgent_v_rels,
    )
    output = self.camera_slow_bound.apply(output, leads, self.v_ego, model_v_ego, lead_probs)
    output = self._lead_policy_apply_shadow(output, lead_tracks)
    if NEAR_NEWBORN_BOUND:
      output = self.near_newborn_bound.apply(output, leads, self.tracks, lead_probs, float(self.lead_toggles.lead_detection_probability),
                                             self.v_ego, model_v_ego)
    if XCP_RANGE_AUTHORITY:
      output = self.xcp_range.apply(output, self.tracks, self._xcp_snapshot_now, float(radar.v_ego_hist[0]), leads, model_v_ego)
    self._stab_pub = [int(ld.get('radarTrackId', -1)) if ld.get('present', False) and ld.get('radar', False) else -1 for ld in output]
    for index, lead in enumerate(output):
      if lead.get('present', False) and lead.get('radar', False):
        identifier = int(lead.get('radarTrackId', -1))
        if identifier != self.prev_lead_track_ids[index]:
          self._reset_preferred_stale_evidence(index, identifier)
        self.prev_lead_track_ids[index] = identifier
      elif not lead.get('present', False) or self.prev_lead_track_ids[index] not in self.tracks:
        self.prev_lead_track_ids[index] = -1
        self._reset_preferred_stale_evidence(index)
    self._remember_post_standstill_state(bool(sm['carState'].standstill), bool(output[0].get('present', False)))
    if LEAD_HOLD_ENABLED:
      # the Bosch hold may only remember the PUBLISHED leadOne (after every stage), from the last cycle
      self._last_published_lead_one = output[0]
      self._last_published_lead_one_ns = now_ns
    return output

  def _raw_cam_lead(self, track: Track, lead_prob: float) -> dict[str, Any]:
    """R4: the assist-off lead dict for this track: the raw camera vRel and the camera-KF
    vLeadK/aLeadK (base_kf tracks the camera speed, as the off path's KF does)."""
    lead = track.get_RadarState(lead_prob)
    if track.base_cnt > 0:
      cam_vlead = float(track.base_kf.x[SPEED][0])
      cam_alead = float(track.base_kf.x[ACCEL][0])
    else:
      cam_vlead = track.cam_vrel + self.v_ego
      cam_alead = 0.0
    if XCP_LEAD_VOTE:
      # lead vote: the unpaired shadow's published aLeadK takes the main filter's published clamp
      # (BOSCH_A_LEAD_ACCEL_MIN, the Track.update clamp below); base_kf itself is not clamped.
      cam_alead = max(cam_alead, BOSCH_A_LEAD_ACCEL_MIN)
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
    target = d_rel + RADAR_TO_CAMERA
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
    if LEAD_EARLY_ENABLED:
      self._update_lead_early_tracker(sm, now_ns)  # the persistence clock runs every cycle
    base = output[0]
    if base.get('present', False):
      self.lead_hold_age_s = 0.0
      self._lead_hold_started_ns = 0
      return
    if LEAD_HOLD_ENABLED:
      # no base lead this cycle: the hold clock starts (or runs) from the first such cycle
      if self._lead_hold_started_ns == 0:
        self._lead_hold_started_ns = now_ns
      elapsed_ns = now_ns - self._lead_hold_started_ns
      self.lead_hold_age_s = elapsed_ns * 1e-9
      prev = self._last_published_lead_one
      track: Track | None = None
      if (prev is not None and prev.get('present', False) and prev.get('radar', False)
          and elapsed_ns <= int(LEAD_HOLD_MAX_S * 1e9)
          and self.v_ego >= LEAD_HOLD_MIN_V_EGO):
        candidate = self.tracks.get(int(prev.get('radarTrackId', -1)))
        if candidate is not None and self.anchor_only and not (candidate.xcp_active or 0.0 <= candidate.xcp_hold_age < XCP_ANCHOR_HOLD_S):
          candidate = None
        if candidate is not None and candidate.identifier in gate_rejected:
          candidate = None
        if candidate is not None:
          dt_s = max(0.0, (now_ns - self._last_published_lead_one_ns) * 1e-9)
          prev_drel = float(prev.get('dRel', 0.0))
          predicted_drel = prev_drel + float(prev.get('vRel', 0.0)) * dt_s
          range_gate = max(LEAD_HOLD_RANGE_M, LEAD_HOLD_RANGE_FRAC * prev_drel)
          if abs(candidate.dRel - predicted_drel) <= range_gate:
            path_left = self._path_left_at(getattr(sm['modelV2'], 'position', None), candidate.dRel)
            if path_left is not None and abs(candidate.yRel - path_left) < LEAD_HOLD_LANE_M:
              track = candidate
      if track is not None:
        output[0] = track.get_RadarState(radar.lead_prob_filters[0].x)
        self.lead_hold_active = True
        return
      # released: the base result stands, and the hold cannot restart until a base lead is present again
      self._last_published_lead_one = None
      self._lead_hold_started_ns = 0
      self.lead_hold_age_s = 0.0
    if LEAD_EARLY_ENABLED:
      self._apply_lead_early(sm, radar, output, now_ns, gate_rejected)

  def _nearest_early_candidate(self, sm) -> Track | None:
    """Early-confirm condition 1: the nearest list track with dRel >= LEAD_EARLY_MIN_RANGE_M in the
    widened lane. None if the model path is missing or shorter than a track's range."""
    position = getattr(sm['modelV2'], 'position', None)
    best: Track | None = None
    for track in self.tracks.values():
      if self.anchor_only and not track.xcp_active:
        continue
      if track.dRel < LEAD_EARLY_MIN_RANGE_M:
        continue
      path_left = self._path_left_at(position, track.dRel)
      if path_left is None:
        continue
      if abs(track.yRel - path_left) < LEAD_EARLY_LANE_M + LEAD_EARLY_LANE_SLOPE * track.dRel:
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
      range_gate = max(LEAD_HOLD_RANGE_M, LEAD_HOLD_RANGE_FRAC * self._lead_early_drel)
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
    if self._lead_early_start_ns <= 0 or (now_ns - self._lead_early_start_ns) < int(LEAD_EARLY_MIN_S * 1e9):
      return
    if self.v_ego < LEAD_EARLY_MIN_V_EGO:
      return
    candidate = self.tracks.get(self._lead_early_id)
    if candidate is None or candidate.identifier in gate_rejected:
      return
    range_gate = max(LEAD_EARLY_RANGE_M, LEAD_EARLY_RANGE_FRAC * candidate.dRel)
    tagged = False
    for slot in (0, 1):
      lead = sm['modelV2'].leadsV3[slot]
      if float(lead.prob) > LEAD_EARLY_VISION_PROB and abs(float(lead.x[0]) - RADAR_TO_CAMERA - candidate.dRel) <= range_gate:
        tagged = True
        break
    if not tagged:
      return
    output[0] = candidate.get_RadarState(radar.lead_prob_filters[0].x)
    self.lead_early_active = True

  def _lead_policy_track_ages(self, points: dict[int, Any], now_ns: int) -> dict[int, float]:
    """Age in seconds per point id for T1d newborn check (0.0 for unseen tracks, inf if first_seen_ns unknown)."""
    if not (XCP_LEAD_TWEAKS and XCP_HIGH_SIDE_NEWBORN):
      return {}
    out: dict[int, float] = {}
    for ident in points:
      tr = self.tracks.get(ident)
      if tr is None:
        out[ident] = 0.0
      elif tr.first_seen_ns > 0:
        out[ident] = max(0.0, (now_ns - tr.first_seen_ns) * 1e-9)
      else:
        out[ident] = math.inf
    return out

  def _lead_policy_candidates(self, leads, model_v_ego: float) -> dict[int, Track]:
    """Anchor-only mode: expose only XCP-active tracks or 1 s held tracks bounded by camera speed to get_lead."""
    if not (self.anchor_only):
      return self.tracks
    cam_vleads = [
      self.v_ego + float(ld.v[0]) - model_v_ego
      for ld in leads
      if float(ld.prob) >= CAMERA_PROB_MIN
    ]
    cam_floor = min(cam_vleads) + XCP_ANCHOR_HOLD_CAM_DV_MPS if cam_vleads else -math.inf
    return {
      ident: tr for ident, tr in self.tracks.items()
      if tr.xcp_active or (0.0 <= tr.xcp_hold_age < XCP_ANCHOR_HOLD_S and tr.vLead <= cam_floor)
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
          vis_d = float(lead_msg.x[0]) - RADAR_TO_CAMERA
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
    if not XCP_LEAD_VOTE or not math.isfinite(v_rel):
      return v_rel
    ref_a: float | None = None
    if vlead is not None and float(vlead.prob) >= XCP_VOTE_VISION_PROB and abs(float(vlead.x[0]) - d_rel) <= max(XCP_VOTE_VISION_RANGE_M,
                                                                                                          XCP_VOTE_VISION_RANGE_FRAC * d_rel):
      ref_a = float(vlead.v[0]) - self.v_ego
    ref_b: float | None = None
    best_dd = float("inf")
    snap = self._xcp_snapshot_now  # this cycle's snapshot (age-gated at now_ns), the one the pairing uses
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
        same = op is not None or dd <= XCP_VOTE_XCP_RANGE_M + XCP_VOTE_XCP_RANGE_FRAC * d_rel
        if same and abs(ty) <= XCP_VOTE_INPATH_Y_M and dd < best_dd:
          best_dd = dd
          ref_b = tv
    if ref_a is None or ref_b is None:
      return v_rel
    if abs(ref_a - ref_b) > XCP_VOTE_AGREE_MPS:
      return v_rel
    return max(v_rel, min(ref_a, ref_b) - XCP_VOTE_MARGIN_MPS)

  def _lead_policy_update_track(self, identifier, point, radar, now_ns, matches, existing_track, v_lead_base, measured_base, vote_vrel, vote_vlead_base):
    if existing_track is None:
      existing_track = Track(identifier, vote_vlead_base, radar.kalman_params)  # lead vote: bounded seed
      existing_track.first_seen_ns = now_ns
      self.tracks[identifier] = existing_track
    track = existing_track
    xcp_match = matches.get(identifier)
    # R1: a target dictates speed only while its velocity read is fresh; otherwise unpaired for speed.
    if xcp_match is not None and XCP_R1_FRESH_ONLY and not _xcp_velocity_fresh(xcp_match, now_ns):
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
      d_pub = float(xcp_match["dRel_m"]) if XCP_RANGE_AUTHORITY else float(point.dRel)  # XCP owns dRel on a matched lead
      if (not track.xcp_active) or (track.xcp_slot_key != slot_key):
        track.xcp_rel_since_ns = 0
        if track.xcp_released_key != slot_key:
          track.xcp_released_key = None
        track.xcp_lock_ns = now_ns
        track.xcp_dv_onset_ns = 0
      else:
        dv_bank_closer = v_rel_raw - float(point.vRel)
        if dv_bank_closer <= 0.5 * XCP_ASSIST_MAX_DV_MPS:
          track.xcp_dv_onset_ns = 0
        elif dv_bank_closer > XCP_ASSIST_MAX_DV_MPS and track.xcp_dv_onset_ns == 0:
          track.xcp_dv_onset_ns = now_ns
      kin_poll_ts_int = _parse_ns_int(xcp_match.get("kin_updated_ns"))
      kin_chg_ts_int = _parse_ns_int(xcp_match.get("kin_changed_ns"))
      kin_ts_int = kin_chg_ts_int if kin_chg_ts_int > 0 else kin_poll_ts_int
      kin_sig = (
        (slot_key, kin_chg_ts_int)
        if kin_chg_ts_int > 0
        else (slot_key, xcp_match.get("dRel_m"), xcp_match.get("vRel_mps"), xcp_match.get("ax_mps2"))
      )
      v_lead_raw = v_rel_raw + float(radar.v_ego_hist[0])
      if XCP_LEAD_TWEAKS and XCP_LEAD_SPEED_FLOOR and v_lead_raw < 0.0 and float(radar.v_ego_hist[0]) >= XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS:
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
        and (kin_poll_ts_int - track.xcp_last_kin_ts_ns) >= int(XCP_ASSIST_KF_MAX_DT_S * 1e9)
      )
      if handoff:
        init_a = float(track.base_kf.x[ACCEL][0]) if (track.cnt > 0 and not self.anchor_only) else 0.0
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
            XCP_ASSIST_KF_MIN_DT_S,
            min(XCP_ASSIST_KF_MAX_DT_S, (step_ts_int - track.xcp_last_kin_ts_ns) * 1e-9),
          )
        else:
          dt_real = DT_MDL
        max_neg_step = max(
          XCP_ASSIST_MAX_STEP_DV_MPS,
          min(XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt_real),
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
      a_base = float(track.base_kf.x[ACCEL][0]) if track.base_cnt > 0 else 0.0
      if a_base > -2.0 and track.aLeadK <= -2.0:
        track.aLeadK = XCP_ASSIST_LATCH_GUARD_ACCEL
    else:
      just_lost = track.xcp_active
      track.xcp_coast_since_ns = 0
      hold_enabled = self.anchor_only or XCP_R3_HOLD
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
      hold_limit = XCP_ANCHOR_HOLD_S if self.anchor_only else (XCP_R3_HOLD_S + XCP_R3_RAMP_S)
      hold_dt = _advance_hold(track, now_ns, hold_limit) if hold_enabled else None
      if hold_dt is not None:
        v_ego_now = float(radar.v_ego_hist[0])
        if self.anchor_only:
          v_lead_eff = track.xcp_hold_vlead
          track.xcp_hold_d = max(0.0, track.xcp_hold_d + (v_lead_eff - v_ego_now) * hold_dt)
          track.kf.set_x([[float(v_lead_eff)], [0.0]])
          track.update(track.xcp_hold_d, point.yRel, v_lead_eff - v_ego_now, v_lead_eff,
                       measured_base, False, count=measured_base, hist_d_rel=point.dRel)
        else:
          if track.xcp_hold_age < XCP_R3_HOLD_S:
            v_lead_eff = track.xcp_hold_vlead
          else:
            frac = (track.xcp_hold_age - XCP_R3_HOLD_S) / XCP_R3_RAMP_S
            v_lead_eff = track.xcp_hold_vlead * (1.0 - frac) + v_lead_base * frac
          a_base = float(track.base_kf.x[ACCEL][0]) if track.base_cnt > 0 else 0.0
          track.kf.set_x([[float(v_lead_eff)], [a_base]])
          track.update(point.dRel, point.yRel, v_lead_eff - v_ego_now, v_lead_eff,
                       measured_base, False, count=measured_base)
      else:
        track.xcp_hold_age = -1.0
        track.xcp_active = False
        track.xcp_publishing_fallback = True
        if just_lost and not XCP_R3_HOLD:
          # the current assist's drop: reset the KF to the camera state, no measurement update
          track.kf.set_x([[float(track.base_kf.x[SPEED][0])], [float(track.base_kf.x[ACCEL][0])]])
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
    if not (self.anchor_only):
      return {}
    out: dict[int, float] = {}
    for ident, tr in self.tracks.items():
      if tr.xcp_active and tr.xcp_coast_since_ns > 0 and now_ns > tr.xcp_coast_since_ns:
        out[ident] = (now_ns - tr.xcp_coast_since_ns) * 1e-9
    return out

  def _lead_policy_capture_prev_slots(self) -> dict[tuple[Any, Any], tuple[int, float, float, int]]:
    """Snapshot active slot_key -> (owner_id, xcp_v_lead, aLeadK, coast_since_ns) before camera-bank updates."""
    if not (self.anchor_only):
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
    if not (self.anchor_only):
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
        if XCP_R1_FRESH_ONLY and not _xcp_velocity_fresh(t, now_ns):
          continue
        v_rel_raw = float(t["vRel_mps"])
        v_lead_raw = v_rel_raw + v_ego_now
        if XCP_LEAD_TWEAKS and XCP_LEAD_SPEED_FLOOR and v_lead_raw < 0.0 and v_ego_now >= XCP_LEAD_SPEED_FLOOR_MIN_V_EGO_MPS:
          v_lead_raw = 0.0
          v_rel_raw = -v_ego_now
        d_pub = float(t["dRel_m"])
        y_pub = float(t["yRel_m"])
        if existing is None:
          seed_v = prev_info[1] if prev_info is not None else v_lead_raw
          seed_a = prev_info[2] if prev_info is not None else 0.0
          existing = Track(native_id, seed_v, radar.kalman_params)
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
        kin_poll_ts_int = _parse_ns_int(t.get("kin_updated_ns"))
        kin_chg_ts_int = _parse_ns_int(t.get("kin_changed_ns"))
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
          and (kin_poll_ts_int - track.xcp_last_kin_ts_ns) >= int(XCP_ASSIST_KF_MAX_DT_S * 1e9)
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
              XCP_ASSIST_KF_MIN_DT_S,
              min(XCP_ASSIST_KF_MAX_DT_S, (step_ts_int - track.xcp_last_kin_ts_ns) * 1e-9),
            )
          else:
            dt_real = DT_MDL
          max_neg_step = max(
            XCP_ASSIST_MAX_STEP_DV_MPS,
            min(XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt_real),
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
      hold_dt = _advance_hold(tr, now_ns, XCP_ANCHOR_HOLD_S)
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
      [weak_lead_distance_ratio(track, leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      [weak_lead_contradiction(track, self.camera_ranges[index], leads[index], model_v_ego) if track is not None else 0.0
       for index, track in enumerate(lead_tracks)],
      self.camera_ranges,
      [urgency_v_rel(track) for track in lead_tracks],
    )
    shadow = self.camera_slow_bound_shadow.apply(shadow, leads, self.v_ego, model_v_ego, lead_probs)
    self._shadow_published = list(shadow)


  def _lead_policy_apply_shadow(self, output, lead_tracks):
    if XCP_R4_OFF_FALLBACK:
      # R4: an unpaired track publishing the fallback takes the shadow's (assist-off) value
      output = [
        self._shadow_published[index]
        if (lead_tracks[index] is not None and lead_tracks[index].xcp_publishing_fallback
            and self._shadow_published[index] is not None)
        else lead
        for index, lead in enumerate(output)
      ]
    if XCP_R3_CAP_OFF and not self.anchor_only:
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
