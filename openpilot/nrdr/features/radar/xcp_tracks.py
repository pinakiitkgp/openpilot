"""Honda Bosch-A XCP fusion from Honda-ATM-Testing-pbm f182881, adapted for decoded telemetry.
Lead policy based on Edward (EdwardApollo), Biscuit-Labs/openpilot PR #283. See LICENSE.md.
"""
from __future__ import annotations

import math
from collections import deque
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any

import capnp

from openpilot.common.realtime import DT_MDL
from openpilot.common.simple_kalman import KF1D
from openpilot.nrdr.features.radar.radar_camera_witness import (RADAR_TO_CAMERA, range_slope, urgent)

from openpilot.nrdr.features.radar.bosch_a_lead_policy import (
  SPEED, ACCEL, Track as BoschTrack,
  BOSCH_A_LEAD_ACCEL_MIN,
  BOSCH_A_LEAD_ACCEL_TAU_MIN,
  HELD_VREL_CLOSING,
  HELD_VREL_DISAGREE,
  HELD_VREL_MIN_D,
  HELD_VREL_SLOPE_MIN,
  HONDA_BOSCH_A_LOW_SPEED_MIN_COUNT,
  KEEP_Y_MAX,
  _LEAD_ACCEL_TAU,
  get_RadarState_from_vision,
  honda_bosch_a_low_speed_radar_lead_sane,
  in_path_radar_keep,
  urgency_v_rel,
)

if TYPE_CHECKING:
  from openpilot.selfdrive.controls.radard import KalmanParams


XCP_ASSIST_MAX_SNAPSHOT_AGE_NS = 200_000_000
XCP_ASSIST_MAX_FUTURE_SKEW_NS = 60_000_000
XCP_ASSIST_MAX_KIN_AGE_MS = 200.0
XCP_ASSIST_MIN_AGE = 5
XCP_ASSIST_HOLD_FRAMES = 0
XCP_ASSIST_MAX_DY_M = 1.2
XCP_ASSIST_SCALE_ALIAS_MIN_D_M = 28.0
XCP_ASSIST_SCALE_ALIAS_MAX_DY_M = 0.75
XCP_ASSIST_MAX_DV_MPS = 3.0
XCP_ASSIST_LOCKED_CLOSING_MAX_DV_MPS = 8.0
XCP_ASSIST_LOCKED_CLOSING_MAX_DY_M = 1.0
XCP_ASSIST_LOCKED_CLOSING_MAX_ABS_Y_M = 1.5
XCP_ASSIST_LOCKED_CLOSING_MIN_DD_M = 3.0
XCP_ASSIST_LOCKED_CLOSING_DD_RATIO = 0.12
XCP_ASSIST_LOCKED_CLOSING_MIN_VREL_MPS = -1.0
XCP_ASSIST_LOCKED_MIN_VLEAD_MPS = -0.5
# Bank-glitch grace (C-015, replay evidence only): a locked XCP match that has been held >= LOCK_S keeps assisting for HOLD_S after the
# bank first reads MORE closing than XCP by > XCP_ASSIST_MAX_DV_MPS (up to the locked-closing 8 m/s, range gap up to MAX_DD_M), instead of
# being dropped at once and reseeded from the glitching bank KF (that reseed pinned aLeadK at -3.0 for 0.55 s on 0000011f seg 13; it does
# NOT cover 0000011a seg 4, where XCP was lost before the gate). After HOLD_S the plain dv gate resumes, so a bank that persists wins; the
# worst delay on a real lead brake that only the bank sees is HOLD_S. Nothing is deleted or coasted. Needs fresh XCP (kin-age gate above)
# on the same slot; otherwise unchanged.
XCP_ASSIST_GLITCH_LOCK_S = 1.0
XCP_ASSIST_GLITCH_HOLD_S = 0.5
XCP_ASSIST_GLITCH_MAX_DD_M = 8.0
XCP_ASSIST_KF_JERK_Q_OVER_R = 30.0
XCP_ASSIST_KF_MIN_DT_S = 0.02
XCP_ASSIST_KF_MAX_DT_S = 0.20
XCP_ASSIST_MAX_STEP_DV_MPS = 0.15
XCP_ASSIST_MAX_STEP_DECEL_MPS2 = 7.0
XCP_ASSIST_MAX_STEP_DV_CAP_MPS = 0.85
XCP_ASSIST_LATCH_GUARD_ACCEL = -1.95
XCP_TRAILER_OFFSET_M = 434.0 / 128.0


def snapshot_from_message(x: Any, snap_ts_ns: int, *, anchor_only: bool) -> dict[str, Any]:
  """Convert a Cereal XcpRadar struct into the snapshot dict expected by BoschALeadPolicy."""
  tracks_by_op_id: dict[str, dict[str, Any]] = {}
  targets: list[dict[str, Any]] = []
  for s in x.targets:
    if not s.kinUpdatedNs or snap_ts_ns - s.latUpdatedNs > 600_000_000 or s.flags & 0x20:
      continue
    age_ms = max(float(s.kinAgeMs), (snap_ts_ns - s.kinUpdatedNs) * 1e-6)
    if age_ms > (XCP_ANCHOR_MAX_KIN_AGE_MS if anchor_only else XCP_ASSIST_MAX_KIN_AGE_MS):
      continue
    stage_s = str(s.stage)
    stage_ok = stage_s in ("measured", "stale", "coasting") if anchor_only else (stage_s == "measured")
    if not stage_ok or bool(s.ghost) or int(s.latUpdatedNs) <= 0:
      continue
    # An emptied radar slot (range, speed and accel all exactly zero) is not a target; the logger drops these too.
    if float(s.dRelM) == 0.0 and float(s.vRelMps) == 0.0 and float(s.axMps2) == 0.0:
      continue
    op_tid_raw = int(s.opTrackId)
    op_tid = op_tid_raw if op_tid_raw >= 0 else None
    entry = {
      "slot": int(s.slot),
      "rtid": int(s.radarTrackId),
      "age": int(s.age),
      "stage": stage_s,
      "ghost": bool(s.ghost),
      "flags": int(s.flags),
      "dRel_m": float(s.dRelM),
      "yRel_m": float(s.yRelM),
      "vRel_mps": float(s.vRelMps),
      "ax_mps2": float(s.axMps2),
      "kin_age_ms": age_ms,
      "kin_updated_ns": int(s.kinUpdatedNs),
      "kin_changed_ns": int(s.kinChangedNs),
      "kin_value_changes": int(s.kinValueChanges),
      "lat_valid": True,
      "trust_accel": bool(s.trustAccel),
      "op_track_id": op_tid,
    }
    targets.append(entry)
    if op_tid is not None and stage_s == "measured":
      tracks_by_op_id[str(op_tid)] = {k: v for k, v in entry.items() if k != "op_track_id"}
  return {
    "mono_ns": int(x.monoNs),
    "tracks_by_op_id": tracks_by_op_id,
    "targets": targets,
  }


# XCP range authority (replay only, not road tested; requires per-mode opt-in).
# The 0x280-0x2FF "radar" tracks are the CAMERA object list; XCP is the only independent radar. Replay of two real routes (xcp_array_b_20hz
# against the logged camera list, median camera-minus-XCP dRel): route A (CR-V) -1.1 m at 20-40 m, -3.1 at 40-60, -4.5 at 60-80; route B (Civic)
# -2.1, -3.2, -13.0, while vision reads about +1 to +2 m long. The camera list under-reads range, growing with range, so a lead matched to
# an XCP target that passes the existing gates now publishes the XCP dRel (vRel was already XCP). yRel, lead identity and the in-lane
# decision stay with the camera list / vision, and the track's range history stays on the camera series (an XCP step in it would feed the
# range-slope witnesses). Nothing is deleted or coasted (D-041/D-042).
#   XCP_RANGE_BLEND_FRAMES: on any change of distance source (camera list / XCP / vision) the published dRel moves from its last value to the new
#     source over this many radard cycles (10 = 0.5 s), tracking the new source every cycle, never frozen. Only dRel is blended.
#   Bridge: the lead's XCP-matched camera track vanishes (or the lead would flip to vision) while the same XCP slot still passes the gates
#     (measured, not ghost, kin age, age, |dy| to the last published yRel, in lane) AND the vision lead's dRel agrees with the XCP dRel within
#     max(XCP_BRIDGE_VISION_ABS_M, XCP_BRIDGE_VISION_FRAC * dRel): keep publishing a radar lead from XCP (yRel from XCP). The XCP Doppler KF
#     state is carried over, never reseeded from the bank (C-015). Without vision agreement nothing new happens; XCP never creates a lead.
XCP_RANGE_AUTHORITY: bool = True
XCP_RANGE_BLEND_FRAMES = 10
XCP_RANGE_FARTHER_STEP_BLEND_M = 3.5  # Biscuit-Labs #441, sudden increases on an established XCP source
XCP_MIN_PUBLISHED_D_M = 0.1  # floor of the published dRel on the XCP-authority path (m); a published lead distance is never negative
#   XCP_BLEND_SKIP_NEARER (replay-only variant, default False = the blend above unchanged): a handoff whose new source reads NEARER than the
#     currently published dRel by more than XCP_BLEND_SKIP_MARGIN_M jumps to the new source at once (the blend would delay the planner seeing
#     the closer lead by up to 0.5 s); farther or near-equal handoffs keep the blend.
XCP_BLEND_SKIP_NEARER: bool = False
XCP_BLEND_SKIP_MARGIN_M = 0.5
#   XCP_LOWSPEED_NEARER (replay only): behind a slow/stopped lead whose dRel is XCP's, publish min(XCP dRel, vision dRel). Replay of route A (CR-V)
#     stopped leads: XCP read 5-10 m FARTHER than vision at 4-11 m (one episode frozen at 10.2 m for 24 s); route B (Civic) XCP reads ~1.4 m nearer.
#     Holds when the lead is XCP-sourced, a vision lead has prob > XCP_LOWSPEED_PROB_MIN, the lead's absolute speed (vision, else XCP) is below
#     XCP_LOWSPEED_VLEAD and min(XCP, vision) dRel < XCP_LOWSPEED_MAX_D. Only dRel changes, and never beyond what the authority alone would publish
#     (a bound, D-041/D-042). Entering/leaving the guard is a source change, so it goes through the same XCP_RANGE_BLEND_FRAMES blend.
XCP_LOWSPEED_NEARER: bool = True
XCP_LOWSPEED_VLEAD = 1.5      # m/s, tunable
XCP_LOWSPEED_MAX_D = 25.0     # m, tunable
XCP_LOWSPEED_PROB_MIN = 0.5
#   XCP_FAR_BOUND (replay only): the low-speed guard above for a lead that is still moving. Route 000001db--205f7db862 t=1005.4: behind a
#     cargo van closing at 3 m/s, the matched XCP slot stepped from 15.8 to 20.6 m (about a van length: a far reflection) while vision
#     (15.6 m) and the Honda camera list (12.7 m) both kept closing; up to 7 m too far was published for 2 s. Tonight's and older drives
#     (000001cb, 000001d0) show the same constant 5-7 m on some leads. While a vision lead has prob >= XCP_FAR_BOUND_PROB, is laterally on
#     the published lead, is nearer than XCP_FAR_BOUND_MAX_D and XCP reads farther than it by more than the enter margin (exit: half of
#     it), publish min(XCP, max(vision, camera list)). Only dRel is bounded, and only nearer (D-041/D-042); vRel stays XCP Doppler. Side
#     effect: the nearer dRel can move a radar/camera handoff by a few frames, and the lead's speed, accel and yRel switch with it.
#     Requiring the camera list to disagree with XCP too was tried and dropped: many bad stretches are native XCP tracks with no list
#     point. Replay, 6 routes, share of radar-lead frames > 3 m and > 20 % past the camera: 7.0 % before, 4.8 % with that, 0.5 % without.
XCP_FAR_BOUND: bool = True
XCP_FAR_BOUND_STEP_M = 1.5   # the bound itself stepping nearer by more than this (list point lost, track change) restarts the blend
XCP_FAR_BOUND_PROB = 0.9
XCP_FAR_BOUND_MAX_D = 30.0   # m
XCP_FAR_BOUND_ABS_M = 3.0
XCP_FAR_BOUND_FRAC = 0.15
XCP_FAR_BOUND_DY_M = 1.0
#   Lead-stability combo (replay evidence only, all default True; each independent, False = prior behavior; replay --fix combo turns them all on together
#   with the guard). None of them deletes or coasts a point (D-041/D-042): hysteresis and the dwell only change WHEN a source switch happens,
#   the stop bound is min-only on dRel.
LEAD_STAB_BLEND_RESET: bool = True   # lead absent: reset all blend state (n, start_d, src), not just src, so a new lead starts fresh
LEAD_STAB_VISION_HYST: bool = True   # relaxed vision<->preferred-track lateral gate: a track already published keeps its match to threshold + margin
LEAD_STAB_VISION_HYST_M = 0.5
LEAD_STAB_XCP_HYST: bool = True      # XCP qualify: an already locked target uses the exit thresholds below
LEAD_STAB_XCP_DD_EXIT_ABS_M = 3.5
LEAD_STAB_XCP_DD_EXIT_FRAC = 0.18
LEAD_STAB_XCP_HYST_NEAR_RELEASE_M = 5.0  # no exit hysteresis when the camera point (or the vision lead) is this much nearer than XCP (never hold a farther XCP)
# Replay evidence only. The release must persist this long before it drops the hysteresis: a single-frame >5 m camera-point excursion must not unlock
# (route B t=1607.76: the bank point read 43.9 m vs XCP 52.7 m and vision 55.7-1.52 m, one release flipped xcp->camera; B t=1600-2000 back-and-forth 58 -> 76
# with the instant release). Route B t=1313 (XCP 76.6 m held vs camera 64 m) and route A t=417-424 (XCP 57.6-69 m held vs vision lead 43-64 m, no camera point)
# are the cases the release exists for; both persist for seconds, so 0.3 s keeps them.
LEAD_STAB_XCP_HYST_NEAR_RELEASE_S = 0.3
LEAD_STAB_XCP_DY_EXIT_ADD_M = 0.5
# EB1 (replay only, not road tested; needs LEAD_STAB_XCP_HYST). Route A t=417-424: a locked XCP target is released (vision/camera >5 m nearer than XCP) but
# re-qualifies on the next frames through the normal entry band (max(2.5, 0.12*pd) scale-alias / max(2.5, 0.08*pd)), so the release did nothing and the farther
# XCP range kept publishing. With this flag a released target is refused re-entry while the instantaneous near-release condition still holds for it.
# D-041/D-042: refusing a farther XCP target hands the point to the nearer camera/vision source; it publishes a bound, it never drops the point or coasts.
LEAD_STAB_XCP_RELEASED_NO_REENTRY: bool = True
LEAD_STAB_DWELL: bool = True         # leadOne source change (vision/camera/xcp) takes effect after DWELL_FRAMES consecutive wins ...
LEAD_STAB_DWELL_FRAMES = 3
LEAD_STAB_DWELL_NEARER_M = 2.0  # ... unless the new source's dRel is nearer than the published one by more than this
LEAD_STAB_STOP_BOUND: bool = True    # rule R2: stopped behind a vision-confirmed lead, dRel never farther than stable vision x - RADAR_TO_CAMERA
#   LEAD_STAB_KIN_BLEND (replay prototype, not road tested; R1 replay 242.1-242.2 s): dRel is blended on a lead-source handoff but
#     vRel/vLead/vLeadK/aLeadK were not, so a stale vRel (-3.1) catching up to the new source (-4.5) published one 0.05 s step and aLeadK jumped
#     -1.27 -> -3.00 (the clamp). For LEAD_STAB_KIN_ARM_FRAMES cycles after any source change, a published step larger than LEAD_STAB_KIN_STEP_V
#     (m/s) or LEAD_STAB_KIN_STEP_A (m/s2) starts a linear ramp over LEAD_STAB_KIN_BLEND_FRAMES cycles from the last published value to the
#     source value (tracking it every cycle, never frozen), so a true step is fully published after BLEND_FRAMES * 0.05 s (0.4 s). Only these four
#     kinematic fields change; dRel, yRel, the point and the lead itself are untouched (D-041/D-042: a bound-free smoothing, nothing deleted or coasted).
# Replay evidence only; ON by default on atmv3 (no Params toggle): keep a locked XCP match alive past the dd/dy exit gates while its
# op_track_id link to the camera track was seen
# within LEAD_STAB_XCP_LINK_GRACE_S (OoLogan R1 t=242.3: slot 34 measured, camera point 8-12 m nearer, gates dropped it, vRel fell back to the camera list).
LEAD_STAB_XCP_LINK_KEEP: bool = True
LEAD_STAB_XCP_LINK_GRACE_S = 1.0
LEAD_STAB_XCP_LINK_KIN_AGE_MS = 150.0
LEAD_STAB_XCP_LINK_DD_ABS_M = 12.5
LEAD_STAB_XCP_LINK_DD_FRAC = 0.25
LEAD_STAB_XCP_LINK_DY_M = 2.8
LEAD_STAB_XCP_LINK_NEARER_M = 2.0
# Camera-frame review (OoLogan R1): in-lane, kept XCP ~ vision (keep is good); on adjacent/curve tracks the kept XCP range ran 6-12 m long
# (t=241.78: semi truck yRel~-4.7, vision ~51 m, op track ~55 m, kept XCP ~63 m, closing). A kept link must never look farther than vision, and
# off-path (|yRel| > INPATH_Y_M) it is kept only while vision agrees within max(AGREE_ABS_M, AGREE_FRAC * xcp range).
LEAD_STAB_XCP_LINK_INPATH_Y_M = 1.8
LEAD_STAB_XCP_LINK_AGREE_ABS_M = 3.0
LEAD_STAB_XCP_LINK_AGREE_FRAC = 0.08
LEAD_STAB_KIN_BLEND: bool = True
LEAD_STAB_KIN_BLEND_FRAMES = 8
LEAD_STAB_KIN_ARM_FRAMES = 12
LEAD_STAB_KIN_STEP_V = 0.5
LEAD_STAB_KIN_STEP_A = 0.75
LEAD_STAB_KIN_NEARER_M = 2.0   # a source/lead whose published dRel is nearer than the last by more than this passes at once (never delay a closer lead)
_KIN_KEYS = ('vRel', 'vLead', 'vLeadK', 'aLeadK')
LEAD_STAB_STOP_V_EGO = 1.0
LEAD_STAB_STOP_PROB = 0.8
LEAD_STAB_STOP_DY_M = 1.5
LEAD_STAB_STOP_STABLE_M = 1.0
LEAD_STAB_STOP_MIN_FRAMES = 10
LEAD_STAB_STOP_WINDOW_S = 1.0
LEAD_STAB_STOP_MARGIN_M = 1.0
STOP_BOUND_CAMERA_OFFSET_M = 1.52  # camstop median published-minus-vision-x offset on vision-sourced low-speed frames (== RADAR_TO_CAMERA)
XCP_BRIDGE_VISION_ABS_M = 6.0
XCP_BRIDGE_VISION_FRAC = 0.15
# --- Revised assist prototype rules (offline replay variants; the C2 set below is live, the rest stay off) ---
XCP_R1_FRESH_ONLY = True    # R1: a target dictates speed only while its velocity read is younger than XCP_R1_FRESH_MAX_S
XCP_R2_CLUSTER_GATE = True  # R2: replace the trailer-offset range term with the two-cluster (near/far) range gate
XCP_R2_FAR_CLUSTER = True   # R2: allow the far cluster as well (it also needs the |Vx - v_ref| speed check)
XCP_R3_HOLD = True           # R3: after pairing loss keep the last radar ground speed, then ramp to the fallback
XCP_R4_OFF_FALLBACK = True  # R4: an unpaired track publishes exactly the assist-off value (witness/slow-bound kept warm)
XCP_R1_FRESH_MAX_S = 0.3     # R1: max age of the velocity read a target may dictate speed with (s). 0.3, not 0.2: kin_changed_ns ticks
                             #     ~10 Hz and one missed tick reads 0.21 s, which unpaired the lead (camera range, ~1 s to re-pair). Replay:
                             #     0.25 / 0.3 / 0.4 identical; comma approach dRel p95 3.46 -> 2.43 (common frames 1.64 -> 1.09, OFF 1.17)
XCP_R2_NEAR_LO_M = -6.0      # R2: near cluster lower bound on X - d_cam (m)
XCP_R2_NEAR_HI_M = 3.0       # R2: near cluster upper bound on X - d_cam (m), before the range slope term
XCP_R2_NEAR_SLOPE = 0.03     # R2: near cluster upper bound grows by this * d_cam (m per m)
XCP_R2_FAR_LO_M = 3.0        # R2: far cluster lower bound on X - d_cam (m)
XCP_R2_FAR_HI_M = 16.0       # R2: far cluster upper bound on X - d_cam (m); widened 9 -> 16 (replay bf/c0/R2: +8.1pp bf, d-vis med +0.1m, 0 new hb)
XCP_R2_FAR_MAX_DV = 2.0      # R2: far cluster needs |Vx - v_ref| <= this (m/s), v_ref = the camera point vRel
XCP_R3_HOLD_S = 0.5          # R3: seconds the last radar ground speed is kept after pairing loss
XCP_R3_RAMP_S = 0.5          # R3: seconds to move linearly from the held speed to the fallback
XCP_R3_CAP_OFF = True        # R3: during hold/ramp publish min(hold/ramp value, the assist-off value); a
                             #     more-closing off value applies at once (the hold only guards a jump toward less closing)
# --- Lead tweaks 2026-12-12. Evidence: radar-tracks/work/bm1211/replay (events_1211_reg3.txt, regress_reg3.txt, fcw_reg2.txt):
# --- variant C6_D70 on 14 drives, 4.70 engaged h. XCP_LEAD_TWEAKS False = the behavior of b750b3e761.
XCP_LEAD_TWEAKS = True              # master switch for the lead tweaks inside the armed policy
XCP_LOW_SIDE_MAX_DV_MPS = 6.0       # T1: a radar target reading LOWER than the list point passes both speed gates up to this far below
                                    #     (lead braking shown 1.05 s / 1.25 s earlier, 2026-12-11 fd t=864 / fe t=842; 10 m/s broke fd t=1743)
XCP_LOW_SIDE_MODEL_MAX_DV_MPS = 10.0  # T1b: ... up to this far below when the model lead witnesses the camera lag (0 = off). Replay 2026-12-17:
                                    #     camera vRel lagged a -3.5..-4 m/s2 lead by 4-8 m/s for 1.5-2 s, XCP and the model lead agreed
XCP_LOW_SIDE_MODEL_MARGIN_MPS = 1.0   # T1b: the model lead must read at least this much more closing than the camera point
XCP_LOW_SIDE_MODEL_XCP_TOL_MPS = 3.5  # T1b: ... and XCP may not read more closing than the model lead by more than this
XCP_LOW_SIDE_MODEL_D_FRAC = 0.2       # T1b: model lead range (x - RADAR_TO_CAMERA) within max(10 m, this * range) of the XCP target range
XCP_EB1_KEEP_NEARER = True          # EB1: the vision-nearer release does not apply while XCP is no farther than the camera point (it only ever
                                    #     dropped a MORE closing source there; a replayed hard-braking lead lost its pairing 5.4 s before the bookmark)
XCP_LOW_SIDE_MAX_D_M = 70.0         # T1: ... only for list points at or inside this range (slowdowns the list never confirmed: 10 -> 3 episodes)
XCP_LEAD_SPEED_FLOOR = True         # T2: a paired lead's ground speed is not published below min(0, measured list ground speed)
                                    #     (negative lead speed at the end of stops: 6 of 6 events on 2026-12-11 down to <= 0.6 s below -0.5 m/s)
# --- Bosch hold: keep leadOne for a short time when the vision gate drops a list lead but the same
# --- Bosch-list track is still there, in lane (leadOne only; behind the assist switch and LEAD_HOLD_ENABLED) ---
LEAD_HOLD_ENABLED = True     # the hold acts only with the assist switch on; a module flag so a replay can switch it off
LEAD_HOLD_MAX_S = 2.0        # max hold time since the first cycle without a base lead (s)
LEAD_HOLD_LANE_M = 1.2       # max |track.yRel - model path left at the track dRel| for the track to count as in lane (m)
LEAD_HOLD_RANGE_M = 2.5      # floor of the range gate: the track dRel must be within this of the prediction (m)
LEAD_HOLD_RANGE_FRAC = 0.06  # the range gate grows with the remembered range: max(LEAD_HOLD_RANGE_M, this * dRel)
LEAD_HOLD_MIN_V_EGO = 3.0    # no hold below this ego speed (m/s)
# --- Early confirm: publish the nearest persistent in-lane list track when the base lead is absent,
# --- a vision lead (slot 0/1) tags it, and the track has been the nearest in-lane one for LEAD_EARLY_MIN_S
# --- (leadOne only; behind the assist switch and LEAD_EARLY_ENABLED) ---
LEAD_EARLY_ENABLED = True    # a module flag so a replay can switch the early confirm off
LEAD_EARLY_MIN_S = 0.5       # the track must have been the nearest in-lane one continuously this long (s)
LEAD_EARLY_VISION_PROB = 0.20  # min RAW model-lead prob (unfiltered) for a slot to tag the candidate
LEAD_EARLY_LANE_M = 1.2      # base of the widened lane gate: |yRel - path left| < this + slope * dRel (m)
LEAD_EARLY_LANE_SLOPE = 0.0  # 0 = the same lane gate as the hold, so an early-confirmed lead is not
                             # dropped by the hold's gate one cycle later
LEAD_EARLY_RANGE_M = 5.0     # base of the vision-tag range gate: |lead x - dRel| <= this + frac * dRel (m)
LEAD_EARLY_RANGE_FRAC = 0.15 # the vision-tag range gate grows with the candidate range (fraction of dRel)
LEAD_EARLY_MIN_V_EGO = 3.0   # no early confirm below this ego speed (m/s)
LEAD_EARLY_MIN_RANGE_M = 2.0 # tracks closer than this are not candidates (m)
# --- Lead vote 2026-12-13. A 2-of-3 vote on the list speed MEASUREMENT of an UNPAIRED track, applied
# --- before the measurement enters the filters: the new-track KF seed, the track.update vRel/vLead, the
# --- base_kf update (the camera KF that feeds the published vLead/vLeadK/aLeadK of an unpaired track
# --- through the R4 shadow), and the published camera fallback cam_vrel. Rule in plain words: for a list
# --- track with no XCP match this cycle (after the R1/R6 filters), if BOTH (a) the vision-lead vRel
# --- (prob >= XCP_VOTE_VISION_PROB and |vision x - dRel| <= max(XCP_VOTE_VISION_RANGE_M,
# --- XCP_VOTE_VISION_RANGE_FRAC * dRel)) and (b) the NEAREST measured in-path XCP row (|yRel| <=
# --- XCP_VOTE_INPATH_Y_M) within XCP_VOTE_XCP_RANGE_M of the track dRel exist AND agree with each other
# --- within XCP_VOTE_AGREE_MPS, the measurement is raised to at least min(refA, refB) - XCP_VOTE_MARGIN_MPS.
# --- Never lowers. Also: the aLeadK the R4 shadow publishes for an unpaired track is clamped at
# --- BOSCH_A_LEAD_ACCEL_MIN (the main filter's published clamp; base_kf itself is not clamped), and when
# --- the vote bounds a cycle's measurement of a track younger than XCP_VOTE_RESEED_S, base_kf and the
# --- main kf are re-seeded once per track at the bounded speed with zero acceleration, so the
# --- creation-seed step is not read as a lead deceleration. Evidence: a new unpaired list track whose first
# --- measured speeds stepped the fresh camera filter (vLead 22.5 -> 15.6 m/s, aLeadK -6 .. -9.6) while vision
# --- and the radar row agreed on about -2 m/s; replayed on 16 routes / 6.62 engaged h (REPORT_cl_u4.txt).
# --- XCP_LEAD_VOTE False = bit-identical to 592de84b41.
XCP_LEAD_VOTE = True                # master switch for the lead vote inside the armed policy
XCP_VOTE_MARGIN_MPS = 3.0           # the bound is min(refA, refB) - this (m/s)
XCP_VOTE_AGREE_MPS = 3.0            # refA and refB must agree within this (m/s)
XCP_VOTE_VISION_PROB = 0.9          # min RAW vision-lead prob for reference (a)
XCP_VOTE_VISION_RANGE_M = 10.0      # vision-tag range gate floor (m)
XCP_VOTE_VISION_RANGE_FRAC = 0.2    # ... grows with the track range (fraction of dRel)
XCP_VOTE_XCP_RANGE_M = 3.0          # ref (b) same object: |row - track dRel| <= this + FRAC*dRel (m)
XCP_VOTE_XCP_RANGE_FRAC = 0.10
XCP_VOTE_INPATH_Y_M = 1.2           # in-path gate on the XCP row yRel (m)
XCP_VOTE_RESEED_S = 1.0             # the re-seed window after first_seen_ns (s)
XCP_LOW_SIDE_MODEL_FAR = True       # T1c: allow T1b model-witnessed low-side pairing beyond XCP_LOW_SIDE_MAX_D_M
XCP_HIGH_SIDE_NEWBORN = True        # T1d: allow model-witnessed high-side pairing on newborn non-urgent tracks
XCP_ANCHOR_HOLD_S = 1.0
XCP_ANCHOR_HOLD_CAM_DV_MPS = 1.5


def _xcp_target_qualifies(t: dict[str, Any], point, v_ego: float, **kw) -> tuple[bool, float]:
  """Policy on: R2/T1 gate first; if it rejects, exactly the policy-off gate (R2 only ever adds pairings, never removes one)."""
  ok = _xcp_qualifies(t, point, v_ego, **kw)
  if ok[0] or not (XCP_R2_CLUSTER_GATE):
    return ok
  return _xcp_qualifies(t, point, v_ego, pure_off=True, **kw)


def _xcp_qualifies(
  t: dict[str, Any],
  point,
  v_ego: float,
  *,
  anchor_only: bool = False,
  locked_slot_key: tuple[Any, Any] | None = None,
  hyst_release: bool | None = None,
  refuse_key: tuple[Any, Any] | None = None,
  dv_grace: bool = False,
  pure_off: bool = False,
  prev_v: float | None = None,
  model_leads: list[tuple[float, float]] | None = None,
  track_age_s: float | None = None,
  coast_elapsed_s: float = 0.0,
) -> tuple[bool, float]:
  """Check XCP Array B assist gates, lateral validity, track ID, and range/velocity consistency."""
  slot_key = (t.get("slot"), t.get("rtid", t.get("radar_track_id")))
  is_locked = locked_slot_key is not None and slot_key == locked_slot_key
  if anchor_only:
    if not _xcp_anchor_stage_kin_ok(t, is_locked=is_locked, coast_elapsed_s=coast_elapsed_s):
      return False, math.inf
  elif t.get("stage") != "measured":
    return False, math.inf
  if "lat_valid" in t and not bool(t.get("lat_valid")):
    return False, math.inf
  if "lat_updated_ns" in t and int(t.get("lat_updated_ns") or 0) <= 0:
    return False, math.inf
  if "yRel_m" not in t or t.get("yRel_m") is None:
    return False, math.inf
  try:
    kin_age_ms = float(t.get("kin_age_ms", 9999.0))
    flags = int(t.get("flags", 0))
    age = int(t.get("age", 0))
    xd = float(t["dRel_m"])
    xy = float(t["yRel_m"])
    xv = float(t["vRel_mps"])
  except (KeyError, TypeError, ValueError):
    return False, math.inf
  if not (math.isfinite(kin_age_ms) and math.isfinite(xd) and math.isfinite(xy) and math.isfinite(xv)):
    return False, math.inf
  if "lat_valid" not in t and "lat_updated_ns" not in t and xy == 0.0:
    return False, math.inf
  if not anchor_only and kin_age_ms > XCP_ASSIST_MAX_KIN_AGE_MS:
    return False, math.inf
  if bool(t.get("ghost", False)) or (flags & 0x0020) != 0:
    return False, math.inf
  if age < XCP_ASSIST_MIN_AGE:
    return False, math.inf
  if refuse_key is not None and slot_key == refuse_key:  # EB1: released target, near-release condition still holds
    return False, math.inf
  pd = float(point.dRel)
  py = float(point.yRel)
  pv = float(point.vRel)
  low_side_dv, high_side_dv = _xcp_dv_bounds(pd, xd, pv, xv, pure_off, model_leads, track_age_s)
  dy = abs(xy - py)
  # already locked on this target: exit thresholds (hysteresis, entry thresholds unchanged). hyst_release=None: instant camera-point release (>5 m nearer);
  # the caller (RadarD.update_tracks) passes the persistent camera/vision release decision instead
  released = (xd - pd) > LEAD_STAB_XCP_HYST_NEAR_RELEASE_M if hyst_release is None else hyst_release
  # no exit widening without XCP lateral (yRel == 0.0 means lateral invalid): test_xcp_locked_closing_requires_nonzero_yrel_and_inlane_py
  stab_exit = LEAD_STAB_XCP_HYST and is_locked and not released and xy != 0.0
  if dy > XCP_ASSIST_MAX_DY_M + (LEAD_STAB_XCP_DY_EXIT_ADD_M if stab_exit else 0.0):
    return False, math.inf
  op_tid = t.get("op_track_id")
  if op_tid is not None:
    try:
      if int(op_tid) != int(point.trackId):
        return False, math.inf
      op_confirmed = True
    except (TypeError, ValueError):
      op_confirmed = False
  else:
    op_confirmed = False
  dd_raw = abs(xd - pd)
  glitch = False  # upstream glitch grace; the R2 path keeps its replay-validated behavior (no grace)
  # defined in the non-R2 branch below; default False so the post-branch locked-closing DV check
  # (which references them) is well-formed on the R2 path too
  locked_lat_valid = False
  non_stationary_closing = False
  if XCP_R2_CLUSTER_GATE and not pure_off:
    # R2: two-cluster range gate (near: X-d_cam in [NEAR_LO, NEAR_HI+slope*d]; far: [FAR_LO, FAR_HI] and
    # |Vx - ref| <= FAR_MAX_DV, ref = prev_v (track's last paired XCP vRel) else camera vRel).
    dd_cam = xd - pd
    near_hi = XCP_R2_NEAR_HI_M + XCP_R2_NEAR_SLOPE * pd
    near_lo = XCP_R2_NEAR_LO_M if xy else max(XCP_R2_NEAR_LO_M, -2.0)  # yRel 0.0 = no real lateral: keep the narrow bound
    near_ok = near_lo <= dd_cam <= near_hi
    far_ok = (
      XCP_R2_FAR_CLUSTER
      and XCP_R2_FAR_LO_M <= dd_cam <= XCP_R2_FAR_HI_M
      and (abs(xv - (pv if prev_v is None else prev_v)) <= XCP_R2_FAR_MAX_DV
           or (low_side_dv > 0.0 and 0.0 < (pv - xv) <= low_side_dv)
           or (high_side_dv > 0.0 and 0.0 < (xv - pv) <= high_side_dv))
    )
    if not (near_ok or far_ok):
      return False, math.inf
    # score distance to the allowed region (0 inside); a near-cluster match always scores first
    if near_ok:
      dd = max(0.0, near_lo - dd_cam, dd_cam - near_hi)
    else:
      dd = max(0.0, XCP_R2_FAR_LO_M - dd_cam, dd_cam - XCP_R2_FAR_HI_M)
  else:
    allow_scale_alias = xd >= pd and (
      op_confirmed or (pd >= XCP_ASSIST_SCALE_ALIAS_MIN_D_M and dy <= XCP_ASSIST_SCALE_ALIAS_MAX_DY_M and abs(py) <= 1.0)
    )
    non_stationary_closing = v_ego < 3.0 or (v_ego + xv) >= XCP_ASSIST_LOCKED_MIN_VLEAD_MPS
    locked_lat_valid = (
      xy != 0.0
      and dy <= XCP_ASSIST_LOCKED_CLOSING_MAX_DY_M
      and abs(py) <= XCP_ASSIST_LOCKED_CLOSING_MAX_ABS_Y_M
    )
    allow_closing_dd = (
      is_locked
      and xd < pd
      and xv < XCP_ASSIST_LOCKED_CLOSING_MIN_VREL_MPS
      and locked_lat_valid
      and non_stationary_closing
    )
    glitch = (
      dv_grace
      and is_locked
      and locked_lat_valid
      and non_stationary_closing
      and XCP_ASSIST_MAX_DV_MPS < (xv - pv) <= XCP_ASSIST_LOCKED_CLOSING_MAX_DV_MPS
    )
    if allow_scale_alias:
      dd = min(dd_raw, abs((xd - XCP_TRAILER_OFFSET_M) - pd))
      max_dd = max(2.5, 0.12 * pd)
      if stab_exit:
        max_dd = max(max_dd, LEAD_STAB_XCP_DD_EXIT_ABS_M, LEAD_STAB_XCP_DD_EXIT_FRAC * pd)
    elif allow_closing_dd:
      dd = dd_raw
      max_dd = max(XCP_ASSIST_LOCKED_CLOSING_MIN_DD_M, XCP_ASSIST_LOCKED_CLOSING_DD_RATIO * pd)
    else:
      dd = dd_raw
      max_dd = max(2.5, 0.08 * pd)
      if stab_exit:
        max_dd = max(max_dd, LEAD_STAB_XCP_DD_EXIT_ABS_M, LEAD_STAB_XCP_DD_EXIT_FRAC * pd)
    if glitch:
      max_dd = max(max_dd, XCP_ASSIST_GLITCH_MAX_DD_M)
    if dd > max_dd:
      return False, math.inf
  dv = abs(xv - pv)
  if pv <= -11.5 and xv <= pv + 1.0:
    if dv > 25.0:
      return False, math.inf
  elif is_locked and locked_lat_valid and (pv - xv) > 0.0 and non_stationary_closing:
    if (pv - xv) > XCP_ASSIST_LOCKED_CLOSING_MAX_DV_MPS:
      return False, math.inf
  elif glitch:
    pass
  elif dv > (low_side_dv if (low_side_dv > 0.0 and xv < pv) else (high_side_dv if (high_side_dv > 0.0 and xv > pv) else XCP_ASSIST_MAX_DV_MPS)):
    return False, math.inf
  return True, dd * dd + (2.0 * dy) ** 2 + (0.5 * dv) ** 2


def _xcp_link_keep_ok(t: dict[str, Any], point, vision_ds: list[float] | None = None) -> bool:
  """LEAD_STAB_XCP_LINK_KEEP: may a locked, link-recent XCP target stay matched although the normal exit gates fail (replay only)."""
  if t.get("stage") != "measured":
    return False
  try:
    if float(t.get("kin_age_ms", 9999.0)) >= LEAD_STAB_XCP_LINK_KIN_AGE_MS:
      return False
    if bool(t.get("ghost", False)) or (int(t.get("flags", 0)) & 0x0020) != 0:
      return False
    xd = float(t["dRel_m"])
    xy = float(t["yRel_m"])
    xv = float(t["vRel_mps"])
  except (KeyError, TypeError, ValueError):
    return False
  if not (math.isfinite(xd) and math.isfinite(xy) and math.isfinite(xv)) or xy == 0.0 or bool(t.get("coasting", False)):
    return False
  pd = float(point.dRel)
  tol = max(LEAD_STAB_XCP_LINK_AGREE_ABS_M, LEAD_STAB_XCP_LINK_AGREE_FRAC * xd)
  vd = min(vision_ds, key=lambda d: abs(d - pd)) if vision_ds else None
  same_obj = abs(xd - pd) <= tol or (vd is not None and abs(pd - vd) <= tol)
  if xv - float(point.vRel) > XCP_ASSIST_MAX_DV_MPS and same_obj:
    return False  # XCP reads less closing than a bank point at its range (or vision-confirmed): drop the link, fall back to the more-closing value
  if xd < pd - LEAD_STAB_XCP_LINK_NEARER_M:
    return False
  if abs(xd - pd) > max(LEAD_STAB_XCP_LINK_DD_ABS_M, LEAD_STAB_XCP_LINK_DD_FRAC * xd):
    return False
  if abs(xy - float(point.yRel)) > LEAD_STAB_XCP_LINK_DY_M:
    return False
  if vd is not None and xd - vd > tol:
    return False  # vision says nearer: a kept link never lengthens the range
  if vd is None:
    return abs(float(point.yRel)) <= XCP_ASSIST_LOCKED_CLOSING_MAX_ABS_Y_M  # no vision: the normal 1.5 m in-lane bound
  return abs(float(point.yRel)) <= LEAD_STAB_XCP_LINK_INPATH_Y_M or abs(xd - vd) <= tol


def _xcp_near_release_cond(xd: float, pd: float, vision_ds: list[float]) -> bool:
  """Instantaneous release condition for a locked XCP target at range xd (replay only, LEAD_STAB_XCP_HYST).

  vision_ds: confident vision lead ranges (x - RADAR_TO_CAMERA). The vision lead nearest the camera point pd is the one used.
  Vision >5 m nearer than XCP releases. The camera point >5 m nearer releases unless that vision lead agrees with XCP (within 5 m): then the
  camera point is the outlier (route B t=1607 and t=1739-1772: bank point 6-9 m nearer than both XCP and vision) and holding XCP is right."""
  vd = min(vision_ds, key=lambda d: abs(d - pd)) if vision_ds else None
  if vd is not None and (xd - vd) > LEAD_STAB_XCP_HYST_NEAR_RELEASE_M and not (XCP_EB1_KEEP_NEARER and xd <= pd):
    return True
  if (xd - pd) > LEAD_STAB_XCP_HYST_NEAR_RELEASE_M:
    return vd is None or abs(xd - vd) > LEAD_STAB_XCP_HYST_NEAR_RELEASE_M
  return False


def _xcp_release_persist(tr, cond: bool, now_ns: int) -> bool:
  """True once `cond` has held continuously for LEAD_STAB_XCP_HYST_NEAR_RELEASE_S; any false frame restarts the timer."""
  if not cond:
    tr.xcp_rel_since_ns = 0
    return False
  if tr.xcp_rel_since_ns == 0:
    tr.xcp_rel_since_ns = now_ns
  return now_ns - tr.xcp_rel_since_ns >= LEAD_STAB_XCP_HYST_NEAR_RELEASE_S * 1e9


class _XcpDopplerKF:
  """Variable-dt 2D constant-acceleration Kalman filter tuned for clean Bosch-A XCP Doppler velocity."""

  def __init__(self, v0: float, a0: float = 0.0, q_over_r: float = XCP_ASSIST_KF_JERK_Q_OVER_R):
    self.q = float(q_over_r)
    self.v = float(v0)
    self.a = float(a0)
    self.p00 = 0.3
    self.p01 = 0.5
    self.p11 = 4.0

  def reset(self, v0: float, a0: float = 0.0) -> None:
    self.v = float(v0)
    self.a = float(a0)
    self.p00 = 0.3
    self.p01 = 0.5
    self.p11 = 4.0

  def update(self, v_meas: float, dt: float, *, max_neg_step: float | None = None) -> tuple[float, float]:
    dt_clamped = max(XCP_ASSIST_KF_MIN_DT_S, min(XCP_ASSIST_KF_MAX_DT_S, float(dt)))
    v_pred = self.v + self.a * dt_clamped
    a_pred = self.a
    q = self.q
    p00 = self.p00 + 2.0 * dt_clamped * self.p01 + dt_clamped * dt_clamped * self.p11 + q * (dt_clamped ** 3) / 3.0
    p01 = self.p01 + dt_clamped * self.p11 + q * (dt_clamped ** 2) / 2.0
    p11 = self.p11 + q * dt_clamped
    s = p00 + 1.0
    k0 = p00 / s
    k1 = p01 / s
    meas = float(v_meas)
    if max_neg_step is not None:
      meas = max(meas, self.v - max_neg_step)
    innov = meas - v_pred
    self.v = v_pred + k0 * innov
    self.a = a_pred + k1 * innov
    self.p00 = (1.0 - k0) * p00
    self.p01 = (1.0 - k0) * p01
    self.p11 = max(1e-6, p11 - k1 * p01)
    return self.v, self.a


class Track(BoschTrack):
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    super().__init__(identifier, v_lead, kalman_params)
    self.base_kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)
    self.base_cnt = 0
    self.xcp_var_kf = _XcpDopplerKF(v_lead, 0.0)
    self.xcp_last_kin_ts_ns: int = 0
    self.xcp_active = False
    self.xcp_hold_frames = 0
    self.last_xcp_match: dict[str, Any] | None = None
    self.xcp_slot_key: tuple[Any, Any] | None = None
    self.xcp_link_ns = 0  # LINK_KEEP: last time the locked target's op_track_id equalled this track id
    self.xcp_released_key: tuple[Any, Any] | None = None  # EB1: slot key of the XCP target released by the near-release logic (None = no mark)
    self.xcp_rel_since_ns = 0  # when the near-release condition began holding continuously (0 = not holding)
    self.xcp_lock_ns = 0       # when the current XCP slot lock began (0 = none)
    self.xcp_dv_onset_ns = 0   # when the bank first read > XCP_ASSIST_MAX_DV_MPS more closing than the locked XCP (0 = not now)
    self.xcp_coast_since_ns = 0  # Anchor-only: mono_ns when an active locked slot entered coasting (0 = not coasting)
    self.xcp_kin_sig: Any = None
    self.xcp_v_lead: float = float(v_lead)
    self.xcp_hold_vlead: float = float(v_lead)   # R3: the radar ground speed held after pairing loss
    self.xcp_hold_d: float = 0.0                 # Anchor-only: kinematic dRel held after pairing loss
    self.xcp_last_pair_ns: int = 0
    self.xcp_hold_age: float = -1.0              # R3: s since pairing loss; -1 = not in a hold
    self.xcp_speed_applied: bool = False         # this cycle the radar dictated the published speed
    self.xcp_publishing_fallback: bool = False   # this cycle the published speed is the camera fallback
    self.cam_vrel: float = 0.0                   # R4: the raw camera point vRel this cycle (the off path's vRel)
    self.vRel: float = 0.0                       # set by update(); 0.0 until the first update
    self.first_seen_ns: int = 0                  # lead vote: mono_ns the track first appeared (set in update_tracks); 0 = unknown
    self.vote_reseeded = False                   # lead vote: the bounded-measurement re-seed has fired for this track

  def update(
    self,
    d_rel: float,
    y_rel: float,
    v_rel: float,
    v_lead: float,
    measured: bool,
    measurement_update: bool | None = None,
    *,
    kf_v_lead: float | None = None,
    xcp_kf_state: tuple[float, float] | None = None,
    hist_d_rel: float | None = None,
    count: bool | None = None,
  ):
    self.dRel = d_rel
    self.range_history.append(float(d_rel if hist_d_rel is None else hist_d_rel))
    self.yRel = y_rel
    self.vRel = v_rel
    self.vLead = v_lead
    self.measured = measured
    if measurement_update is None:
      measurement_update = True
    # cnt gates lead-existence decisions (the low-speed override); it must advance on the same
    # cycles with the assist on as with it off (measured_base), so the assist branches pass
    # count=measured_base independently of their speed (measurement_update) choice.
    if count is None:
      count = measurement_update
    if xcp_kf_state is not None:
      self.kf.set_x([[float(xcp_kf_state[0])], [float(xcp_kf_state[1])]])
    elif measurement_update and self.cnt > 0:
      self.kf.update(self.vLead if kf_v_lead is None else float(kf_v_lead))
    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])
    if measurement_update:
      if abs(self.aLeadK) < 0.5:
        self.aLeadTau.x = min(max(self.aLeadTau.x, 0.01) * 1.1, _LEAD_ACCEL_TAU)
      else:
        self.aLeadTau.update(0.0)
      self.aLeadTau.x = max(self.aLeadTau.x, BOSCH_A_LEAD_ACCEL_TAU_MIN)
    if count:
      self.cnt += 1
    # Published value only; the KF accel state (and the tau decision above) keep the unclamped estimate.
    self.aLeadK = max(self.aLeadK, BOSCH_A_LEAD_ACCEL_MIN)


def _vision_scorer(lead: capnp._DynamicStructReader, v_ego: float):
  distance = lead.x[0] - RADAR_TO_CAMERA
  lateral, speed = -lead.y[0], lead.v[0]
  x_std, y_std, v_std = max(lead.xStd[0], 1e-4), max(lead.yStd[0], 1e-4), max(lead.vStd[0], 1e-4)

  def score(track: Track) -> float:
    prob_d = math.exp(-abs(track.dRel - distance) / x_std)
    prob_y = math.exp(-abs(track.yRel - lateral) / y_std)
    prob_v = math.exp(-abs(track.vRel + v_ego - speed) / v_std)
    return prob_d * prob_y * prob_v

  return score


def track_matches_vision(
  track: Track, lead: capnp._DynamicStructReader, v_ego: float, *, dist_scale: float, dist_floor: float, vel_limit: float, y_std_scale: float,
  y_floor: float, y_extra: float = 0.0
) -> bool:
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA
  dist_sane = abs(track.dRel - offset_vision_dist) < max(abs(offset_vision_dist) * dist_scale, dist_floor)
  vel_sane = abs(track.vRel + v_ego - lead.v[0]) < vel_limit or v_ego + track.vRel > 3
  lat_sane = abs(track.yRel + lead.y[0]) < max(y_floor, y_std_scale * max(float(lead.yStd[0]), 0.2)) + y_extra
  return dist_sane and vel_sane and lat_sane


def held_vrel_condition(track: Track) -> bool:
  """The held-vRel range-slope condition on one track this cycle (see HELD_VREL_*). Reads the raw track, not a lead."""
  if track.direct or track.xcp_active or track.dRel < HELD_VREL_MIN_D or track.vRel > HELD_VREL_CLOSING:
    return False
  slope = range_slope(track.range_history)
  if math.isnan(slope) or slope < HELD_VREL_SLOPE_MIN or slope - track.vRel < HELD_VREL_DISAGREE:
    return False
  return not urgent({'dRel': track.dRel, 'vRel': track.vRel}, urgency_v_rel(track))


def _xcp_target_by_slot(snapshot: dict[str, Any] | None, slot_key: tuple[Any, Any]) -> dict[str, Any] | None:
  if snapshot is None:
    return None
  for t in snapshot.get("targets") or ():
    if isinstance(t, dict) and (t.get("slot"), t.get("rtid", t.get("radar_track_id"))) == slot_key:
      return t
  return None


def xcp_bridge_target_ok(t: dict[str, Any], y_ref: float) -> bool:
  """The XCP gates for a bridged lead: measured, not ghost, fresh kinematics, old enough, laterally where the lead was, in lane."""
  if t.get("stage") != "measured" or bool(t.get("ghost", False)) or (int(t.get("flags", 0)) & 0x0020) != 0:
    return False
  try:
    kin_age_ms, age = float(t.get("kin_age_ms", 9999.0)), int(t.get("age", 0))
    xd, xy, xv = float(t["dRel_m"]), float(t["yRel_m"]), float(t["vRel_mps"])
  except (KeyError, TypeError, ValueError):
    return False
  if not all(math.isfinite(x) for x in (kin_age_ms, xd, xy, xv)) or (xy == 0.0 and "lat_valid" not in t):
    return False
  return (kin_age_ms <= XCP_ASSIST_MAX_KIN_AGE_MS and age >= XCP_ASSIST_MIN_AGE
          and abs(xy - y_ref) <= XCP_ASSIST_MAX_DY_M and abs(xy) <= KEEP_Y_MAX)


def _fresh_blend_state() -> dict[str, Any]:
  return {'src': 'none', 'n': XCP_RANGE_BLEND_FRAMES, 'start_d': 0.0, 'last_d': 0.0, 'outward': False}


class XcpRangeAuthority:
  """XCP_RANGE_* above: bridge a lead over camera-list dropouts from XCP (vision-corroborated) and blend dRel across source changes.
  Per lead index; call `apply` once per radard cycle on the final published leads, only with the XCP assist on."""
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.mem: list[dict[str, Any] | None] = [None, None]     # last XCP-backed camera-list lead: slot key, id, y, KF state
    self.bridge: list[dict[str, Any] | None] = [None, None]  # the running bridge: KF + last kin signature
    self.active = [False, False]                              # for replay/debug: this cycle's lead is a bridged XCP lead
    self.ended = [None, None]                                 # for replay/debug: why a bridge ended this cycle
    self.src = ['none', 'none']
    self.far_bound = [False, False]                           # for replay/debug: XCP_FAR_BOUND holds this cycle
    self.prev_far_d: list[float | None] = [None, None]         # last cycle's XCP_FAR_BOUND range
    self.guard = [False, False]                               # for replay/debug: the low-speed nearer-of guard holds this cycle
    self._v_ego = 0.0
    self.pub = [_fresh_blend_state(), _fresh_blend_state()]  # blend state of the published dRel (with the guard)
    self.ref = [_fresh_blend_state(), _fresh_blend_state()]  # shadow blend state without the guard: the published dRel is never farther than this
    self.last_pub: list[dict[str, Any] | None] = [None, None]  # last published lead (before the stop bound), held during a dwell
    self.pub_src = ['none', 'none']                            # base source (vision/camera/xcp) the published lead currently follows
    self.dwell_cand = [None, None]
    self.dwell_n = [0, 0]
    self.vis_hist: list[deque[tuple[float, float]]] = [deque(), deque()]  # (t, vision x) for the stop bound's stability test
    self._t = 0.0
    self.stop_bound = [False, False]                           # for replay/debug: the stop bound reduced dRel this cycle
    self.dwell_hold = [False, False]                           # for replay/debug: this cycle's lead is held by the dwell
    self.kb: list[dict[str, Any]] = [self._fresh_kin(), self._fresh_kin()]  # LEAD_STAB_KIN_BLEND state
    self.d_src = [0.0, 0.0]
    self.kin_ramp = [False, False]                             # for replay/debug: this cycle's vRel/vLead/vLeadK/aLeadK are mid-ramp

  @staticmethod
  def _fresh_kin() -> dict[str, Any]:
    return {'src': 'none', 'arm': 0, 'n': LEAD_STAB_KIN_BLEND_FRAMES, 'start': None, 'last': None}

  def _kin_blend(self, index: int, lead: dict[str, Any]) -> dict[str, Any]:
    """LEAD_STAB_KIN_BLEND: ramp vRel/vLead/vLeadK/aLeadK across a lead-source handoff (see the constants block)."""
    self.kin_ramp[index] = False
    st = self.kb[index]
    if not LEAD_STAB_KIN_BLEND or not lead.get('present', False):
      self.kb[index] = self._fresh_kin()
      return lead
    src = self.src[index]
    if st['src'] != src and st['src'] != 'none':
      st['arm'] = LEAD_STAB_KIN_ARM_FRAMES
    st['src'] = src
    target = {k: float(lead[k]) for k in _KIN_KEYS}
    last, last_d = st['last'], st.get('last_d')
    st['last_d'] = float(lead['dRel'])
    if last is None or (last_d is not None and self.d_src[index] < last_d - LEAD_STAB_KIN_NEARER_M):
      st['last'], st['n'] = target, LEAD_STAB_KIN_BLEND_FRAMES  # first sight, or clearly nearer: publish the source as is, abandon any ramp
      return lead
    if st['n'] >= LEAD_STAB_KIN_BLEND_FRAMES and st['arm'] > 0 and (
        max(abs(target[k] - last[k]) for k in ('vRel', 'vLead', 'vLeadK')) > LEAD_STAB_KIN_STEP_V
        or abs(target['aLeadK'] - last['aLeadK']) > LEAD_STAB_KIN_STEP_A):
      st['n'], st['start'] = 0, dict(last)
    if st['arm'] > 0:
      st['arm'] -= 1
    if st['n'] >= LEAD_STAB_KIN_BLEND_FRAMES:
      st['last'] = target
      return lead
    st['n'] += 1
    f = st['n'] / LEAD_STAB_KIN_BLEND_FRAMES
    out = {k: st['start'][k] + (target[k] - st['start'][k]) * f for k in _KIN_KEYS}
    st['last'] = out
    self.kin_ramp[index] = True
    lead = dict(lead)
    lead.update(out)
    return lead

  def _end(self, index: int, why: str) -> None:
    if self.bridge[index] is not None:
      self.ended[index] = why
    self.mem[index] = None
    self.bridge[index] = None

  def _bridge_lead(self, index: int, lead: dict[str, Any], tracks: dict[int, Track], snapshot, v_ego: float) -> dict[str, Any]:
    self.active[index] = False
    self.ended[index] = None
    present, radar = bool(lead.get('present', False)), bool(lead.get('radar', False))
    track = tracks.get(int(lead.get('radarTrackId', -1))) if present and radar else None
    if track is not None:
      kf = track.xcp_var_kf
      if self.bridge[index] is not None:
        self.ended[index] = 'camera_returned'
      self.bridge[index] = None
      self.mem[index] = {'slot': track.xcp_slot_key, 'id': int(lead['radarTrackId']), 'y': float(lead['yRel']), 'tau': float(lead['aLeadTau']),
                         'kf': (kf.v, kf.a, kf.p00, kf.p01, kf.p11), 'sig': track.xcp_kin_sig, 'ts': track.xcp_last_kin_ts_ns} \
        if track.xcp_active and track.xcp_slot_key is not None else None
      return lead
    mem = self.mem[index]
    if mem is None:
      return lead
    if not (present and not radar):  # only a lead that would flip to vision; no vision lead, no corroboration, nothing new
      self._end(index, 'no_vision')
      return lead
    t = _xcp_target_by_slot(snapshot, mem['slot'])
    if t is None or not xcp_bridge_target_ok(t, mem['y']):
      self._end(index, 'xcp_lost')
      return lead
    xd, xy, xv = float(t['dRel_m']), float(t['yRel_m']), float(t['vRel_mps'])
    if abs(float(lead['dRel']) - xd) > max(XCP_BRIDGE_VISION_ABS_M, XCP_BRIDGE_VISION_FRAC * xd):
      self._end(index, 'vision_disagrees')
      return lead
    br = self.bridge[index]
    if br is None:  # carry the camera-list lead's XCP KF over; never reseed it from the bank (C-015)
      kf = _XcpDopplerKF(mem['kf'][0], mem['kf'][1])
      kf.p00, kf.p01, kf.p11 = mem['kf'][2:]
      new_br: dict[str, Any] = {'kf': kf, 'sig': mem['sig'], 'ts': int(mem['ts'])}
      br = self.bridge[index] = new_br
    v_lead = xv + v_ego
    kin_chg, kin_poll = _parse_ns_int(t.get('kin_changed_ns')), _parse_ns_int(t.get('kin_updated_ns'))
    sig = (mem['slot'], kin_chg) if kin_chg > 0 else (mem['slot'], t.get('dRel_m'), t.get('vRel_mps'), t.get('ax_mps2'))
    if sig != br['sig']:
      ts = kin_chg if kin_chg > 0 else kin_poll
      dt_real = min(max((ts - br['ts']) * 1e-9, XCP_ASSIST_KF_MIN_DT_S), XCP_ASSIST_KF_MAX_DT_S) if ts > br['ts'] > 0 else self.dt
      max_neg_step = max(XCP_ASSIST_MAX_STEP_DV_MPS, min(XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt_real))
      br['kf'].update(v_lead, dt_real, max_neg_step=max_neg_step)
      br['sig'], br['ts'] = sig, ts
    mem['y'] = xy
    self.active[index] = True
    return {'dRel': xd, 'yRel': xy, 'vRel': xv, 'vLead': v_lead, 'vLeadK': float(br['kf'].v), 'aLeadK': max(float(br['kf'].a), BOSCH_A_LEAD_ACCEL_MIN),
            'aLeadTau': mem['tau'], 'present': True, 'deprecated': {'fcw': False}, 'modelProb': float(lead.get('modelProb', 0.0)),
            'radar': True, 'radarTrackId': mem['id']}

  def _guard_d(self, index: int, lead: dict[str, Any], model_leads, model_v_ego: float | None) -> float | None:
    """XCP_LOWSPEED_NEARER: the dRel to publish for an XCP-sourced lead behind a slow/stopped lead, or None when the guard does not hold."""
    if not XCP_LOWSPEED_NEARER or model_leads is None or model_v_ego is None:
      return None
    m = model_leads[index]
    xcp_d = float(lead['dRel'])
    if float(m.prob) <= XCP_LOWSPEED_PROB_MIN or not math.isfinite(xcp_d):
      return None
    vision_d = float(m.x[0]) - RADAR_TO_CAMERA
    vision_v = self._v_ego + (float(m.v[0]) - float(model_v_ego))
    if not math.isfinite(vision_d):
      return None
    v_abs = vision_v if math.isfinite(vision_v) else float(lead['vLead'])
    if abs(v_abs) >= XCP_LOWSPEED_VLEAD or min(xcp_d, vision_d) >= XCP_LOWSPEED_MAX_D:
      return None
    return min(xcp_d, vision_d)

  def _far_bound_d(self, index: int, lead: dict[str, Any], track: Track | None, model_leads) -> float | None:
    """XCP_FAR_BOUND: the nearer dRel to publish while confident vision contradicts a farther XCP range, else None."""
    was, self.far_bound[index] = self.far_bound[index], False
    if not XCP_FAR_BOUND or model_leads is None:
      return None
    m = model_leads[index]
    xcp_d, vision_d = float(lead['dRel']), float(m.x[0]) - RADAR_TO_CAMERA
    if not (float(m.prob) >= XCP_FAR_BOUND_PROB and math.isfinite(xcp_d) and 0.0 < vision_d < XCP_FAR_BOUND_MAX_D and
            abs(-float(m.y[0]) - float(lead['yRel'])) < XCP_FAR_BOUND_DY_M):
      return None
    margin = max(XCP_FAR_BOUND_ABS_M, XCP_FAR_BOUND_FRAC * vision_d) * (0.5 if was else 1.0)
    has_bank = track is not None and track.identifier < XCP_NATIVE_TRACK_ID_BASE and bool(track.range_history)
    bank_d = float(track.range_history[-1]) if track is not None and has_bank else math.nan
    if not xcp_d - vision_d > margin:
      return None
    self.far_bound[index] = True
    return min(xcp_d, max(vision_d, bank_d) if math.isfinite(bank_d) else vision_d)

  @staticmethod
  def _step(st: dict[str, Any], src: str, d_target: float, *, blend_farther_step: bool = False) -> float:
    """Blend a source handoff or an outward step toward the current measured distance."""
    if src != st['src'] and st['src'] != 'none':
      st['outward'] = False
      st['n'] = 0
      st['start_d'] = st['last_d']
      if XCP_BLEND_SKIP_NEARER and d_target < st['last_d'] - XCP_BLEND_SKIP_MARGIN_M:
        st['n'] = XCP_RANGE_BLEND_FRAMES  # nearer new source: no blend, publish it now
    elif st['outward'] and (not blend_farther_step or d_target <= st['last_d']):
      # A closer target can arrive before the ten frames finish. Never interpolate over it.
      st['outward'] = False
      st['n'] = XCP_RANGE_BLEND_FRAMES
    elif (blend_farther_step and st['src'] != 'none' and st['n'] >= XCP_RANGE_BLEND_FRAMES
          and d_target - st['last_d'] > XCP_RANGE_FARTHER_STEP_BLEND_M):
      st['outward'] = True
      st['n'] = 0
      st['start_d'] = st['last_d']
    st['src'] = src
    d = d_target
    if st['n'] < XCP_RANGE_BLEND_FRAMES:
      st['n'] += 1
      d = st['start_d'] + (d_target - st['start_d']) * st['n'] / XCP_RANGE_BLEND_FRAMES
      if st['n'] == XCP_RANGE_BLEND_FRAMES:
        st['outward'] = False
    st['last_d'] = d
    return d

  def _blend(self, index: int, lead: dict[str, Any], tracks: dict[int, Track], model_leads=None, model_v_ego: float | None = None) -> dict[str, Any]:
    pub, ref = self.pub[index], self.ref[index]
    self.guard[index] = False
    self.stop_bound[index] = False
    self.dwell_hold[index] = False
    if not lead.get('present', False):
      self.far_bound[index], self.prev_far_d[index] = False, None
      pub['src'] = ref['src'] = self.src[index] = 'none'
      if LEAD_STAB_BLEND_RESET:  # a lead that returns later starts fresh, not blended from a stale start_d / n
        self.pub[index], self.ref[index] = _fresh_blend_state(), _fresh_blend_state()
      self.last_pub[index], self.pub_src[index], self.dwell_cand[index], self.dwell_n[index] = None, 'none', None, 0
      return lead
    track = None
    if not lead.get('radar', False):
      src = 'vision'
    else:
      track = tracks.get(int(lead.get('radarTrackId', -1)))
      src = 'xcp' if self.active[index] or (track is not None and track.xcp_active) else 'camera'
    d_x = float(lead['dRel'])
    self.d_src[index] = d_x  # LEAD_STAB_KIN_BLEND: the source's own range, before the dRel blend
    held_prev = self.last_pub[index]
    if LEAD_STAB_DWELL and index == 0 and held_prev is not None and self.pub_src[index] != 'none' and src != self.pub_src[index]:
      d_prev = float(held_prev['dRel'])
      if d_x < d_prev - LEAD_STAB_DWELL_NEARER_M:  # clearly nearer: switch now
        self.dwell_cand[index], self.dwell_n[index] = None, 0
      else:
        self.dwell_n[index] = self.dwell_n[index] + 1 if self.dwell_cand[index] == src else 1
        self.dwell_cand[index] = src
        if self.dwell_n[index] < LEAD_STAB_DWELL_FRAMES:
          # keep publishing the previous lead (same source) for this cycle, dRel advanced by the new source's vRel
          held = dict(held_prev)
          d_hold = d_prev + float(lead['vRel']) * self.dt
          held['dRel'] = d_hold
          pub['last_d'] = ref['last_d'] = d_hold
          self.last_pub[index] = held
          self.dwell_hold[index] = True
          self.src[index] = self.pub_src[index]
          return self._stop_bound(index, held, model_leads)
    else:
      self.dwell_cand[index], self.dwell_n[index] = None, 0
    self.pub_src[index] = src
    d_low = d_g = self._guard_d(index, lead, model_leads, model_v_ego) if src == 'xcp' else None
    if src == 'xcp' or (track is not None and track.xcp_hold_age >= 0.0):  # an Anchor-Only hold still carries the XCP range
      d_f = self._far_bound_d(index, lead, track, model_leads)
      d_g = d_f if d_g is None else (d_g if d_f is None else min(d_g, d_f))
    else:
      self.far_bound[index] = False
    self.guard[index] = d_g is not None
    self.src[index] = src
    prev_g, self.prev_far_d[index] = self.prev_far_d[index], d_g if self.far_bound[index] else None
    # the low-speed guard keeps its own blend source: it is never restarted from here, and a handover between the two bounds blends
    g_src = src if d_g is None else src + ('+far' if d_low is None else '+guard')
    if d_low is None and d_g is not None and prev_g is not None and d_g < prev_g - XCP_FAR_BOUND_STEP_M:
      pub['n'], pub['start_d'], pub['outward'] = 0, pub['last_d'], False
    # Keep the guard and its unbounded reference in sync. A camera dropout bridge is excluded.
    smooth = src == 'xcp' and not self.active[index]
    d_ref = self._step(ref, src, d_x, blend_farther_step=smooth)
    d = self._step(pub, g_src, d_x if d_g is None else d_g, blend_farther_step=smooth)
    d = min(d, d_ref)  # a bound: never farther than the authority alone
    pub['last_d'] = d
    if d != d_x:
      lead = dict(lead)
      lead['dRel'] = d
    self.last_pub[index] = lead
    return self._stop_bound(index, lead, model_leads)

  def _stop_bound(self, index: int, lead: dict[str, Any], model_leads) -> dict[str, Any]:
    """LEAD_STAB_STOP_BOUND (rule R2): min-only dRel bound from a stable, high-probability vision lead while stopped."""
    if not LEAD_STAB_STOP_BOUND or model_leads is None or index != 0:
      return lead
    m = model_leads[index]
    hist = self.vis_hist[index]
    vx = float(m.x[0])
    if not (self._v_ego < LEAD_STAB_STOP_V_EGO and float(m.prob) >= LEAD_STAB_STOP_PROB and len(hist) >= LEAD_STAB_STOP_MIN_FRAMES
            and abs(-float(m.y[0]) - float(lead['yRel'])) < LEAD_STAB_STOP_DY_M and math.isfinite(vx)):
      return lead
    xs = [x for _, x in hist]
    if not all(math.isfinite(x) for x in xs) or max(xs) - min(xs) >= LEAD_STAB_STOP_STABLE_M:
      return lead
    bound = vx - STOP_BOUND_CAMERA_OFFSET_M
    if float(lead['dRel']) - bound > LEAD_STAB_STOP_MARGIN_M:
      lead = dict(lead)
      lead['dRel'] = bound
      self.stop_bound[index] = True
    return lead

  def apply(self, output: list[dict[str, Any]], tracks: dict[int, Track], snapshot, v_ego: float, model_leads=None,
            model_v_ego: float | None = None) -> list[dict[str, Any]]:
    self._v_ego = float(v_ego)
    self._t += self.dt
    if LEAD_STAB_STOP_BOUND and model_leads is not None:  # the stop bound's vision-x history grows every cycle, lead present or not
      h = self.vis_hist[0]
      h.append((self._t, float(model_leads[0].x[0])))
      while h and self._t - h[0][0] > LEAD_STAB_STOP_WINDOW_S:
        h.popleft()
    out = [self._kin_blend(index, self._blend(index, self._bridge_lead(index, lead, tracks, snapshot, v_ego), tracks, model_leads, model_v_ego))
           for index, lead in enumerate(output)]
    # Observed (limited road evidence): reversing at 0.5 m/s, xcp_fallback lead, published leadOne dRel -1.4 then -0.6 m, which fired FCW.
    # XCP range authority / the bridge publish the signed XCP dRel_m as is, so a target at or behind the sensor goes negative. Bound it to a
    # small positive range; the lead stays (D-041: publish a bound, never delete). Camera-list and vision leads are not touched by this.
    for i, lead in enumerate(out):
      if lead.get('present', False) and float(lead['dRel']) < XCP_MIN_PUBLISHED_D_M:
        out[i] = {**lead, 'dRel': XCP_MIN_PUBLISHED_D_M}
    return out


def vision_braking_priority(track: Track, lead: capnp._DynamicStructReader) -> bool:
  if not lead.a or not all(math.isfinite(value) for value in (lead.a[0], lead.v[0])):
    return True
  return lead.a[0] < min(track.aLeadK, 0.0) or track.vLead - lead.v[0] > 10.0


def match_vision_to_track(
  v_ego: float,
  lead: capnp._DynamicStructReader,
  tracks: dict[int, Track],
  preferred_track_id: int = -1,
  preferred_hyst: bool = False,
):
  if not tracks:
    return None
  track = max(tracks.values(), key=_vision_scorer(lead, v_ego))
  if track_matches_vision(track, lead, v_ego, dist_scale=0.25, dist_floor=5.0, vel_limit=10.0, y_std_scale=1.0, y_floor=1.0):
    return track
  preferred_track = tracks.get(preferred_track_id)
  if preferred_track is not None and preferred_track.cnt >= 3:
    if track_matches_vision(preferred_track, lead, v_ego, dist_scale=0.4, dist_floor=8.0, vel_limit=13.0, y_std_scale=2.0, y_floor=1.5,
                           y_extra=LEAD_STAB_VISION_HYST_M if (preferred_hyst and LEAD_STAB_VISION_HYST) else 0.0):
      return preferred_track
    # Keep a moving radar lead through a brief farther vision outlier; the policy bounds this grace.
    # Not when vision puts the lead in our lane (|y| < KEEP_Y_MAX) and the track sits outside it: that is a different car,
    # e.g. the next-lane box truck beside an on-centre vision lead that the 1.5 m floor alone kept (route 7b i5143).
    next_lane = abs(lead.y[0]) < KEEP_Y_MAX <= abs(preferred_track.yRel)
    if (preferred_track.vLead > 3.0 and not next_lane and not vision_braking_priority(preferred_track, lead) and
        lead.x[0] - RADAR_TO_CAMERA > preferred_track.dRel and track_matches_vision(
                preferred_track, lead, v_ego, dist_scale=1.0, dist_floor=8.0, vel_limit=13.0, y_std_scale=3.0, y_floor=1.5)):
      return preferred_track
  if in_path_radar_keep(preferred_track, lead):
    return preferred_track
  return None


def get_lead(
  v_ego: float,
  ready: bool,
  tracks: dict[int, Track],
  lead_msg: capnp._DynamicStructReader,
  model_v_ego: float,
  toggles: SimpleNamespace,
  low_speed_override: bool = True,
  lead_prob: float | None = None,
  preferred_track_id: int = -1,
  *,
  vision_state,
  preferred_hyst: bool = False,
) -> dict[str, Any]:
  lead_detection_probability = float(getattr(toggles, 'lead_detection_probability', 0.35))
  filtered_lead_prob = float(lead_msg.prob if lead_prob is None else lead_prob)
  if len(tracks) > 0 and ready and (filtered_lead_prob > lead_detection_probability):
    track = match_vision_to_track(v_ego, lead_msg, tracks, preferred_track_id=preferred_track_id, preferred_hyst=preferred_hyst)
  else:
    track = None
  lead_dict = {'present': False}
  if track is not None:
    lead_dict = track.get_RadarState(filtered_lead_prob)
  elif track is None and ready and (filtered_lead_prob > lead_detection_probability):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, filtered_lead_prob, vision_state)
  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if honda_bosch_a_low_speed_radar_lead_sane(c, v_ego)]
    model_lead_available = ready and filtered_lead_prob > lead_detection_probability
    preferred_track = tracks.get(preferred_track_id)
    if preferred_track is not None and honda_bosch_a_low_speed_radar_lead_sane(preferred_track, v_ego):
      preferred_matches_model = not model_lead_available or track_matches_vision(
        preferred_track, lead_msg, v_ego, dist_scale=0.25, dist_floor=5.0, vel_limit=10.0, y_std_scale=1.0, y_floor=1.0
      )
      preferred_is_current = (
        not lead_dict.get('present', False)
        or lead_dict.get('radarTrackId', -1) == preferred_track_id
        or (lead_dict.get('present', False) and (not lead_dict.get('radar', False)))
      )
      if preferred_is_current and preferred_matches_model:
        lead_dict = preferred_track.get_RadarState(filtered_lead_prob)

    def candidate_is_established(candidate: Track) -> bool:
      if candidate.cnt < HONDA_BOSCH_A_LOW_SPEED_MIN_COUNT:
        return False
      if not lead_dict.get('present', False):
        return True
      if lead_dict.get('radarTrackId', -1) == candidate.identifier:
        return True
      return model_lead_available and track_matches_vision(
        candidate, lead_msg, v_ego, dist_scale=0.25, dist_floor=5.0, vel_limit=10.0, y_std_scale=1.0, y_floor=1.0
      )

    low_speed_tracks = [c for c in low_speed_tracks if candidate_is_established(c)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)
      if not lead_dict['present'] or closest_track.dRel < lead_dict['dRel']:
        lead_dict = closest_track.get_RadarState()
  return lead_dict


def _parse_ns_int(val: Any) -> int:
  if val is None:
    return 0
  try:
    return int(val)
  except (TypeError, ValueError):
    return 0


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
  if not math.isfinite(kin_age_ms) or kin_age_ms > XCP_ANCHOR_MAX_KIN_AGE_MS:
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
  if not (math.isfinite(xd) and math.isfinite(xy) and math.isfinite(xv)) or xd <= 0.0:
    return False
  if "lat_valid" not in t and "lat_updated_ns" not in t and xy == 0.0:
    return False
  if bool(t.get("ghost", False)) or (flags & 0x0020) != 0:
    return False
  return age >= XCP_ASSIST_MIN_AGE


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
  if not (XCP_LEAD_TWEAKS and not pure_off):
    return 0.0, 0.0
  low_side_dv = XCP_LOW_SIDE_MAX_DV_MPS if pd <= XCP_LOW_SIDE_MAX_D_M else 0.0
  if (low_side_dv > 0.0 or XCP_LOW_SIDE_MODEL_FAR) and XCP_LOW_SIDE_MODEL_MAX_DV_MPS > low_side_dv and model_leads and xv < pv - low_side_dv:
    # T1b (<=70 m) / T1c (>70 m): XCP reads more closing than camera; allow up to 10 m/s when a confident model lead witnesses it.
    tol_d = max(10.0, XCP_LOW_SIDE_MODEL_D_FRAC * xd)
    for md, mv in model_leads:
      if abs(md - xd) <= tol_d and mv <= pv - XCP_LOW_SIDE_MODEL_MARGIN_MPS and xv >= mv - XCP_LOW_SIDE_MODEL_XCP_TOL_MPS:
        low_side_dv = XCP_LOW_SIDE_MODEL_MAX_DV_MPS
        break
  high_side_dv = 0.0
  if (
    XCP_HIGH_SIDE_NEWBORN
    and track_age_s is not None
    and track_age_s <= XCP_HIGH_SIDE_NEWBORN_S
    and pd >= XCP_HIGH_SIDE_URGENT_D_M
    and (pv >= 0.0 or (-pd / pv) >= XCP_HIGH_SIDE_URGENT_TTC_S)
    and model_leads
    and xv > pv
  ):
    # T1d: newborn camera-bank track reading too low while XCP + confident model lead agree it is faster and not urgent.
    tol_d = max(10.0, XCP_LOW_SIDE_MODEL_D_FRAC * xd)
    for md, mv in model_leads:
      if abs(md - xd) <= tol_d and mv >= pv + XCP_LOW_SIDE_MODEL_MARGIN_MPS and xv <= mv + XCP_LOW_SIDE_MODEL_XCP_TOL_MPS:
        high_side_dv = XCP_HIGH_SIDE_NEWBORN_MAX_DV_MPS
        break
  return low_side_dv, high_side_dv


def _xcp_velocity_fresh(xcp_match: dict[str, Any], now_ns: int) -> bool:
  """R1: age of the velocity read a target carries, from the fields the code already has.
  Uses kin_changed_ns (the last time the kinematics changed) when present, else kin_age_ms.
  Fresh while younger than XCP_R1_FRESH_MAX_S."""
  kin_chg = _parse_ns_int(xcp_match.get("kin_changed_ns"))
  if kin_chg > 0 and now_ns > 0:
    age_s = (now_ns - kin_chg) * 1e-9
  else:
    try:
      age_s = float(xcp_match.get("kin_age_ms", 9999.0)) / 1000.0
    except (TypeError, ValueError):
      age_s = float("inf")
  return age_s < XCP_R1_FRESH_MAX_S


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
