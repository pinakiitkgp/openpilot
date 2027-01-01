"""Optional decoded Honda radar telemetry. No diagnostic requests or device access."""
import math
from collections import deque
from dataclasses import dataclass
from types import SimpleNamespace

import capnp

from opendbc.car.honda import pbm_long
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.values import HondaFlags

# A larger discrepancy is inconsistent with synchronized samples on the same car.
MAX_EGO_DISAGREEMENT_MPS = 3.0
MAX_TARGETS = 40
KEYS = {Mode.STAGING: "PbmStagingXcp", Mode.MVL: "PbmMvlXcp", Mode.BOSCH_A: "PbmBoschXcp"}


@dataclass(frozen=True)
class XcpSettings:
  anchor_only: bool
  show_points: bool


def settings(cp, params) -> XcpSettings | None:
  """The active vehicle configuration is authoritative, even with preferences from an earlier drive."""
  if not pbm_long.eligible(cp) or pbm_long.zoompilot_enabled(cp) or cp.radarUnavailable or params.get_bool("IsReleaseBranch"):
    return None
  mode = Mode.STAGING
  if pbm_long.enabled(cp):
    mode = Mode.MVL if cp.flags & HondaFlags.MVL_LONGITUDINAL else Mode.BOSCH_A
  key = KEYS[mode]
  if params.get("PbmLongMode", return_default=True) != mode or not params.get_bool(key):
    return None
  return XcpSettings(params.get_bool(key + "AnchorOnly"), params.get_bool(key + "Points"))


def _display_points(status, rr, msg):
  """ATM's UI extrapolation is display-only. No projected point goes back into lead selection."""
  for row, pt in zip(status.init("camera", len(rr.points)), rr.points, strict=True):
    row.id, row.dRel, row.yRel = pt.trackId, pt.dRel, pt.yRel
  points = []
  for slot in msg.targets:
    if slot.ghost or slot.flags & 0x20 or slot.age < 3 or not slot.latUpdatedNs or not slot.kinUpdatedNs:
      continue
    age = msg.monoNs - slot.kinUpdatedNs
    lat_age = msg.monoNs - slot.latUpdatedNs
    if not (0 <= age <= 600_000_000 and 0 <= lat_age <= 600_000_000):
      continue
    d = slot.dRelM + slot.vRelMps * age * 1e-9
    y = slot.yRelM + slot.vyRelMps * lat_age * 1e-9
    if d > 0. and (msg.vEgo < 3. or abs(msg.vEgo + slot.vRelMps) >= 1.5 or abs(y) < 2.2):
      points.append((slot.radarTrackId or slot.slot, d, y, slot.latUpdatedNs))
  for row, point in zip(status.init("radar", len(points)), points, strict=True):
    row.id, row.dRel, row.yRel, row.lateralTime = point


class XcpFusion:
  """Keep a second track history so a failed optional feed never contaminates Sunny's fallback."""
  def __init__(self, config: XcpSettings, *, ego_history_length: int):
    from openpilot.nrdr.features.radar.xcp_policy import XcpPolicy
    self.config = config
    self.policy_type = XcpPolicy
    self.policy = None
    self.tracks = {}
    self.last_frame = -1
    self.last_stamp = 0
    # The normal radar history starts with a synthetic zero. Seeding a Doppler
    # speed hold with that zero during a moving restart biases it by ego speed.
    self.v_ego_hist: deque[float] = deque(maxlen=ego_history_length)

  def record_ego(self, cs, valid: bool):
    if valid and cs.canValid and not cs.canTimeout and math.isfinite(cs.vEgo):
      self.v_ego_hist.append(cs.vEgo)
    else:
      self.v_ego_hist.clear()

  def reset(self):
    self.policy = None
    self.tracks.clear()

  def _snapshot(self, sm, now):
    from openpilot.nrdr.features.radar.xcp_tracks import XCP_ASSIST_MAX_FUTURE_SKEW_NS, XCP_ASSIST_MAX_SNAPSHOT_AGE_NS, snapshot_from_message
    if not sm.seen.get("xcpRadar") or not sm.valid.get("xcpRadar"):
      return None
    frame = sm.recv_frame["xcpRadar"]
    msg = sm["xcpRadar"]
    stamp = msg.monoNs
    if stamp <= 0 or not -XCP_ASSIST_MAX_FUTURE_SKEW_NS <= now - stamp <= XCP_ASSIST_MAX_SNAPSHOT_AGE_NS:
      return None
    if stamp < self.last_stamp or (frame != self.last_frame and stamp == self.last_stamp):
      return None
    if stamp - self.last_stamp > XCP_ASSIST_MAX_SNAPSHOT_AGE_NS:
      self.reset()
    if (not math.isfinite(msg.vEgo) or abs(msg.vEgo - sm["carState"].vEgo) > MAX_EGO_DISAGREEMENT_MPS or
        len(msg.targets) > MAX_TARGETS or msg.consecutiveF4Timeouts):
      return None
    seen = set()
    for slot in msg.targets:
      if slot.slot >= MAX_TARGETS or slot.slot in seen:
        return None
      seen.add(slot.slot)
      if not all(map(math.isfinite, (slot.dRelM, slot.vRelMps, slot.yRelM, slot.vyRelMps, slot.axMps2, slot.kinAgeMs))):
        return None
      if (slot.kinAgeMs < 0 or max(slot.latUpdatedNs, slot.kinUpdatedNs, slot.kinChangedNs) > stamp or
          abs(slot.axMps2) > 50 or abs(slot.vRelMps) > 150 or abs(slot.yRelM) > 500 or abs(slot.dRelM) > 1000 or abs(slot.vyRelMps) > 150):
        return None
    self.last_frame, self.last_stamp = frame, stamp
    return snapshot_from_message(msg, now, anchor_only=self.config.anchor_only)

  def update(self, sm, rr, radar, model_v_ego):
    from openpilot.nrdr.features.radar.xcp_tracks import XCP_NATIVE_TRACK_ID_BASE
    status = radar.radar_state.init("xcp")
    status.anchorOnly = self.config.anchor_only
    status.showPoints = self.config.show_points
    cs = sm["carState"]
    errors = rr.errors
    if (not self.v_ego_hist or not radar.radar_state_valid or not cs.canValid or cs.canTimeout or not math.isfinite(cs.vEgo) or
        errors.radarFault or errors.canError or errors.wrongConfig or errors.radarUnavailableTemporary or
        len(sm["modelV2"].leadsV3) < 2):
      self.reset()
      return None
    now = max(sm.logMonoTime["modelV2"], sm.logMonoTime["radarTracks"])
    try:
      snapshot = self._snapshot(sm, now)
    except (capnp.KjException, UnicodeDecodeError):
      # Cap'n Proto validates pointers and text lazily. A corrupt optional input must not stop radard.
      snapshot = None
    if snapshot is None:
      self.reset()
      return None
    status.receiving = True
    status.sampleMonoTime = self.last_stamp
    if self.config.show_points:
      _display_points(status, rr, sm["xcpRadar"])
    if not snapshot["targets"]:
      self.reset()
      return None
    status.active = True
    if self.policy is None:
      self.policy = self.policy_type(anchor_only=self.config.anchor_only)
    context = SimpleNamespace(tracks=self.tracks, v_ego=radar.v_ego, v_ego_hist=self.v_ego_hist, ready=radar.ready,
                              kalman_params=radar.kalman_params, lead_prob_filters=radar.lead_prob_filters)
    self.policy.update_tracks(sm, rr, context, snapshot, now)
    output = self.policy.leads(sm, context, model_v_ego)
    status.pairedTracks = sum(t.xcp_active for i, t in self.tracks.items() if i < XCP_NATIVE_TRACK_ID_BASE)
    status.nativeTracks = sum(i >= XCP_NATIVE_TRACK_ID_BASE for i in self.tracks)
    status.heldLead, status.earlyLead = self.policy.lead_hold_active, self.policy.lead_early_active
    return output
