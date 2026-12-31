"""Compare Sunny and XCP lead selection on a local CR-V rlog. No sockets, controls or parameter changes."""
import argparse
import json
import math
from pathlib import Path

from openpilot.nrdr.features.radar.xcp import XcpFusion, XcpSettings
from openpilot.nrdr.tests.radar_replay import ReplaySubMaster, bosch_a_radard
from openpilot.tools.lib.logreader import LogReader

INPUTS = ("carState", "radarTracks", "xcpRadar", "modelV2")


def changes_lead(a, b):
  if (a.present, a.radar, a.radarTrackId) != (b.present, b.radar, b.radarTrackId):
    return True
  return a.present and any(not math.isclose(getattr(a, k), getattr(b, k), abs_tol=1e-4)
                           for k in ("dRel", "yRel", "vRel", "vLeadK", "aLeadK"))


def compare(events, anchor_only=False):
  """Run the shared CR-V radar policy at model timestamps with only the four portable event types."""
  sm = ReplaySubMaster(INPUTS)
  sm.valid = dict.fromkeys(INPUTS, False)

  def new_pair():
    base, candidate = bosch_a_radard(delay=.1), bosch_a_radard(delay=.1)
    candidate.xcp_fusion = XcpFusion(XcpSettings(anchor_only, False), ego_history_length=candidate.v_ego_hist.maxlen)
    return base, candidate

  base, candidate = new_pair()
  counts = dict.fromkeys(("xcp_messages", "model_frames", "skipped", "active", "fallback", "paired", "native",
                          "held", "early", "lead_one_changed", "fallback_mismatch"), 0)
  last_model = 0
  for event in events:
    service = event.which()
    if service not in INPUTS:
      continue
    now = event.logMonoTime
    sm.update_msgs(now * 1e-9, [event])
    sm.valid[service] = event.valid
    counts["xcp_messages"] += int(service == "xcpRadar")
    if service != "modelV2":
      continue
    counts["model_frames"] += 1
    if last_model and now - last_model > 500_000_000:
      base, candidate = new_pair()
    last_model = now
    if any(not sm.valid[k] or now - sm.logMonoTime[k] > 500_000_000 for k in ("carState", "radarTracks", "modelV2")):
      counts["skipped"] += 1
      candidate.xcp_fusion.reset()
      continue
    for radar in (base, candidate):
      radar.update(sm, sm["radarTracks"])
    status = candidate.radar_state.xcp
    counts["active" if status.active else "fallback"] += 1
    counts["paired"] += int(status.pairedTracks > 0)
    counts["native"] += int(status.nativeTracks > 0)
    counts["held"] += int(status.heldLead)
    counts["early"] += int(status.earlyLead)
    changed = changes_lead(base.radar_state.leadOne, candidate.radar_state.leadOne)
    counts["lead_one_changed"] += int(changed)
    if not status.active:
      counts["fallback_mismatch"] += int(changed or changes_lead(base.radar_state.leadTwo, candidate.radar_state.leadTwo))
  return counts


def replay(path: Path, anchor_only=False):
  log = LogReader.from_bytes(path.read_bytes())
  # Custom event ordinals differ between ATM and Sunny. Never access those payloads.
  events = (e for e in log if e.which() in INPUTS)
  return compare(sorted(events, key=lambda e: (e.logMonoTime, e.which() == "modelV2")), anchor_only)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path)
  parser.add_argument("--anchor-only", action="store_true")
  args = parser.parse_args()
  print(json.dumps(replay(args.rlog, args.anchor_only), indent=2))
