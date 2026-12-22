"""Array B layouts derived on the car for a radar firmware that is not in the logger's table, and the proof they must pass.

Flow (Honda Bosch-A, unmapped radar FW):
  1. enable_bosch_a_xcp.py --auto surveys the flash. When the reconstruction is status "ok" it writes
     <DIR>/derived_layouts/<FW>.json with status "candidate" (write_candidate).
  2. Same run, parked: parked_check() re-reads the derived RAM region read-only (SHORT_UPLOAD, no writes) and requires the decoded
     bank to be self-consistent. Fail -> "rejected_parked".
  3. On drives xcpd runs the logger read-only (assist and lead policy stay OFF) and DriveVerifier compares the XCP primary track with
     radard's radarState.leadOne (camera-derived, no XCP input while the assist is off). Enough agreement over enough drives ->
     "verified" (the only status that unlocks the toggles); clear disagreement -> "rejected_drive".
The logger loads a derived layout only for a FW the static table lacks, and only while the status is candidate or verified.
Everything fails closed: unreadable or malformed files, unknown statuses and odd fields all read as "no layout / not verified".
"""
from __future__ import annotations

import time
from pathlib import Path

from openpilot.starpilot.car.honda import xcp_auto_setup

SUBDIR = "derived_layouts"
CANDIDATE = "candidate"
VERIFIED = "verified"
REJECTED_PARKED = "rejected_parked"
REJECTED_DRIVE = "rejected_drive"
USABLE_STATUSES = (CANDIDATE, VERIFIED)
KEEP_ON_RERUN = (CANDIDATE, VERIFIED, REJECTED_DRIVE)

RAM_LO = 0x40030000  # Array B lives in this RAM window (the same bounds reconstruct_array_b_layout accepts)
RAM_HI = 0x4003C000
NUM_SLOTS = 40
STRIDE = 136
FLAGS_OFFSET = 106
VALID_BIT = 0x2000
_KIN_BY_HDR = {8: (18, 24), 16: (16, 22)}  # bank header bytes -> (kin_offset, lat_offset)

# --- parked check (read-only, one run) ---
PARKED_SCANS = 5
PARKED_SCAN_INTERVAL_S = 0.2
PARKED_MIN_SANE_SLOT_FRAC = 0.95  # of the 40 slots, per scan: kin fields inside the physical ranges below (all-zero is sane)
PARKED_MIN_STABLE_FRAC = 0.80  # of the live slots: stage valid, age not going backwards, X follows Vx
PARKED_MAX_X_RAW = 32000  # 250 m at 1/128 m
PARKED_MAX_VX_RAW = 25600  # 100 m/s at 1/256 m/s
PARKED_MAX_ABS_Y_RAW = 12800  # 100 m
PARKED_X_TOL_M = 1.5  # |dX - mean(Vx)*dt| <= PARKED_X_TOL_M + PARKED_X_TOL_FRAC*|Vx*dt|
PARKED_X_TOL_FRAC = 0.25

# --- drive verifier ---
VERIFY_MAX_DREL_ERR_M = 1.5
VERIFY_MAX_DREL_ERR_FRAC = 0.05
VERIFY_MAX_VREL_ERR_MPS = 1.0
VERIFY_MATCH_MAX_RANGE_M = 40.0  # both leads must be inside this range: camera range runs short of XCP farther out (radar.py:229-233)
VERIFY_PROMOTE_MATCHED_S = 600.0
VERIFY_PROMOTE_MIN_DRIVES = 2
VERIFY_PROMOTE_AGREE_FRAC = 0.95
VERIFY_REJECT_MATCHED_S = 300.0
VERIFY_REJECT_AGREE_FRAC = 0.80
VERIFY_DRIVE_MIN_MATCHED_S = 30.0  # a drive counts toward VERIFY_PROMOTE_MIN_DRIVES once it has matched this long
VERIFY_MAX_FRAME_DT_S = 0.2  # one frame is credited at most this long
VERIFY_LEAD_MAX_AGE_S = 0.25  # radarState older than this is not a lead
VERIFY_XCP_MAX_KIN_AGE_MS = 200.0
VERIFY_XCP_MAX_ABS_Y_M = 2.0
PERSIST_INTERVAL_S = 10.0


def _dir(directory: Path | None) -> Path:
  return (xcp_auto_setup.DIR if directory is None else Path(directory)) / SUBDIR


def sanitize_fw(radar_fw: str) -> str:
  cleaned = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(radar_fw).strip())
  return cleaned or "unknown_fw"


def layout_path(radar_fw: str, directory: Path | None = None) -> Path:
  return _dir(directory) / f"{sanitize_fw(radar_fw)}.json"


def _layout_ok(layout) -> bool:
  """The stored layout must be one of the two known bank shapes inside the Array B RAM window."""
  try:
    base, rec0, kin, lat = (layout[k] for k in ("array_b_base", "rec0", "kin_offset", "lat_offset"))
  except (KeyError, TypeError):
    return False
  if not all(type(v) is int for v in (base, rec0, kin, lat)):
    return False
  hdr = rec0 - base
  return hdr in _KIN_BY_HDR and _KIN_BY_HDR[hdr] == (kin, lat) and base >= RAM_LO and rec0 + NUM_SLOTS * STRIDE <= RAM_HI


def read_doc(radar_fw: str, directory: Path | None = None) -> dict | None:
  doc = xcp_auto_setup._read(layout_path(radar_fw, directory))
  if doc is None or sanitize_fw(str(doc.get("fw"))) != sanitize_fw(radar_fw) or not _layout_ok(doc.get("layout")):
    return None
  return doc


def status(radar_fw: str, directory: Path | None = None) -> str | None:
  doc = read_doc(radar_fw, directory)
  return None if doc is None else doc.get("status")


def load_usable(radar_fw: str, directory: Path | None = None) -> tuple[int, int, int, int] | None:
  """(array_b_base, rec0, kin_offset, lat_offset) for the logger, only while the status is candidate or verified."""
  doc = read_doc(radar_fw, directory)
  if doc is None or doc.get("status") not in USABLE_STATUSES:
    return None
  lay = doc["layout"]
  return lay["array_b_base"], lay["rec0"], lay["kin_offset"], lay["lat_offset"]


def _write(radar_fw: str, doc: dict, directory: Path | None, now) -> dict:
  doc["updated_at"] = now()
  xcp_auto_setup._atomic_write(layout_path(radar_fw, directory), doc)
  return doc


def write_candidate(radar_fw: str, reconstructed: dict, page_records: list[dict], directory: Path | None = None,
                    now=xcp_auto_setup._now) -> dict | None:
  """Store a survey reconstruction with status "ok" as a candidate. Returns the stored doc, or None if it is not storable.

  Re-run: an existing file with the same layout keeps its status and progress unless it was rejected_parked (a fresh try).
  """
  if not isinstance(reconstructed, dict) or reconstructed.get("status") != "ok":
    return None  # low_confidence and every other status never become candidates
  try:
    layout = {
      "array_b_base": int(reconstructed["array_b_base"], 16),
      "rec0": int(reconstructed["rec0"], 16),
      "kin_offset": int(reconstructed["kin_offset"]),
      "lat_offset": int(reconstructed["lat_offset"]),
    }
  except (KeyError, TypeError, ValueError):
    return None
  if not _layout_ok(layout):
    return None
  existing = read_doc(radar_fw, directory)
  if existing is not None and existing.get("layout") == layout and existing.get("status") in KEEP_ON_RERUN:
    return existing
  pages = [{"page_addr": p.get("page_addr"), "sha256": p.get("sha256")} for p in page_records]
  doc = {
    "schema_version": 1,
    "fw": radar_fw,
    "status": CANDIDATE,
    "layout": layout,
    "hits": int(reconstructed.get("hits", 0)),
    "source_pages": pages,
    "created_at": now(),
    "verification": {"matched_s": 0.0, "agree_s": 0.0, "drives": 0},
  }
  return _write(radar_fw, doc, directory, now)


def set_status(radar_fw: str, new_status: str, directory: Path | None = None, now=xcp_auto_setup._now, **extra) -> dict | None:
  doc = read_doc(radar_fw, directory)
  if doc is None:
    return None
  doc["status"] = new_status
  doc.update(extra)
  return _write(radar_fw, doc, directory, now)


# ---------------------------------------------------------------- parked check

def _in_range_kin(x: int, vx: int) -> bool:
  return 0 <= x <= PARKED_MAX_X_RAW and abs(vx) <= PARKED_MAX_VX_RAW


def parked_check(read, layout: dict, *, scans: int = PARKED_SCANS, interval_s: float = PARKED_SCAN_INTERVAL_S,
                 sleep=time.sleep, clock=time.monotonic) -> dict:
  """Read the derived Array B bank `scans` times and test that it decodes like a real bank. Read-only.

  read(addr, size) -> bytes (SHORT_UPLOAD). Per scan it reads every slot's kinematics (6 B) and flags (2 B), and for live slots the
  age/subflags and lateral words, all decoded with the logger's own decoders. A live slot is flags & 0x2000 with a nonzero range.
  Pass needs ALL of: no read failures; >= PARKED_MIN_SANE_SLOT_FRAC of the slots inside the physical ranges in every scan; at least
  one live slot in every scan (an all-zero region proves nothing, so it fails closed); and over the scans, for the slots live in
  all of them, >= PARKED_MIN_STABLE_FRAC with a valid flag stage, age never going backwards and X following Vx.
  Returns {"ok": bool, "reason": str, ...numbers}.
  """
  from openpilot.starpilot.car.honda import xcp_radar_logger as lg

  rec0, kin_off, lat_off = layout["rec0"], layout["kin_offset"], layout["lat_offset"]
  history: list[dict[int, dict]] = []
  sane_min = 1.0
  try:
    for i in range(scans):
      if i:
        sleep(interval_s)
      live: dict[int, dict] = {}
      sane = 0
      for slot in range(NUM_SLOTS):
        base = rec0 + slot * STRIDE
        t = clock()
        x, vx, ax = lg.decode_kin6(read(base + kin_off, 6))
        flags = int.from_bytes(read(base + FLAGS_OFFSET, 2), "big")
        y = 0
        if flags & VALID_BIT and x != 0:
          y, raw24, vy = lg.decode_lat6(read(base + lat_off, 6))
          age = int.from_bytes(read(base + 2, 2), "big")
          sub = int.from_bytes(read(base + 6, 2), "big")
          live[slot] = {"t": t, "x": x, "vx": vx, "flags": flags, "age": age, "sub": sub, "y": y}
        if _in_range_kin(x, vx) and abs(y) <= PARKED_MAX_ABS_Y_RAW:
          sane += 1
      sane_min = min(sane_min, sane / NUM_SLOTS)
      history.append(live)
      if sane / NUM_SLOTS < PARKED_MIN_SANE_SLOT_FRAC:
        return {"ok": False, "reason": "kin_out_of_range", "scan": i, "sane_frac": round(sane / NUM_SLOTS, 3)}
      if not live:
        return {"ok": False, "reason": "no_live_slot", "scan": i}
  except (RuntimeError, TimeoutError, OSError, ValueError) as exc:
    return {"ok": False, "reason": "read_failure", "detail": str(exc)[:120]}

  stable = [s for s in history[0] if all(s in h for h in history)]
  if not stable:
    return {"ok": False, "reason": "no_stable_slot", "live_first_scan": len(history[0])}
  good = 0
  for slot in stable:
    first, last = history[0][slot], history[-1][slot]
    dt = last["t"] - first["t"]
    if lg.decode_flags(last["flags"], last["sub"], last["age"])["stage"] == "other":
      continue
    if any(lg.decode_flags(h[slot]["flags"], h[slot]["sub"], h[slot]["age"])["stage"] == "other" for h in history):
      continue
    ages = [h[slot]["age"] for h in history]
    if any(b < a for a, b in zip(ages, ages[1:], strict=False)):
      continue
    mean_vx = sum(h[slot]["vx"] for h in history) / len(history) / 256.0
    dx = (last["x"] - first["x"]) / 128.0
    if abs(dx - mean_vx * dt) > PARKED_X_TOL_M + PARKED_X_TOL_FRAC * abs(mean_vx * dt):
      continue
    good += 1
  frac = good / len(stable)
  return {
    "ok": frac >= PARKED_MIN_STABLE_FRAC,
    "reason": "ok" if frac >= PARKED_MIN_STABLE_FRAC else "unstable_slots",
    "scans": scans,
    "live_slots": len(stable),
    "stable_frac": round(frac, 3),
    "sane_frac_min": round(sane_min, 3),
  }


def record_parked_result(radar_fw: str, result: dict, directory: Path | None = None, now=xcp_auto_setup._now) -> dict | None:
  """Keep the candidate on a pass; a fail sets rejected_parked (toggles stay locked, the survey file stays for the devs)."""
  if read_doc(radar_fw, directory) is None:
    return None
  return set_status(radar_fw, CANDIDATE if result.get("ok") else REJECTED_PARKED, directory, now, parked_check=result)


# ---------------------------------------------------------------- drive verifier

def xcp_primary(targets: list[dict]) -> tuple[float, float] | None:
  """(dRel, vRel) of the nearest in-lane measured XCP track, chosen from XCP fields only (no openpilot input).

  This is the logger's own "xcp_fallback" geometry, not its "op_lead" pick (which follows the camera track list).
  """
  best = None
  for t in targets:
    d = t.get("dRel_m")
    if (d is None or d <= 0.0 or t.get("fw_stage") != "measured" or t.get("ghost")
        or abs(t.get("yRel_m", 99.0)) >= VERIFY_XCP_MAX_ABS_Y_M or t.get("kin_age_ms", 1e9) > VERIFY_XCP_MAX_KIN_AGE_MS):
      continue
    if best is None or d < best[0]:
      best = (d, t["vRel_mps"])
  return best


def agrees(xcp: tuple[float, float], lead: tuple[float, float]) -> bool:
  d_err = abs(xcp[0] - lead[0])
  tol = max(VERIFY_MAX_DREL_ERR_M, VERIFY_MAX_DREL_ERR_FRAC * lead[0])
  return d_err <= tol and abs(xcp[1] - lead[1]) <= VERIFY_MAX_VREL_ERR_MPS


class DriveVerifier:
  """Accumulates matched-lead agreement for a candidate layout and promotes or rejects it. One instance per drive (xcpd run).

  Inputs: on_lead(t_s, (dRel, vRel) | None) from radarState.leadOne (t_s = the event's own logMonoTime, only for a valid event),
  observe(now_s, targets) from each published xcpRadar frame (same monotonic clock).
  A drive counts toward VERIFY_PROMOTE_MIN_DRIVES once per drive_id (e.g. the route name): a restarted xcpd in the same drive
  carries the same id and is not a second drive. Without a drive_id (unknown) no drive is ever counted.
  Progress lives in the layout json (verification{matched_s, agree_s, drives}); it is saved at most every PERSIST_INTERVAL_S, at a
  status change and at flush(force=True) (drive end), and resumed by the next instance.
  """

  def __init__(self, radar_fw: str, directory: Path | None = None, now=xcp_auto_setup._now, drive_id: str | None = None) -> None:
    self.fw = radar_fw
    self.drive_id = drive_id or None
    self.directory = directory
    self._now = now
    doc = read_doc(radar_fw, directory)
    self.active = doc is not None and doc.get("status") == CANDIDATE
    ver = (doc or {}).get("verification") or {}
    self.matched_s = float(ver.get("matched_s", 0.0) or 0.0)
    self.agree_s = float(ver.get("agree_s", 0.0) or 0.0)
    self.drives = int(ver.get("drives", 0) or 0)
    self._counted_drive_id = ver.get("counted_drive_id") if isinstance(ver.get("counted_drive_id"), str) else None
    self._session_matched_s = 0.0
    self._last_frame_s: float | None = None
    self._lead: tuple[float, tuple[float, float]] | None = None
    self._last_persist_s: float | None = None
    self._dirty = False

  def on_lead(self, now_s: float, lead: tuple[float, float] | None) -> None:
    self._lead = None if lead is None else (now_s, lead)

  def observe(self, now_s: float, targets: list[dict]) -> None:
    if not self.active:
      return
    prev, self._last_frame_s = self._last_frame_s, now_s
    dt = 0.0 if prev is None else min(max(now_s - prev, 0.0), VERIFY_MAX_FRAME_DT_S)
    xcp = xcp_primary(targets)
    lead = self._lead[1] if self._lead is not None and now_s - self._lead[0] <= VERIFY_LEAD_MAX_AGE_S else None
    if dt > 0.0 and xcp is not None and lead is not None and max(xcp[0], lead[0]) <= VERIFY_MATCH_MAX_RANGE_M:
      self.matched_s += dt
      self._session_matched_s += dt
      if agrees(xcp, lead):
        self.agree_s += dt
      self._dirty = True
      if (self.drive_id is not None and self.drive_id != self._counted_drive_id
          and self._session_matched_s >= VERIFY_DRIVE_MIN_MATCHED_S):
        self._counted_drive_id = self.drive_id
        self.drives += 1
        self._persist(now_s)  # save the counted id at once: a restart right after must not count this drive again
      self._decide(now_s)
    if self.active and self._dirty and (self._last_persist_s is None or now_s - self._last_persist_s >= PERSIST_INTERVAL_S):
      self._persist(now_s)

  @property
  def agree_frac(self) -> float:
    return self.agree_s / self.matched_s if self.matched_s > 0.0 else 0.0

  def _decide(self, now_s: float) -> None:
    if self.matched_s >= VERIFY_REJECT_MATCHED_S and self.agree_frac < VERIFY_REJECT_AGREE_FRAC:
      self._persist(now_s, REJECTED_DRIVE)
    elif (self.matched_s >= VERIFY_PROMOTE_MATCHED_S and self.drives >= VERIFY_PROMOTE_MIN_DRIVES
          and self.agree_frac >= VERIFY_PROMOTE_AGREE_FRAC):
      self._persist(now_s, VERIFIED)

  def flush(self, force: bool = True) -> None:
    """Save pending progress (call at drive end)."""
    if self.active and self._dirty and force:
      self._persist(self._last_frame_s or 0.0)

  def _persist(self, now_s: float, new_status: str | None = None) -> None:
    doc = read_doc(self.fw, self.directory)
    if doc is None or doc.get("status") != CANDIDATE:
      self.active = False  # replaced or finalized elsewhere: never write over it
      return
    doc["verification"] = {"matched_s": round(self.matched_s, 3), "agree_s": round(self.agree_s, 3), "drives": self.drives,
                           "counted_drive_id": self._counted_drive_id}
    if new_status is not None:
      doc["status"] = new_status
      self.active = False
    try:
      _write(self.fw, doc, self.directory, self._now)
    except OSError:
      return  # keep the counters in memory; the next persist retries
    self._last_persist_s = now_s
    self._dirty = False


# ---------------------------------------------------------------- UI text

def ui_message(radar_fw: str | None, directory: Path | None = None) -> str | None:
  """Locked-row text for an unlocked-but-unverified unmapped FW, or None when there is nothing derived to report."""
  if not radar_fw:
    return None
  doc = read_doc(radar_fw, directory)
  if doc is None:
    return None
  st = doc.get("status")
  if st == CANDIDATE:
    ver = doc.get("verification") or {}
    mins = int(float(ver.get("matched_s", 0.0) or 0.0) // 60)
    total = int(VERIFY_PROMOTE_MATCHED_S // 60)
    return (f"Verifying radar map: {min(mins, total)}/{total} min. XCP is being checked against the camera on your drives for radar "
            + f"firmware {radar_fw}; this unlocks on its own once it passes.")
  if st in (REJECTED_PARKED, REJECTED_DRIVE):
    return f"XCP couldn't be verified for radar firmware {radar_fw}. A survey was saved for the devs."
  return None
