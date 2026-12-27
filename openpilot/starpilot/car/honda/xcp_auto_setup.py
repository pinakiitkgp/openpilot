"""Files shared by the Galaxy "Set up XCP automatically" button, the manager one-shot and enable_bosch_a_xcp.py.

Galaxy writes a request file; the manager (system/manager/xcp_auto_oneshot.py) runs the script and writes a result
file; the script writes a state file when XCP is unlocked. All live next to the FD07 backups. No params.
"""
from __future__ import annotations

import contextlib
import json
import os
import re
import tempfile
import uuid
from datetime import UTC, datetime
from pathlib import Path
from types import SimpleNamespace

DIR = Path("/data/xcp_fd07_backups")
REQUEST_NAME = "auto_setup_request.json"
LOCK_REQUEST_NAME = "auto_lock_request.json"
RESULT_NAME = "auto_setup_result.json"
STATE_NAME = "xcp_auto_state.json"
SESSION_NAME = "drive_session"  # ignition-session id the manager writes when the device goes onroad (xcpd's drive id)
KEY = "xcp_auto_setup"
LABEL = "Set up XCP automatically"
SETUP_QUESTION = ("Set up XCP automatically? This writes one setting in your radar after saving a backup of it. It also turns XCP Radar Assist on. "
                  + "The car must be parked with the ignition fully ON or the engine running, with Drive Mode set to Offroad. "
                  + "openpilot pauses its car connection for about a minute while it runs. Undo it later with Lock XCP (back to stock).")
LOCK_KEY = "xcp_auto_lock"
LOCK_LABEL = "Lock XCP (back to stock)"
RUN_TIMEOUT_S = 180  # hard timeout of the child script (the manager one-shot uses this)
RUNNING_STALE_S = RUN_TIMEOUT_S + 30  # a "running" result older than this is a crashed manager, not a live run
XCP_STILL_ANSWERS = "XCP_STILL_ANSWERS"  # line enable_bosch_a_xcp.py prints when XCP still replies after a disable
RUNNING_VALUE = "Running"
PROGRESS_PREFIX = "XCP_PROGRESS"  # machine line enable_bosch_a_xcp.py prints at each step: "XCP_PROGRESS <n> <N> <label>"
WRITE_STEP = 5  # first step that writes the radar (FD07); a failure before it changed nothing
INTERRUPTED_VALUE = "Interrupted"
INTERRUPTED_HEADLINE = ("Interrupted (the device restarted?). The radar setting may already be changed; press Set up again (safe) "
                        + "or Lock XCP to go back to stock.")
HEADLINE_MAX = 700  # failure headlines carry the instruction at the end: do not cut it
WARNING_MARKERS = ("NOT turned on", "Locked, but the radar still answers XCP")  # ok runs that need attention: warning tone, not green

# Plain words for the radar's negative responses (UDS NRC) and silence; the raw code stays in the log box.
_LOCKOUT = "The radar is locked out after a failed key; turn the car fully off, wait 10 s, turn ignition on and try again."
NRC_TEXT = {
  0x35: "The radar rejected the security key.",
  0x36: _LOCKOUT,
  0x37: _LOCKOUT,
  0x22: "The radar refused (conditions not correct): make sure the car is parked with ignition on.",
  0x31: "The radar refused the request (out of range); this radar firmware may not be supported.",
  0x33: "The radar denied security access; turn the car fully off and on, then try again.",
  0x7F: "The radar does not accept this request in its current session; turn the car fully off and on, then try again.",
  0x11: "The radar does not support this request.",
  0x12: "The radar does not support this request.",
}
NO_ANSWER_TEXT = "The radar did not answer. Check the ignition is fully ON or the engine is running, then try again."
_NRC = re.compile(r"(?i)unexpected response:\s*7f ?[0-9a-f]{2} ?([0-9a-f]{2})")
_NO_ANSWER = re.compile(r"(?i)NO REPLY|time(?:d )?out|unexpected response:\s*$")


def friendly_error(text: str) -> str | None:
  """Plain-words version of a script error line (negative response code / no answer), or None when there is no known mapping."""
  nrc = _NRC.search(text)
  if nrc:
    return NRC_TEXT.get(int(nrc.group(1), 16))
  return NO_ANSWER_TEXT if _NO_ANSWER.search(text) else None


def _now() -> float:
  return datetime.now(UTC).timestamp()


def _atomic_write(path: Path, doc: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp = tempfile.mkstemp(prefix=path.name + ".", dir=path.parent)
  try:
    with os.fdopen(fd, "w") as f:
      f.write(json.dumps(doc, indent=2, sort_keys=True) + "\n")
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  except BaseException:
    with contextlib.suppress(OSError):
      os.unlink(tmp)
    raise


MAX_FILE_BYTES = 512 * 1024  # sanity cap; a result with a full 200x200-char log tail is ~45 KB (up to ~270 KB if every char is escaped)


def _read(path: Path) -> dict | None:
  try:
    if path.stat().st_size > MAX_FILE_BYTES:
      return None
    doc = json.loads(path.read_text("utf-8"))
  except (OSError, ValueError):
    return None
  return doc if isinstance(doc, dict) else None


def new_drive_session(directory: Path = DIR) -> bool:
  """Start a new ignition session (a fresh uuid4 hex). The manager calls this when started goes False -> True."""
  try:
    _atomic_write(directory / SESSION_NAME, {"id": uuid.uuid4().hex})
  except OSError:
    return False
  return True


def drive_session_id(directory: Path | None = None) -> str | None:
  """Id of the current ignition session, or None when missing or unreadable. Unlike loggerd's route it survives a loggerd or xcpd
  restart; only a new offroad -> onroad transition changes it."""
  doc = _read((DIR if directory is None else directory) / SESSION_NAME)
  sid = doc.get("id") if doc else None
  return sid if isinstance(sid, str) and re.fullmatch(r"[0-9a-f]{32}", sid) else None


def write_request(directory: Path = DIR, now=_now) -> bool:
  try:
    _atomic_write(directory / REQUEST_NAME, {"requested_at": now()})
  except OSError:
    return False
  return True


def write_lock_request(directory: Path = DIR, now=_now) -> bool:
  try:
    _atomic_write(directory / LOCK_REQUEST_NAME, {"requested_at": now()})
  except OSError:
    return False
  return True


def pending(directory: Path = DIR) -> bool:
  """True while a setup or lock request is waiting for the manager."""
  return (directory / REQUEST_NAME).exists() or (directory / LOCK_REQUEST_NAME).exists()


def read_result(directory: Path = DIR) -> dict | None:
  return _read(directory / RESULT_NAME)


def write_result(directory: Path, doc: dict) -> None:
  _atomic_write(directory / RESULT_NAME, doc)


def running(directory: Path = DIR, now=_now, result: dict | None = None) -> bool:
  """True while the last result says a run is in progress and it is younger than RUNNING_STALE_S.

  `result` (optional) is an already-read result so one settings refresh reads the file once.
  """
  result = read_result(directory) if result is None else result
  if not result or result.get("status") != "running":
    return False
  started = result.get("started_at")
  return isinstance(started, (int, float)) and 0 <= now() - started < RUNNING_STALE_S


def parse_progress(line: str) -> tuple[int, int, str] | None:
  """(step, steps, label) from an XCP_PROGRESS line, or None for any other (or malformed) line."""
  parts = line.strip().split(None, 3)
  if len(parts) != 4 or parts[0] != PROGRESS_PREFIX or not parts[1].isdigit() or not parts[2].isdigit():
    return None
  step, steps = int(parts[1]), int(parts[2])
  return (step, steps, parts[3].strip()[:80]) if 1 <= step <= steps <= 99 else None


Actions = str | tuple[str, ...] | None  # "setup" / "lock", or both when the Lock row is hidden and the Setup row shows its result


def interrupted(directory: Path = DIR, now=_now, result: dict | None = None) -> bool:
  """A "running" result that is no longer running(): the manager died or restarted mid-run."""
  result = read_result(directory) if result is None else result
  return bool(result) and result.get("status") == "running" and not running(directory, now, result)


def _active_result(directory: Path, action: Actions, result: dict | None = None) -> dict | None:
  """The last result, but only when it belongs to `action`. Results without an action belong to no row."""
  result = read_result(directory) if result is None else result
  actions = (action,) if isinstance(action, str) else action or ()
  return result if result and result.get("action") in actions else None


def running_progress(directory: Path = DIR, now=_now, action: Actions = None, result: dict | None = None) -> tuple[int, int, str] | None:
  """(step, steps, label) of the run in progress, or None when nothing runs, it has not reported a step yet, or it is
  another action's run (action given: "setup" or "lock"; None keeps the old any-action behavior)."""
  result = read_result(directory) if result is None else result
  if not running(directory, now, result) or not result:
    return None
  if action is not None and _active_result(directory, action, result) is None:
    return None
  step, steps, label = result.get("step"), result.get("steps"), result.get("label")
  if not (isinstance(step, int) and isinstance(steps, int) and isinstance(label, str) and 1 <= step <= steps):
    return None
  return step, steps, label


LOG_MAX_LINES = 200  # same limits as the manager one-shot writes; re-applied on read so a hand-edited file cannot flood the page
LOG_MAX_CHARS = 200


def _log_line(line: str) -> str:
  """Progress marker lines read as a step heading in the terminal box; everything else is shown as written."""
  progress = parse_progress(line)
  return (f"── Step {progress[0]}/{progress[1]} · {progress[2]} ──" if progress else line)[:LOG_MAX_CHARS]


def log_tail(directory: Path = DIR, action: Actions = None, result: dict | None = None) -> tuple[str, ...]:
  """Output of the last run of `action` (running or finished, newest last); () for the other action's row or no output."""
  result = _active_result(directory, action, result)
  log = result.get("log") if result else None
  if not isinstance(log, list):
    return ()
  return tuple(_log_line(line) for line in log[-LOG_MAX_LINES:] if isinstance(line, str))


def finished_headline(directory: Path = DIR, action: Actions = None, result: dict | None = None) -> tuple[str, str]:
  """(tone/status, headline) of the last finished run of `action`, or ("", "") while running, for the other action, or with no headline.

  A stale "running" result reads as a failed, interrupted run. An ok run that needs attention (radar toggles not turned on,
  radar still answering XCP after a lock) gets status "warning".
  """
  result = read_result(directory) if result is None else result
  result = _active_result(directory, action, result)
  if not result:
    return "", ""
  if interrupted(directory, result=result):
    return "failed", INTERRUPTED_HEADLINE
  status, headline = result.get("status"), result.get("headline")
  if running(directory, result=result) or status == "running" or not isinstance(status, str) or not isinstance(headline, str):
    return "", ""
  if status == "ok" and any(marker in headline for marker in WARNING_MARKERS):
    status = "warning"
  return status, headline[:HEADLINE_MAX]


def _running_status(progress: tuple[int, int, str] | None, fallback: str) -> tuple[str, str]:
  if progress is None:
    return RUNNING_VALUE, fallback
  step, steps, label = progress
  return f"{RUNNING_VALUE} {step}/{steps}", f"{label}…"


def read_state(directory: Path = DIR) -> dict | None:
  return _read(directory / STATE_NAME)


def unlock_completed(directory: Path | None = None) -> bool:
  """True only when the state file exists, parses and says unlocked == True (the "Set up XCP automatically" run succeeded).

  UI/status use only. Runtime gates call runtime_unlocked() (one state read plus the connected-radar check).
  Fails closed on a missing/corrupt/oversize file.
  """
  state = read_state(DIR if directory is None else directory)  # DIR resolved at call time so tests can point it elsewhere
  return state is not None and state.get("unlocked") is True


def _state_fw(state: dict | None, directory: Path, verified: bool) -> str | None:
  """The state snapshot's radar FW when it says unlocked (and, with `verified`, the FW is in the logger's table or its derived
  layout is "verified"); None otherwise. Pure function of one snapshot: no further file reads for the state."""
  if state is None or state.get("unlocked") is not True:
    return None
  fw = state.get("fw")
  if not isinstance(fw, str) or not fw:
    return None
  if verified and not fw_is_mapped(fw):
    from openpilot.starpilot.car.honda import xcp_derived_layout

    if xcp_derived_layout.status(fw, directory) != xcp_derived_layout.VERIFIED:
      return None
  return fw


def features_unlocked(directory: Path | None = None) -> bool:
  """Unlocked AND the state's radar FW is in the logger's table or has a "verified" derived layout (xcp_derived_layout).

  Evaluated on one state snapshot, so a failed second read cannot flip the answer. A candidate or rejected derived layout, a state
  file without a FW, or a missing/unreadable state file is False. UI use; runtime gates call runtime_unlocked().
  """
  directory = DIR if directory is None else directory
  return _state_fw(read_state(directory), directory, True) is not None


_mismatch_logged: set[tuple[str, str | None]] = set()


def runtime_unlocked(cp, directory: Path | None = None, *, verified: bool = True) -> bool:
  """Runtime gate for XCP features: one validated state snapshot AND the radar FW connected this drive (cp.carFw) equals the
  state's FW. A mismatch (device moved to another car), no cp or no radar FW in it is disabled (fail closed); a mismatch is logged
  once. verified=False is xcpd's start condition: unlocked but the FW need not be verified yet (an unverified derived layout
  runs read-only there)."""
  directory = DIR if directory is None else directory
  fw = _state_fw(read_state(directory), directory, verified)
  if fw is None:
    return False
  try:
    current = cp_radar_fw(cp) if cp is not None else None
  except Exception:
    current = None
  if current == fw:
    return True
  if (fw, current) not in _mismatch_logged:
    _mismatch_logged.add((fw, current))
    try:
      from openpilot.common.swaglog import cloudlog

      cloudlog.warning(f"xcp: state radar FW {fw} does not match the connected radar FW {current}; XCP features stay off")
    except Exception:
      pass
  return False


def fw_verified_for_features(directory: Path | None = None) -> bool:
  """Kept for callers of the old name; same as features_unlocked() (one snapshot, fails closed)."""
  return features_unlocked(directory)


def locked_message(directory: Path | None = None) -> str:
  """Text for the locked rows: LOCKED_MESSAGE, or the verification progress / rejection once XCP itself is unlocked."""
  directory = DIR if directory is None else directory
  if not unlock_completed(directory):
    return LOCKED_MESSAGE
  from openpilot.starpilot.car.honda import xcp_derived_layout

  state = read_state(directory) or {}
  return xcp_derived_layout.ui_message(state.get("fw"), directory) or LOCKED_MESSAGE


LOCKED_VALUE = "Locked"  # same string as feature_settings_state.LOCKED_VALUE (the device UI keys its info dialog on it)
LOCKED_MESSAGE = (
  f"XCP is locked. To unlock it, go to Vehicle Settings > {LABEL} while parked with ignition fully ON "
  + "(or engine running) and Drive Mode set to Offroad."
)


def write_state(directory: Path, *, fw: str, unlocked: bool, survey: str, now=_now) -> None:
  """survey: "not_needed" (FW already mapped), "done" or "needed" (unmapped FW, survey not captured)."""
  _atomic_write(directory / STATE_NAME, {"fw": fw, "unlocked": bool(unlocked), "survey": survey, "updated_at": now()})


def fw_is_mapped(radar_fw: str) -> bool:
  """Exact radar-FW match in the logger's Array B table, using the logger's own FW-string normalization.

  The fingerprint/Civic fallback in the logger never counts.
  """
  from openpilot.starpilot.car.honda import xcp_radar_logger as logger

  cp = SimpleNamespace(carFw=[SimpleNamespace(ecu="fwdRadar", fwVersion=str(radar_fw).encode("ascii", errors="ignore"))])
  fw = logger._extract_fwd_radar_fw(cp)
  return fw is not None and fw in logger._ARRAY_B_LAYOUT_BY_FW


def cp_radar_fw(cp) -> str | None:
  from openpilot.starpilot.car.honda import xcp_radar_logger as logger

  return logger._extract_fwd_radar_fw(cp)


def lock_offered(directory: Path | None = None, result: dict | None = None) -> bool:
  """Whether the Lock row (and a lock request) is allowed.

  True once unlock_completed(), and also after a setup that failed, timed out or was interrupted at step WRITE_STEP or later
  (FD07 is written at step 5 but the state file only at the end, so the radar may be unlocked while the state says no; an unknown
  step counts as late). Results written by the one-shot carry "lock_offered" so a refusal or an early failure of a later
  press does not hide a row that was already offered. unlock_completed() itself is unchanged: it gates the runtime features.
  """
  directory = DIR if directory is None else directory
  if unlock_completed(directory):
    return True
  result = read_result(directory) if result is None else result
  if not result:
    return False
  if result.get("lock_offered") is True:
    return True
  status = "interrupted" if interrupted(directory, result=result) else result.get("status")
  if result.get("action") != "setup" or status not in ("failed", "timeout", "interrupted"):
    return False
  step = result.get("step")
  return not isinstance(step, int) or step >= WRITE_STEP


def run_view(directory: Path, actions: Actions, result: dict | None) -> dict:
  """progress / log / headline of the last run of `actions`, for the FeatureRow of that action (empty for the other action's row)."""
  status, headline = finished_headline(directory, actions, result)
  return {"progress": running_progress(directory, action=actions, result=result), "log": log_tail(directory, actions, result),
          "headline": (status, headline) if headline else None}


def button_status(radar_fw: str | None, capable: bool, directory: Path = DIR, result: dict | None = None) -> tuple[bool, str, str]:
  """(available, value, reason) for the Galaxy row. Grayed when running/pending, not capable, or already set up.

  The last run's outcome is not repeated here: Galaxy shows it as the row headline (run_view).
  """
  result = read_result(directory) if result is None else result
  if running(directory, result=result):
    return (False, *_running_status(running_progress(directory, action="setup", result=result),
                                    "Running. Keep the car parked with ignition on; this takes up to 3 minutes."))
  if pending(directory):
    return False, "Requested", "Waiting for the manager to start it. Keep the car parked with ignition on."
  if not capable:
    return False, "Unavailable", "Not available for this vehicle or branch."
  state = read_state(directory) or {}
  if radar_fw and fw_is_mapped(radar_fw) and state.get("unlocked") is True and state.get("fw") == radar_fw:
    return False, "Done", f"Radar firmware {radar_fw} is already supported and XCP is unlocked."
  value = str(result.get("status", "Ready")).capitalize() if result else "Ready"
  if result and result.get("action") != "lock" and interrupted(directory, result=result):
    value = INTERRUPTED_VALUE
  return True, value, "One-time setup to unlock XCP Radar Assist (parked, ignition ON, Drive Mode set to Offroad)."


def lock_button_status(capable: bool, directory: Path | None = None, result: dict | None = None) -> tuple[bool, str, str] | None:
  """(available, value, reason) for the Lock row, or None (row hidden) unless lock_offered()."""
  directory = DIR if directory is None else directory
  result = read_result(directory) if result is None else result
  if not capable or not lock_offered(directory, result):
    return None
  if running(directory, result=result):
    return (False, *_running_status(running_progress(directory, action="lock", result=result),
                                    "Running. Keep the car parked with ignition on; this takes under a minute."))
  if pending(directory):
    return False, "Requested", "Waiting for the manager to start it. Keep the car parked with ignition on."
  value = INTERRUPTED_VALUE if result and result.get("action") == "lock" and interrupted(directory, result=result) else "Ready"
  return True, value, "Turns the radar's XCP access back off (stock setting) and locks XCP Radar Assist."
