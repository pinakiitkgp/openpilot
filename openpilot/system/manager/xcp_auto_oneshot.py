"""Manager-side one-shot for Galaxy's "Set up XCP automatically" button.

Galaxy only writes a request file. This runs in the manager loop: when the request exists and the device is offroad
(started False, which includes Offroad drive mode with ignition on) it holds pandad off, waits for it to exit, runs
`enable_bosch_a_xcp.py --auto --parked` as a child with a hard timeout, writes the result file, then releases pandad.
The request is deleted BEFORE anything runs so a crash cannot loop. It never kills any process but its own child.
"""
import contextlib
import collections
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.car.honda import xcp_auto_setup as files

SCRIPT = Path(__file__).resolve().parents[2] / "starpilot" / "car" / "honda" / "enable_bosch_a_xcp.py"
TIMEOUT_S = files.RUN_TIMEOUT_S
PANDAD_EXIT_WAIT_S = 20.0
RETRY_NOTE = ("The radar setting may already be changed. Press Set up again (safe: it skips the write if already set and keeps the "
              + "original backup), or press Lock XCP to go back to stock. If it keeps failing, turn the car fully off and on, then try again.")
LOCK_RETRY_NOTE = "The radar setting may already be changed. Press Lock again (safe)."
NOTHING_CHANGED = "Nothing was changed. Fix the problem above "  # failure before the write step
EARLY_NOTE = NOTHING_CHANGED + "(car parked, ignition on, Drive Mode Offroad) and press Set up again."
LOCK_EARLY_NOTE = NOTHING_CHANGED + "and press Lock again."
LOCK_INTERNAL_NOTE = "The radar may already be locked; press Lock again."
STILL_ANSWERS_HEADLINE = "Locked, but the radar still answers XCP. Turn the car fully off and on."
LOCKED_HEADLINE = "Locked: the radar is back to its stock setting and XCP Radar Assist is locked."
KEYWORDS = ("disabled cleanly", "supported", "NEXT STEP", "ERROR", "not mapped", "NOT turned on")
LOG_LINES = 200  # rolling tail of script output Galaxy shows in its terminal box
LOG_LINE_CHARS = 200
LOG_WRITE_INTERVAL_S = 0.5  # the running result is rewritten at most this often for plain output (progress lines always write)
# The script does not print the security-access seed or key today (only a bad-response error can echo hex), but never let one
# reach the file: hex after the words seed/key, and the hex of a positive (67 ..) "27 61"/"27 62" security-access response
# (which carries the seed), becomes an ellipsis. A negative response (7f 27 nn) holds no secret and stays readable.
_SECRET_HEX = re.compile(r"(?i)(?<![a-z0-9])(seed|key)(\w*[^\n]{0,20}?)(?:\b0x|\b)[0-9a-f]{4,}\b")  # also GET_SEED, seed_hex, SEED_KEY
_SECURITY_RESPONSE_HEX = re.compile(r"(?i)(\b27 ?6[12]\b[^\n]{0,40}?:\s*)(?:0x)?67[0-9a-f]{4,}\b")
# "UDS 27xx unexpected response: <hex>": a request byte after 27 xx (the key) and a positive response (67 .. + seed) go; 7f.. stays.
_UDS27_REQUEST = re.compile(r"(?i)\b(UDS 27 ?[0-9a-f]{2})[0-9a-f]{2,}\b")
_UDS27_RESPONSE = re.compile(r"(?i)\b(UDS 27 ?[0-9a-f]{2} unexpected response: )(?!7f)[0-9a-f]{4,}\b")


def redact(line: str) -> str:
  line = _SECURITY_RESPONSE_HEX.sub(r"\1…", _SECRET_HEX.sub(r"\1\2…", line))
  return _UDS27_RESPONSE.sub(r"\1…", _UDS27_REQUEST.sub(r"\1", line))


def _summary(out: str, err: str) -> tuple[list[str], str]:
  lines = [redact(ln.strip()) for ln in (out + "\n" + err).splitlines() if ln.strip()]
  lines = lines[-15:]
  shown = [ln for ln in lines if files.parse_progress(ln) is None] or lines  # a step marker is never the headline
  headline = next((ln for ln in reversed(shown) if any(k in ln for k in KEYWORDS)), shown[-1] if shown else "")
  return [ln[:300] for ln in lines], headline[:300]


class XcpAutoSetup:
  def __init__(self, directory: Path = files.DIR, *, popen=subprocess.Popen, clock=files._now, sleep=time.sleep,
               timeout=TIMEOUT_S, pandad_wait=PANDAD_EXIT_WAIT_S, script=SCRIPT, threaded=True, monotonic=time.monotonic):
    self.dir, self.popen, self.clock, self.sleep, self.monotonic = directory, popen, clock, sleep, monotonic
    self.timeout, self.pandad_wait, self.script, self.threaded = timeout, pandad_wait, script, threaded
    self.held = threading.Event()  # pandad must not run while set
    self.started = False
    self._was_started: bool | None = None  # None until the first step
    self.lock = False
    self._busy = False
    self._done = False  # the final result was written: late reader output must not overwrite it
    self._offer = False  # lock_offered() at the start of the run; carried in every result so a refusal cannot hide the Lock row
    self._pending_log = False  # log lines not yet written to the running result
    self._started_at = 0.0
    self._step: tuple[int, int, str] | None = None
    self._log: collections.deque[str] = collections.deque(maxlen=LOG_LINES)
    self._last_log_write = 0.0
    self._mutex = threading.RLock()  # the two reader threads and the worker all write the result

  def _result(self, status: str, headline: str, exit_code=None, lines=None, extra=None) -> None:
    if status in ("refused", "timeout"):  # the result file keeps only the last try, so the log must show each one
      cloudlog.warning(f"xcp auto setup: {headline}")
    with self._mutex:
      doc = {"status": status, "headline": headline, "exit_code": exit_code, "lines": lines or [],
             "action": "lock" if self.lock else "setup", "log": list(self._log) if self._busy else [], "lock_offered": self._offer}
      if self._step is not None and self._busy:  # the last progress step: failure headlines and Galaxy's Lock offer use it
        doc.update(step=self._step[0], steps=self._step[1], label=self._step[2])
      doc.update(extra or {"finished_at": self.clock()})
      self._pending_log = False
      self._done = status != "running"
      try:
        files.write_result(self.dir, doc)
      except OSError:
        cloudlog.exception("xcp auto setup: could not write result")

  def _track_session(self, started: bool) -> None:
    """A new ignition session id when started goes False -> True (xcpd's drive id; loggerd/xcpd restarts keep it). At manager
    start with started already True the existing id is kept, and one is made only when none exists."""
    was, self._was_started = self._was_started, started
    if started and (was is False or (was is None and files.drive_session_id(self.dir) is None)) and not files.new_drive_session(self.dir):
      cloudlog.warning("xcp auto setup: could not write the drive session id")

  def step(self, started: bool, pandad_alive, ignition: bool = True) -> None:
    """Call once per manager loop, before ensure_running."""
    self.started = started
    self._track_session(started)
    if self._busy:
      if files.pending(self.dir):  # a press during a run is discarded, not queued behind it
        cloudlog.warning("xcp auto setup: request ignored, a run is in progress")
        for name in (files.REQUEST_NAME, files.LOCK_REQUEST_NAME):
          with contextlib.suppress(OSError):
            (self.dir / name).unlink(missing_ok=True)
      return
    if not files.pending(self.dir):
      return
    lock = (self.dir / files.LOCK_REQUEST_NAME).exists()
    self.lock = lock
    try:  # first, so a crash can never loop
      for name in (files.REQUEST_NAME, files.LOCK_REQUEST_NAME):
        (self.dir / name).unlink(missing_ok=True)
    except OSError:
      return
    self._offer = files.lock_offered(self.dir)
    self._step = None
    if lock and not self._offer:
      self._result("refused", "refused: XCP is not set up, so there is nothing to lock.")
      return
    if not ignition:
      self._result("refused", "refused: ignition is off. Turn the ignition fully ON or start the engine, with the car parked, then try again.")
      return
    if started:
      self._result("refused", "refused: onroad. Set Drive Mode to Offroad (ignition on, car parked), then try again.")
      return
    cloudlog.warning("xcp auto setup: starting, holding pandad off")
    self._busy = True
    self._started_at = self.clock()
    self._done = False
    self._log.clear()
    self._last_log_write = self.monotonic()
    self._write_running()
    self.held.set()
    if self.threaded:
      threading.Thread(target=self._work, args=(pandad_alive,), daemon=True, name="xcp_auto_setup").start()
    else:
      self._work(pandad_alive)

  def _write_running(self) -> None:
    """Rewrite the running result: same status, action and started_at, plus the current step and the log tail."""
    with self._mutex:
      if not self._busy or self._done:
        return
      self._result("running", "", extra={"started_at": self._started_at})

  def _flush_log(self) -> None:
    """Write log lines that arrived since the last write (called while waiting, so a silent stretch does not freeze the box)."""
    with self._mutex:
      if self._pending_log and self.monotonic() - self._last_log_write >= LOG_WRITE_INTERVAL_S:
        self._last_log_write = self.monotonic()
        self._write_running()

  def _progress(self, step: int, steps: int, label: str) -> None:
    with self._mutex:
      self._step = (step, steps, label)
      self._last_log_write = self.monotonic()
      self._write_running()

  def _ingest(self, line: str, out: list[str]) -> None:
    out.append(line)
    progress = files.parse_progress(line)
    entry = redact(line.rstrip("\r\n"))[:LOG_LINE_CHARS]
    with self._mutex:
      self._log.append(entry)
      if progress is not None:
        self._progress(*progress)
      else:
        self._pending_log = True
        self._flush_log()

  def _read_stream(self, stream, out: list[str]) -> None:
    for line in stream:
      self._ingest(line, out)

  def _run_child(self, cmd: list[str], env: dict) -> tuple[int, str, str]:
    """Run the script, streaming stdout so progress lines update the result live. Raises TimeoutExpired after killing it."""
    proc = self.popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, errors="replace", env=env)
    out: list[str] = []
    err: list[str] = []
    readers = [threading.Thread(target=self._read_stream, args=(proc.stdout or [], out), daemon=True, name="xcp_auto_stdout"),
               threading.Thread(target=self._read_stream, args=(proc.stderr or [], err), daemon=True, name="xcp_auto_stderr")]
    for reader in readers:
      reader.start()
    deadline = self.monotonic() + self.timeout
    try:
      while True:
        try:
          proc.wait(timeout=min(0.5, max(0.0, deadline - self.monotonic())))
          break
        except subprocess.TimeoutExpired:
          if self.monotonic() >= deadline:
            proc.kill()
            proc.wait()
            raise
          self._flush_log()
    finally:
      for reader in readers:
        reader.join(5.0)
    return proc.returncode, "".join(out), "".join(err)

  def _failure(self, error: str, timeout: bool = False) -> str:
    """Headline of a failed/timed-out run: where it stopped, the error in plain words when known, and what to do next.

    Before the write step (5) nothing was changed, so the note says so instead of "the radar may already be changed".
    """
    step = self._step
    where = f"step {step[0]}/{step[1]} ({step[2]})" if step else ""
    if step is None or step[0] < files.WRITE_STEP:
      note = LOCK_EARLY_NOTE if self.lock else EARLY_NOTE
    else:
      note = LOCK_RETRY_NOTE if self.lock else RETRY_NOTE
    what = f"timeout after {self.timeout} s (the script did not finish)." if timeout else files.friendly_error(error) or error[:300]
    return f"Failed{f' at {where}' if where else ''}: {what} {note}" if where else f"{what} {note}"

  def _work(self, pandad_alive) -> None:
    try:
      waited = 0.0
      while pandad_alive() and waited < self.pandad_wait:
        self.sleep(0.25)
        waited += 0.25
      if pandad_alive():
        self._result("refused", "refused: pandad did not stop in time; nothing was changed. Wait a minute and press again; "
                     + "if it repeats, reboot the device.")
        return
      if self.started:
        self._result("refused", "refused: the car went onroad before the setup started; nothing was changed. "
                     + "Park it, set Drive Mode to Offroad, and press again.")
        return
      env = dict(os.environ, XCP_AUTO_FROM_GALAXY="1")
      try:
        mode = "--disable" if self.lock else "--auto"
        returncode, stdout, stderr = self._run_child([sys.executable, str(self.script), mode, "--parked"], env)
      except subprocess.TimeoutExpired:
        self._result("timeout", self._failure("", timeout=True))
        return
      lines, headline = _summary(stdout, stderr)
      if self.lock and returncode == 0:
        old = files.read_state(self.dir) or {}
        files.write_state(self.dir, fw=str(old.get("fw", "")), unlocked=False, survey=str(old.get("survey", "not_needed")))
      if returncode == 0 and self.lock and files.XCP_STILL_ANSWERS in stdout:
        headline = STILL_ANSWERS_HEADLINE
      elif returncode == 0 and self.lock:
        headline = LOCKED_HEADLINE
      elif returncode != 0:
        headline = self._failure(headline)
      if self.lock and returncode == 0:
        self._offer = False  # locked: the Lock row goes away again
      self._result("ok" if returncode == 0 else "failed", headline, returncode, lines)
      cloudlog.warning(f"xcp auto setup: finished rc={returncode}: {headline}")
    except Exception as exc:
      cloudlog.exception("xcp auto setup failed")
      self._result("failed", f"internal error: {type(exc).__name__}: {exc}"[:300] + " " + (LOCK_INTERNAL_NOTE if self.lock else RETRY_NOTE))
    finally:
      self.held.clear()
      self._busy = False


ONESHOT = XcpAutoSetup()


def pandad_allowed(started, params, CP) -> bool:
  """should_run condition for pandad: always, except while the one-shot holds it off."""
  return not ONESHOT.held.is_set()
