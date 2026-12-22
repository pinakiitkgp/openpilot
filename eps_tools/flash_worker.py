#!/usr/bin/env python3
"""
EPS flash worker: the same guided flow as flash.py, driven by a GUI instead of a
terminal. A front end (Galaxy page, on-device UI) starts it detached and talks to
it through flash_ipc (status.json out, command.json in), so the flash keeps going
if the page is closed or the UI restarts.

Differences from flash.py:
  - openpilot is NOT stopped. Holding flash_ipc's lock makes manager stop pandad
    only (process_config.py), so the panda is free while the UI and Galaxy stay up.
    Releasing the lock (or this process dying) brings pandad back.
  - Starts only while offroad; the car-OFF → accessory sequence becomes
    "wait for pandad to stop, then ask for accessory mode".

States (status["state"]) and the commands each accepts:
  waiting_for_panda   -                       manager is stopping pandad
  await_accessory     accessory_ready, abort  user switches to accessory mode
  probing             -                       live UDS probe of buses 0/1
  choose_bus          set_bus{bus}, abort
  await_dry_run       dry_run, skip_dry_run, abort
  dry_run             abort                   non-mutating, safe to stop
  seed_locked         keep_waiting, abort     EPS security-access delay still running
  await_confirm       flash{confirm:"FLASH"}, dry_run, abort
  flashing            -                       cannot be interrupted
  flash_ok            diag, finish
  flash_failed        retry{confirm:"FLASH"}, diag, finish
  diag                -                       eps-diag.py running
  error               dry_run, finish         pre-flash failure; nothing was written
  finished            -                       lock released, worker exits
"""
import argparse
import contextlib
import io
import json
import os
import signal
import subprocess
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import flash as cli  # noqa: E402  (reuse flash.py's helpers so the two flows can't drift)
import flash_ipc as ipc  # noqa: E402

EVENT_PREFIX = "@@EPS_EVENT "
LOG_LINES = 400
PANDAD_STOP_TIMEOUT_S = 30.0
CONFIRM_WORD = "FLASH"

ALLOWED = {
  "waiting_for_panda": [],
  "await_accessory": ["accessory_ready", "abort"],
  "probing": [],
  "choose_bus": ["set_bus", "abort"],
  "await_dry_run": ["dry_run", "skip_dry_run", "abort"],
  "dry_run": ["abort"],
  "seed_locked": ["keep_waiting", "abort"],
  "await_confirm": ["flash", "dry_run", "abort"],
  "flashing": [],
  "flash_ok": ["diag", "finish"],
  "flash_failed": ["retry", "diag", "finish"],
  "diag": [],
  "error": ["dry_run", "finish"],
  "finished": [],
}


# Each dry run / flash is shown as a checklist built from eps-update.py's --events.
STEP_LABELS = {
  "validate": "Check image checksums",
  "tester_present": "Connect to the EPS",
  "app_id": "Read EPS software ID",
  "extended_session": "Open diagnostic session",
  "seed": "Request security access",
  "send_key": "Unlock with the image's key",
  "programming_session": "Enter programming mode",
  "safe_stop": "Stop before erasing",
  "erase": "Erase EPS flash",
  "set_key": "Load firmware key",
  "request_download": "Write firmware",
  "transfer_exit": "Finish transfer",
  "check_dependencies": "Verify programming",
  "reset": "Restart the EPS",
}
COMMON_STEPS = ["validate", "tester_present", "app_id", "extended_session", "seed", "send_key", "programming_session"]
RUN_STEPS = {
  "dry_run": COMMON_STEPS + ["safe_stop"],
  "flash": COMMON_STEPS + ["erase", "set_key", "request_download", "transfer_exit", "check_dependencies", "reset"],
}
MAX_RUNS = 8


class Aborted(Exception):
  pass


def friendly_error(ev):
  """Plain-language version of an eps-update.py error event."""
  kind, msg = ev.get("kind", ""), ev.get("message", "")
  text = msg.split(": ", 1)[1] if ": " in msg else msg
  if kind == "NegativeResponseError":
    return f"The EPS refused this step ({text})"
  if kind in ("MessageTimeoutError", "TimeoutError") or "timeout" in msg.lower():
    return "The EPS stopped answering. Check the car is still in accessory mode."
  if kind == "AssertionError" and "checksum" in msg.lower():
    return "The image's checksums don't match. Don't flash it."
  return msg


def diag_result(returncode, stdout):
  """Plain-words result of eps-diag.py (exit 0 = EPS answered) for the page."""
  live = next((line.split(":", 1)[1].strip() for line in stdout.splitlines() if "software ID read live:" in line), None)
  if returncode == 0:
    summary = f"EPS check passed: it answers and reports {live}." if live else "EPS check passed: the EPS answers."
    return {"ok": True, "summary": summary, "software_id": live}
  if returncode == 1:
    return {"ok": False, "summary": "EPS check failed: the EPS didn't answer.", "software_id": None}
  return {"ok": False, "summary": "The EPS check couldn't run. See Technical details.", "software_id": None}


class Run:
  """One eps-update.py invocation as a checklist. Step states: pending, active, waiting (on the EPS), done,
  failed, stopped (by the user), skipped, warn."""

  def __init__(self, kind, attempt):
    self.t0 = time.monotonic()
    self._t = {}
    self.data = {
      "kind": kind,
      "attempt": attempt,
      "result": "running",  # running, ok, failed, locked, aborted
      "summary": "",
      "note": "",  # warning shown under the summary (e.g. the EPS was left in programming mode)
      "duration": None,
      "steps": [{"key": k, "label": STEP_LABELS[k], "state": "pending", "detail": "", "duration": None,
                 "progress": None} for k in RUN_STEPS[kind]],
    }

  def step(self, key):
    return next((st for st in self.data["steps"] if st["key"] == key), None)

  def set(self, key, state, detail=None):
    st = self.step(key)
    if st is None:
      return
    if state in ("active", "waiting") and st["state"] not in ("active", "waiting"):
      self._t[key] = time.monotonic()
    if state in ("done", "failed", "warn") and key in self._t and st["duration"] is None:
      st["duration"] = round(time.monotonic() - self._t[key], 1)
    st["state"] = state
    if detail is not None:
      st["detail"] = detail

  def activate(self, key):
    """key becomes active; anything before it still active or pending is done."""
    for st in self.data["steps"]:
      if st["key"] == key:
        break
      if st["state"] in ("active", "waiting", "pending"):
        self.set(st["key"], "done")
    self.set(key, "active")

  def active_key(self):
    return next((st["key"] for st in self.data["steps"] if st["state"] in ("active", "waiting")), None)

  def finish(self, result, summary):
    d = self.data
    if d["result"] == "running" or result == "aborted":
      d["result"] = result
    active = self.active_key()
    if active and d["result"] == "aborted":
      self.set(active, "stopped", "Stopped here")
    elif active:
      self.set(active, "done" if d["result"] == "ok" else "failed")
    if d["result"] == "ok":
      for st in d["steps"]:
        if st["state"] == "pending":
          self.set(st["key"], "done")
    d["summary"] = summary
    d["duration"] = round(time.monotonic() - self.t0, 1)

  def on_event(self, ev):
    kind = ev.get("event")
    d = self.data
    if kind == "stage":
      stage = ev.get("stage", "")
      if self.step(stage) and self.step(stage)["state"] != "skipped":
        self.activate(stage)
    elif kind == "checksums":
      self.set("validate", "done" if ev.get("ok") else "failed", ev.get("detail", ""))
    elif kind == "resend":
      st = self.step("request_download")
      if st:
        d["resends"] = d.get("resends", 0) + 1
    elif kind == "client":
      if ev.get("real"):
        self.step("tester_present")["detail"] = f"Panda connected · CAN 0x{ev.get('can_addr', 0):08X} · bus {ev.get('bus')}"
      else:
        self.set("tester_present", "failed", "No panda found, so this would only have been simulated")
    elif kind == "app_id":
      self.set("app_id", "done", ev.get("value") or "")
    elif kind == "seed_wait":
      self.set("seed", "waiting", f"EPS delay timer still running. Retrying: attempt {ev.get('attempt')}, " +
                                 f"{ev.get('remaining_s')}s of {round(ev.get('timeout_s', 0))}s left")
    elif kind == "seed_granted":
      attempts = ev.get("attempts", 1)
      self.set("seed", "done", f"Granted after {ev.get('waited_s', 0)}s ({attempts} attempts)" if attempts > 1 else "Granted")
    elif kind == "seed_locked":
      self.set("seed", "warn", f"Still refused after {round(ev.get('timeout_s', 0))}s: the EPS delay timer hasn't expired")
      d["result"] = "locked"
    elif kind == "dry_run_ok":
      self.activate("safe_stop")
      self.set("safe_stop", "done", "Everything checked out. Nothing was written to the EPS.")
      d["result"] = "ok"
    elif kind == "session_exit":
      how = ev.get("how")
      if how == "reset" and d["kind"] == "dry_run":
        self.set("safe_stop", "done", "Everything checked out. Nothing was written; the EPS was restarted into its " +
                 "normal software.")
      elif how == "failed":
        d["note"] = ("The EPS may still be in programming mode (no steering assist). Turn the car off, then back to " +
                     "accessory, before driving or retrying.")
    elif kind == "download":
      done, total = ev.get("done", 0), ev.get("total", 0)
      st = self.step("request_download")
      if st:
        st["progress"] = {"done": done, "total": total}
        st["detail"] = f"{done // 1024} KB of {total // 1024} KB" + (
          f" · {d['resends']} block{'s' if d['resends'] != 1 else ''} resent" if d.get("resends") else "")
    elif kind == "flash_ok":
      d["result"] = "ok"
      for st in d["steps"]:
        if st["state"] in ("pending", "active", "waiting"):
          self.set(st["key"], "done")
      self.set("reset", "done", "The EPS accepted the new firmware")
    elif kind == "error":
      key = self.active_key()
      if key:
        st = self.step(key)
        progress = st.get("progress")
        where = f" at {progress['done'] // 1024} KB of {progress['total'] // 1024} KB" if progress and progress.get("total") else ""
        self.set(key, "failed", friendly_error(ev) + where)
      if d["result"] != "locked":
        d["result"] = "failed"


class Worker:
  def __init__(self, image, bus=None, update_cmd=None):
    self.image = os.path.abspath(image)
    self.cli_bus = bus
    self.update_cmd = update_cmd  # test hook: replaces eps-update.py
    self.last_seq = None
    self.proc = None
    self.status = {
      "pid": os.getpid(),
      "state": "waiting_for_panda",
      "allowed": [],
      "image": self.image,
      "image_name": os.path.basename(self.image),
      "car_fw": None,
      "bus": None,
      "buses_found": [],
      "eps_addr": cli.rwd_can_address(self.image),
      "diag": None,             # last eps-diag result: {"ok", "summary", "software_id"}
      "dry_run": None,          # None = not run, "ok", "skipped", "failed"
      "flash_attempts": 0,
      "stage": "",
      "progress": None,         # {"done": n, "total": n} during download
      "seed": None,             # last seed_wait/seed_locked event
      "app_id": None,
      "message": "",
      "error": "",
      "log": [],
      "runs": [],
      "started_at": time.time(),  # noqa: TID251  (wall clock for display)
    }
    old = ipc.read_command()
    self.last_seq = old.get("seq") if old else None

  # ── status / log ──────────────────────────────────────────────────────────
  def publish(self):
    self.status["allowed"] = ALLOWED.get(self.status["state"], [])
    ipc.write_status(self.status)

  def set_state(self, state, message=None, error=None):
    self.status["state"] = state
    if message is not None:
      self.status["message"] = message
    if error is not None:
      self.status["error"] = error
    self.log(f"[{state}] {message or ''}".rstrip())
    self.publish()

  def log(self, line):
    line = line.rstrip("\n")
    print(line, flush=True)
    log = self.status["log"]
    log.append(line)
    if len(log) > LOG_LINES:
      del log[:len(log) - LOG_LINES]

  def log_block(self, text):
    for line in text.splitlines():
      self.log(line)

  # ── commands ──────────────────────────────────────────────────────────────
  def poll_command(self):
    cmd = ipc.read_command()
    if not cmd or cmd.get("seq") == self.last_seq:
      return None
    self.last_seq = cmd.get("seq")
    action = cmd.get("action")
    if action not in self.status["allowed"]:
      self.log(f"ignored command '{action}' in state {self.status['state']}")
      return None
    return action, cmd.get("args") or {}

  def wait_command(self):
    while True:
      got = self.poll_command()
      if got is not None:
        action, args = got
        if action == "abort":
          raise Aborted()
        return action, args
      time.sleep(0.2)

  # ── steps ─────────────────────────────────────────────────────────────────
  def wait_for_pandad_stop(self):
    self.set_state("waiting_for_panda", "Stopping pandad so the flasher can use the panda ...")
    deadline = time.monotonic() + PANDAD_STOP_TIMEOUT_S
    while time.monotonic() < deadline:
      if not pandad_running():
        self.log("pandad stopped.")
        return
      time.sleep(0.5)
    raise RuntimeError("pandad did not stop within 30s — is manager running this build with the EPS flash gate?")

  def resolve_bus(self):
    if self.cli_bus is not None:
      self.status["bus"] = self.cli_bus
      self.log(f"Using bus {self.cli_bus} (override)")
      return
    self.set_state("probing", "Looking for the EPS on CAN buses 0 and 1 ...")
    addr = self.status["eps_addr"] or cli.EPS_ADDR
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
      alive = cli.probe_eps_buses(addr)
    self.log_block(buf.getvalue())
    self.status["buses_found"] = alive
    if len(alive) == 1:
      self.status["bus"] = alive[0]
      self.log(f"Detected EPS on bus {alive[0]}")
      return
    msg = (f"EPS answered on buses {', '.join(map(str, alive))}. Pick one (bus {cli.DEFAULT_BUS} is the usual Honda bus)."
           if alive else "No EPS answer on bus 0 or 1. Check the car is in accessory mode, or pick a bus to try.")
    self.set_state("choose_bus", msg)
    _, args = self.wait_command()
    bus = int(args.get("bus", cli.DEFAULT_BUS))
    if bus not in cli.PROBE_BUSES:
      raise RuntimeError(f"bus {bus} is not one of {cli.PROBE_BUSES}")
    self.status["bus"] = bus

  def run_update(self, danger, seed_timeout):
    """Run eps-update.py with --events; returns (rc, events)."""
    if self.update_cmd:
      cmd = [sys.executable, self.update_cmd, self.image, "-b", str(self.status["bus"])]
      cmd += ["--danger"] if danger else []
      cmd += ["--seed-timeout", str(seed_timeout)]
    else:
      cmd = cli.run_eps_update(self.image, self.status["bus"], danger, seed_timeout)
    cmd.append("--events")
    self.log("$ " + " ".join(os.path.basename(c) if i < 2 else c for i, c in enumerate(cmd)))
    self.status.update(stage="", progress=None, seed=None)
    kind = "flash" if danger else "dry_run"
    attempt = 1 + sum(1 for r in self.status["runs"] if r["kind"] == kind)
    self.run_obj = Run(kind, attempt)
    self.status["runs"].append(self.run_obj.data)
    del self.status["runs"][:-MAX_RUNS]
    self.publish()
    try:
      return self._run_update(cmd, danger)
    except Aborted:
      self.run_obj.finish("aborted", "Stopped by you. Nothing was written to the EPS.")
      self.publish()
      raise

  def _run_update(self, cmd, danger):
    events = []
    self.proc = subprocess.Popen(cmd, env=cli.subprocess_env(), cwd=HERE, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, bufsize=1)
    last_pub = 0.0
    for line in self.proc.stdout:
      if line.startswith(EVENT_PREFIX):
        try:
          ev = json.loads(line[len(EVENT_PREFIX):])
        except ValueError:
          continue
        events.append(ev)
        self.on_event(ev)
        last_pub = time.monotonic()
        self.publish()  # events are sparse (download is throttled at the source); show each one
      else:
        self.log(line)
      # Only a dry run may be stopped part-way.
      if not danger:
        got = self.poll_command()
        if got and got[0] == "abort":
          self.proc.send_signal(signal.SIGINT)
          self.proc.wait()
          raise Aborted()
      if time.monotonic() - last_pub > 0.2:
        last_pub = time.monotonic()
        self.publish()
    rc = self.proc.wait()
    self.proc = None
    self.publish()
    return rc, events

  def on_event(self, ev):
    self.run_obj.on_event(ev)
    kind = ev.get("event")
    if kind == "stage":
      self.status["stage"] = ev.get("stage", "")
    elif kind == "download":
      self.status["progress"] = {"done": ev.get("done", 0), "total": ev.get("total", 0)}
    elif kind in ("seed_wait", "seed_locked", "seed_granted"):
      self.status["seed"] = ev
    elif kind == "app_id":
      self.status["app_id"] = ev.get("value")
    elif kind == "error":
      self.status["error"] = ev.get("message", "")

  def dry_run(self):
    timeout = cli.DEFAULT_SEED_TIMEOUT_S
    while True:
      self.set_state("dry_run", "Dry run: checks the image and the security handshake, then stops before erasing.",
                     error="")
      rc, events = self.run_update(danger=False, seed_timeout=timeout)
      kinds = {e.get("event") for e in events}
      real = any(e.get("event") == "client" and e.get("real") for e in events)
      if not real:
        self.run_obj.finish("failed", "Couldn't open the panda, so nothing was checked. Nothing was written.")
        self.status["dry_run"] = "failed"
        self.set_state("error", "The dry run couldn't open the panda. Nothing was written. If pandad is still running, "
                       "wait a few seconds and run the dry run again.", error="no panda connection")
        return False
      if "seed_locked" in kinds:
        self.run_obj.finish("locked", "The EPS is still in its security delay. Nothing was written.")
        self.set_state("seed_locked",
                       f"The EPS security-access delay hasn't cleared after {timeout:.0f}s. This is the ECU's " +
                       "timer, not a bad image. Leave the car in accessory mode (turning it off restarts the timer).")
        self.wait_command()  # keep_waiting (abort raises)
        timeout = cli.SEED_EXTEND_S
        continue
      if rc == 0 and "dry_run_ok" in kinds:
        self.run_obj.finish("ok", "Passed. The image and the security handshake both check out; nothing was written.")
        self.status["dry_run"] = "ok"
        self.log("Dry run OK — real client + safe abort.")
        return True
      self.run_obj.finish("failed", "Stopped at the step marked below. Nothing was written to the EPS.")
      self.status["dry_run"] = "failed"
      self.set_state("error", "The dry run didn't pass. Nothing was written to the EPS. The failed step is marked below.")
      return False

  def real_flash(self):
    self.status["flash_attempts"] += 1
    self.set_state("flashing", "Flashing. Do not turn the car off. Dash warnings during the flash are normal.", error="")
    rc, events = self.run_update(danger=True, seed_timeout=cli.DEFAULT_SEED_TIMEOUT_S)
    if rc == 0 and any(e.get("event") == "flash_ok" for e in events):
      self.run_obj.finish("ok", "Flash complete. The EPS accepted the new firmware.")
      self.set_state("flash_ok", "Flash reported success. Turn the car off, then on, and check for steering assist.")
      return True
    erased = self.run_obj.step("erase")["state"] != "pending"
    self.run_obj.finish("failed", "Stopped after erasing: the EPS has no steering assist until a flash completes. Retry." if erased
                        else "Stopped before erasing. Nothing was written to the EPS.")
    self.set_state("flash_failed",
                   "The flash didn't finish; the step that failed is marked below. The EPS is recoverable: retry. If it " +
                   "keeps failing on security access, wait a bit or power-cycle the car (off → accessory) first.")
    return False

  def run_diag(self, return_state):
    previous = self.status["message"]
    self.set_state("diag", "Checking the EPS (eps-diag) ...")
    cmd = [sys.executable, os.path.join(HERE, "eps-diag.py"), "-b", str(self.status["bus"])]
    if self.status["eps_addr"] is not None:
      cmd += ["--addr", hex(self.status["eps_addr"])]
    try:
      out = subprocess.run(cmd, env=cli.subprocess_env(), cwd=HERE, capture_output=True, text=True, timeout=120)
      self.log_block(out.stdout + out.stderr)
      self.status["diag"] = diag_result(out.returncode, out.stdout)
    except Exception as e:
      self.log(f"eps-diag failed: {e}")
      self.status["diag"] = {"ok": False, "summary": "The EPS check couldn't run. See Technical details."}
    self.set_state(return_state, f"{self.status['diag']['summary']} {previous}".strip())

  def confirmed(self, args):
    if str(args.get("confirm", "")).strip() != CONFIRM_WORD:
      self.log(f"flash refused: confirmation must be '{CONFIRM_WORD}'")
      return False
    return True

  # ── flow ──────────────────────────────────────────────────────────────────
  def run(self):
    self.status["car_fw"] = cli.car_eps_fw()
    self.wait_for_pandad_stop()

    self.set_state("await_accessory", "Switch the car to accessory mode (ignition ON, engine OFF, A/C off), then continue.")
    self.wait_command()
    self.resolve_bus()

    self.set_state("await_dry_run", "Run a dry run first (recommended). Some EPS units lock security access briefly " +
                                    "after a dry run; skip only if you need to.")
    action, _ = self.wait_command()
    if action == "dry_run":
      self.dry_run()
    else:
      self.status["dry_run"] = "skipped"
      self.log("Dry run skipped (not recommended).")

    while True:
      if self.status["state"] == "error":
        action, args = self.wait_command()
        if action == "finish":
          return
        self.dry_run()
        continue

      self.set_state("await_confirm", f"Ready to flash {self.status['image_name']} on bus {self.status['bus']}. " +
                                      f"Type {CONFIRM_WORD} to commit.")
      action, args = self.wait_command()
      if action == "dry_run":
        self.dry_run()
        continue
      if not self.confirmed(args):
        continue
      break

    ok = self.real_flash()
    while True:
      action, args = self.wait_command()
      if action == "finish":
        return
      if action == "diag":
        self.run_diag("flash_ok" if ok else "flash_failed")
      elif action == "retry" and self.confirmed(args):
        ok = self.real_flash()


def pandad_running():
  for pattern in (["-f", "selfdrive.pandad.pandad"], ["-x", "pandad"]):
    try:
      if subprocess.run(["pgrep", *pattern], capture_output=True).returncode == 0:
        return True
    except FileNotFoundError:
      return False
  return False


def is_onroad():
  try:
    from openpilot.common.params import Params
    return Params().get_bool("IsOnroad")
  except Exception:
    return False


def main():
  ap = argparse.ArgumentParser(description="EPS flash worker (GUI back end for flash.py's flow)")
  ap.add_argument("--image", required=True, help=".rwd to flash")
  ap.add_argument("-b", "--bus", type=int, default=None)
  ap.add_argument("--update-cmd", default=os.environ.get("EPS_FLASH_UPDATE_CMD"), help=argparse.SUPPRESS)
  ap.add_argument("--allow-onroad", action="store_true", help=argparse.SUPPRESS)
  args = ap.parse_args()

  if not ipc.acquire_lock():
    sys.exit("Another EPS flash worker is already running.")
  w = Worker(args.image, args.bus, args.update_cmd)

  def on_term(signum, frame):
    # Never leave the lock behind; a flash in progress is already lost to SIGTERM.
    if w.proc is not None:
      w.proc.send_signal(signal.SIGINT)
    raise SystemExit(1)
  signal.signal(signal.SIGTERM, on_term)

  try:
    if not args.allow_onroad and is_onroad():
      w.set_state("error", "The car is onroad. Turn it off and start the flasher again.", error="onroad")
      return
    if not os.path.isfile(w.image):
      w.set_state("error", f"Image not found: {w.image}", error="missing image")
      return
    w.run()
    w.status["message"] = "Done. openpilot is taking the panda back."
  except Aborted:
    w.status["message"] = "Stopped before any write. openpilot is taking the panda back."
    w.log("aborted by user")
  except SystemExit:
    w.status["message"] = "Flash worker was stopped."
    raise
  except Exception as e:
    w.status["error"] = f"{type(e).__name__}: {e}"
    w.status["message"] = "The flash worker hit an error."
    w.log(traceback.format_exc())
  finally:
    ipc.release_lock()
    ipc.clear_command()
    w.status["state"] = "finished"
    w.publish()


if __name__ == "__main__":
  main()
