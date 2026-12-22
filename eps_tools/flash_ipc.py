"""
Shared state between the EPS flash worker (flash_worker.py) and its front ends
(Galaxy web page, on-device UI). Stdlib only.

  lock         pid of the running worker. While that pid is alive, manager keeps
               pandad stopped (system/manager/process_config.py) so the worker owns
               the panda; openpilot, the UI and Galaxy keep running offroad.
  status.json  written by the worker on every change (atomic replace)
  command.json written by a front end; the worker acts on each new `seq` once

The directory lives in /dev/shm, so a reboot always clears a stale lock.
"""
import json
import os
import tempfile
import time

STATE_DIR = os.environ.get("EPS_FLASH_STATE_DIR") or (
  "/dev/shm/eps_flash" if os.path.isdir("/dev/shm") else os.path.join(tempfile.gettempdir(), "eps_flash"))
LOCK_PATH = os.path.join(STATE_DIR, "lock")
STATUS_PATH = os.path.join(STATE_DIR, "status.json")
COMMAND_PATH = os.path.join(STATE_DIR, "command.json")
WORKER_LOG_PATH = os.path.join(STATE_DIR, "worker.log")
WORKER_MARKER = "flash_worker"


def _ensure_dir():
  os.makedirs(STATE_DIR, exist_ok=True)


def _atomic_write_json(path, data):
  _ensure_dir()
  fd, tmp = tempfile.mkstemp(dir=STATE_DIR, prefix=".tmp-")
  try:
    with os.fdopen(fd, "w") as f:
      json.dump(data, f)
    os.replace(tmp, path)
  except BaseException:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise


def _read_json(path):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def pid_is_worker(pid):
  """True if pid is alive and (where /proc exists) really is a flash worker, not a recycled pid."""
  try:
    os.kill(pid, 0)
  except ProcessLookupError:
    return False
  except PermissionError:
    pass
  cmdline = f"/proc/{pid}/cmdline"
  if os.path.exists("/proc/self/cmdline"):
    try:
      with open(cmdline, "rb") as f:
        return WORKER_MARKER.encode() in f.read()
    except OSError:
      return False
  return True


def active_pid():
  """pid of the live worker holding the lock, else None."""
  try:
    with open(LOCK_PATH) as f:
      pid = int(f.read().strip() or 0)
  except (OSError, ValueError):
    return None
  return pid if pid > 0 and pid_is_worker(pid) else None


def acquire_lock():
  """Take the lock for this process. Returns False if another live worker holds it."""
  _ensure_dir()
  other = active_pid()
  if other is not None and other != os.getpid():
    return False
  tmp = LOCK_PATH + f".{os.getpid()}"
  with open(tmp, "w") as f:
    f.write(str(os.getpid()))
  os.replace(tmp, LOCK_PATH)
  return True


def release_lock():
  try:
    with open(LOCK_PATH) as f:
      if int(f.read().strip() or 0) != os.getpid():
        return
  except (OSError, ValueError):
    return
  try:
    os.unlink(LOCK_PATH)
  except OSError:
    pass


def write_status(status):
  status = dict(status)
  status["updated_at"] = time.time()  # noqa: TID251  (wall clock for display)
  _atomic_write_json(STATUS_PATH, status)


def read_status():
  return _read_json(STATUS_PATH)


def send_command(action, **args):
  seq = time.time_ns()
  _atomic_write_json(COMMAND_PATH, {"seq": seq, "action": action, "args": args})
  return seq


def read_command():
  return _read_json(COMMAND_PATH)


def clear_command():
  try:
    os.unlink(COMMAND_PATH)
  except OSError:
    pass
