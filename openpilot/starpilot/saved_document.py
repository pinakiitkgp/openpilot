"""One exact-source Params document replacement under the native Params lock."""

from collections.abc import Callable
from dataclasses import dataclass
import fcntl
import os
from pathlib import Path
import tempfile
import time

from openpilot.starpilot.saved_source import read_saved


LOCK_WAIT_SECONDS = .25


def acquire_native_lock(fd: int) -> None:
  deadline = time.monotonic() + LOCK_WAIT_SECONDS
  while True:
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
      return
    except BlockingIOError:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise
      time.sleep(min(.01, remaining))


@dataclass(frozen=True)
class WriteResult:
  committed: bool
  verified: bool


def commit_exact(params, *, key: str, max_bytes: int, raw: bytes, expected: bytes | None,
                 authorized: Callable[[], bool], temp_prefix: str, disable_bools: tuple[str, ...] = (),
                 lock_root: Path | None = None) -> WriteResult:
  """Stage outside the lock; recheck authority and source before replacement."""
  if not authorized():
    return WriteResult(False, False)
  source, readable = read_saved(params, key, max_bytes)
  if not readable or source != expected:
    return WriteResult(False, False)
  temporary = None
  temporary_off = {}
  lock_fd = None
  committed = False
  try:
    destination = Path(params.get_param_path(key))
    root = destination.parent.parent if lock_root is None else lock_root
    with tempfile.NamedTemporaryFile(prefix=temp_prefix, dir=root, delete=False) as stage:
      temporary = stage.name
      stage.write(raw)
      stage.flush()
      os.fsync(stage.fileno())
    for other_key in disable_bools:
      with tempfile.NamedTemporaryFile(prefix=temp_prefix, dir=root, delete=False) as stage:
        temporary_off[other_key] = stage.name
        stage.write(b"0")
        stage.flush()
        os.fsync(stage.fileno())
    lock_fd = os.open(root / ".lock", os.O_CREAT | os.O_RDONLY, 0o775)
    acquire_native_lock(lock_fd)
    if not authorized():
      return WriteResult(False, False)
    source, readable = read_saved(params, key, max_bytes)
    if not readable or source != expected:
      return WriteResult(False, False)
    to_disable = []
    for other_key in disable_bools:
      other, other_readable = read_saved(params, other_key, max_bytes)
      if not other_readable or other not in (None, b"0", b"1"):
        return WriteResult(False, False)
      # A missing preference can default to On. Save an explicit Off.
      if other != b"0":
        to_disable.append(other_key)
    if not authorized():
      return WriteResult(False, False)
    for other_key in to_disable:
      os.replace(temporary_off[other_key], params.get_param_path(other_key))
      del temporary_off[other_key]
    os.replace(temporary, destination)
    temporary = None
    committed = True
    parents = {destination.parent, *(Path(params.get_param_path(k)).parent for k in to_disable)}
    for parent in parents:
      directory = os.open(parent, os.O_RDONLY)
      try:
        os.fsync(directory)
      finally:
        os.close(directory)
    observed, readable = read_saved(params, key, max_bytes)
    return WriteResult(True, readable and observed == raw)
  except (OSError, ValueError, TypeError):
    return WriteResult(committed, False)
  finally:
    if lock_fd is not None:
      os.close(lock_fd)
    for staged in (temporary, *temporary_off.values()):
      if staged is not None:
        try:
          os.unlink(staged)
        except OSError:
          pass
