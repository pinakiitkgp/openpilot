"""Honda EPS flasher page: a front end for eps_tools/flash_worker.py.

The page lists .rwd images, starts the worker detached, relays button presses as commands and shows the worker's
status. The worker owns the panda (manager stops pandad while it holds its lock) and keeps running if Galaxy restarts
or the page is closed. Every flash decision (dry run, FLASH confirm, validation) is the worker's and eps-update.py's;
this module only refuses what can be refused before the worker starts.
"""
from pathlib import Path
import contextlib
import importlib.util
import io
import os
import re
import subprocess
import sys
import threading
import time

from openpilot.common.basedir import BASEDIR

EPS_TOOLS_DIR = Path(BASEDIR) / "eps_tools"
# Uploads go outside the openpilot checkout so updates keep them; flash.py lists this folder too (its SAVED_DIR).
# Off device (no /data/media/0) they go to eps_tools/rwd.
UPLOAD_DIR = Path("/data/media/0/eps_tools") if Path("/data/media/0").is_dir() else EPS_TOOLS_DIR / "rwd"
MAX_UPLOAD_BYTES = 4 * 1024 * 1024
UPLOAD_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9+,._ -]{0,118}\.rwd", re.IGNORECASE)
COMMAND_ARGS = {"set_bus": {"bus"}, "flash": {"confirm"}, "retry": {"confirm"}}


class EpsFlashRefused(Exception):
  """A request the page should show as-is (HTTP 409)."""


def eps_firmware(cp):
  """The EPS software ID from CarParams.carFw, or None."""
  for fw in getattr(cp, "carFw", None) or ():
    if str(getattr(fw, "ecu", "")) == "eps":
      value = bytes(fw.fwVersion).decode("latin-1", "replace").strip("\x00").strip()
      if value:
        return value
  return None


class EpsFlash:
  def __init__(self, context, *, tools_dir=EPS_TOOLS_DIR, upload_dir=UPLOAD_DIR, clock=time.monotonic):
    self.context, self.clock = context, clock
    self.tools_dir, self.upload_dir = Path(tools_dir), Path(upload_dir)
    self.lock = threading.Lock()
    self.modules = {}
    self.checked = {}

  def close(self):
    self.context.close()

  def _module(self, name, filename):
    if name not in self.modules:
      if str(self.tools_dir) not in sys.path:
        sys.path.insert(0, str(self.tools_dir))  # flash.py and flash_ipc.py import their siblings by plain name
      spec = importlib.util.spec_from_file_location(name, self.tools_dir / filename)
      if spec is None or spec.loader is None:
        raise ImportError(f"can't load {self.tools_dir / filename}")
      module = importlib.util.module_from_spec(spec)
      spec.loader.exec_module(module)
      self.modules[name] = module
    return self.modules[name]

  def cli(self):
    return self._module("eps_tools_flash", "flash.py")

  def ipc(self):
    return self._module("eps_tools_flash_ipc", "flash_ipc.py")

  def problem(self, path):
    """Why eps-update.py would refuse this image (its validate_fw, same three checks), or None."""
    check_rwd = self.cli().check_rwd
    from rwd_format.x5a import x5a  # eps_tools is on sys.path once flash.py is loaded
    try:
      with open(path, "rb") as f, contextlib.redirect_stdout(io.StringIO()):  # check_rwd prints per-check PASS lines
        fw = x5a(f.read())
        check_rwd.validate_container(fw)
        check_rwd.validate_firmware(fw)
        check_rwd.require_uds_flashable(fw)
    except Exception as error:  # x5a raises assorted errors on malformed files
      return str(error) or "not a readable .rwd file"
    return None

  # ── page ──────────────────────────────────────────────────────────────────
  def car(self):
    ctx = self.context.sample()
    cp = ctx.cp
    brand = getattr(cp, "brand", None) if cp is not None else None
    return {"parked": bool(ctx.parked), "honda": None if brand is None else brand == "honda", "carFw": eps_firmware(cp)}

  def image_paths(self):
    files = {Path(p) for p in self.cli().find_images()}
    if self.upload_dir.is_dir():
      files |= {p for p in self.upload_dir.iterdir() if p.suffix.lower() == ".rwd" and p.is_file()}
    return sorted({p.resolve() for p in files}, key=lambda p: p.name.lower())

  def source(self, path):
    """Which folder an image is in: "saved" (uploads, kept across updates), "rwd" (eps_tools/rwd) or "eps_tools"."""
    if path.parent == self.upload_dir.resolve():
      return "saved"
    return "rwd" if path.parent == Path(self.cli().RWD_DIR).resolve() else "eps_tools"

  def image(self, path, car_norm):
    cli = self.cli()
    info = path.stat()
    key = (str(path), info.st_mtime_ns, info.st_size)
    checked = self.checked.get(key)
    if checked is None:
      versions = cli.rwd_supported_versions(str(path))
      checked = {"problem": self.problem(path), "versions": sorted(versions or [])}
      self.checked = {k: v for k, v in self.checked.items() if k[0] != key[0]}
      self.checked[key] = checked
    return {"id": str(path), "name": path.name, "size": info.st_size,
            "source": self.source(path),
            "flashable": checked["problem"] is None, "problem": checked["problem"],
            "matches": bool(car_norm and car_norm in checked["versions"]), "versions": checked["versions"]}

  def images(self, car_fw):
    car_norm = self.cli().norm_fw(car_fw) if car_fw else None
    result = []
    for path in self.image_paths():
      try:
        result.append(self.image(path, car_norm))
      except OSError:
        continue
    return result

  def worker(self):
    ipc = self.ipc()
    pid = ipc.active_pid()
    return {"active": pid is not None, "status": ipc.read_status()}

  def page(self):
    car = self.car()
    return {"version": 1, **car, "visible": car["honda"] is not False, "images": self.images(car["carFw"]),
            "uploadFolder": str(self.upload_dir), "rwdFolder": self.cli().RWD_DIR, "worker": self.worker()}

  # ── actions ───────────────────────────────────────────────────────────────
  def start(self, payload):
    if (type(payload) is not dict or set(payload) - {"image", "acceptMismatch"} or type(payload.get("image")) is not str or
        type(payload.get("acceptMismatch", False)) is not bool):
      raise ValueError("Invalid flasher request")
    ipc, cli = self.ipc(), self.cli()
    with self.lock:
      if ipc.active_pid() is not None:
        raise EpsFlashRefused("A flash is already running")
      car = self.car()
      if not car["parked"]:
        raise EpsFlashRefused("Turn the car fully off before starting the flasher")
      if car["honda"] is False:
        raise EpsFlashRefused("The EPS flasher is for Honda and Acura")
      image = next((i for i in self.images(car["carFw"]) if i["id"] == payload["image"]), None)
      if image is None:
        raise EpsFlashRefused("That image is no longer available; refresh the list")
      if not image["flashable"]:
        raise EpsFlashRefused(f"{image['name']} can't be flashed: {image['problem']}")
      if not image["matches"] and not payload.get("acceptMismatch"):
        raise EpsFlashRefused(f"{image['name']} doesn't list your EPS software; confirm the warning to continue")

      os.makedirs(ipc.STATE_DIR, exist_ok=True)
      ipc.clear_command()
      try:
        os.unlink(ipc.STATUS_PATH)
      except OSError:
        pass
      with open(ipc.WORKER_LOG_PATH, "ab") as log:
        # Own session: the worker must outlive Galaxy restarts and a closed page.
        subprocess.Popen([sys.executable, str(self.tools_dir / "flash_worker.py"), "--image", image["id"]],
                         cwd=self.tools_dir, env=cli.subprocess_env(), stdin=subprocess.DEVNULL, stdout=log,
                         stderr=subprocess.STDOUT, start_new_session=True)
      deadline = self.clock() + 5.0
      while self.clock() < deadline:
        if ipc.read_status():
          return self.worker()
        time.sleep(0.1)
    raise RuntimeError("The flash worker did not start")

  def command(self, payload):
    if (type(payload) is not dict or set(payload) - {"action", "args"} or type(payload.get("action")) is not str or
        type(payload.get("args", {})) is not dict):
      raise ValueError("Invalid flasher command")
    action, args = payload["action"], payload.get("args", {})
    if set(args) - COMMAND_ARGS.get(action, set()):
      raise ValueError("Invalid flasher command")
    if action == "set_bus" and type(args.get("bus")) is not int:
      raise ValueError("Invalid bus")
    if action in ("flash", "retry") and args.get("confirm") != "FLASH":
      raise EpsFlashRefused("Press FLASH to confirm")
    ipc = self.ipc()
    if ipc.active_pid() is None:
      raise EpsFlashRefused("No flash is running")
    status = ipc.read_status() or {}
    if action not in (status.get("allowed") or []):
      raise EpsFlashRefused("That step isn't available right now; refresh")
    ipc.send_command(action, **args)
    return {"sent": action}

  def upload(self, name, stream, size):
    if type(name) is not str or UPLOAD_NAME.fullmatch(name) is None:
      raise ValueError("Upload a .rwd file (letters, digits, + , . _ - and spaces in the name)")
    if not 0 < size <= MAX_UPLOAD_BYTES:
      raise ValueError("EPS .rwd files are under 4 MB")
    self.upload_dir.mkdir(parents=True, exist_ok=True)
    target = self.upload_dir / name
    partial = self.upload_dir / f".{name}.part"
    try:
      remaining = size
      with open(partial, "wb") as f:
        while remaining:
          chunk = stream.read(min(65536, remaining))
          if not chunk:
            raise OSError("upload ended early")
          f.write(chunk)
          remaining -= len(chunk)
      problem = self.problem(partial)
      if problem is not None:
        raise EpsFlashRefused(f"{name} can't be flashed: {problem}")
      os.replace(partial, target)
    finally:
      partial.unlink(missing_ok=True)
    return {"saved": True, "id": str(target.resolve()), "name": name}
