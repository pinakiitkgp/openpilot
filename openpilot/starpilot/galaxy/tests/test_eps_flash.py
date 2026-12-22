"""EPS flasher page: images are validated exactly like eps-update.py, and nothing starts unless parked and confirmed."""
import importlib.util
import io
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.galaxy import eps_flash
from openpilot.starpilot.galaxy.eps_flash import EpsFlash, EpsFlashRefused, eps_firmware

TOOLS = Path(BASEDIR) / "eps_tools"


def refuse_worker(*args, **kwargs):
  raise AssertionError("worker started")


def rwd_image():
  spec = importlib.util.spec_from_file_location("eps_tools_test_tools", TOOLS / "tests" / "test_tools.py")
  assert spec is not None and spec.loader is not None
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module.image()  # valid image whose header 3 lists software ID "A"


def car(fw="A", brand="honda"):
  return SimpleNamespace(brand=brand, carFw=[SimpleNamespace(ecu="eps", fwVersion=fw.encode())])


@pytest.fixture
def flasher(tmp_path, monkeypatch):
  state = tmp_path / "state"
  monkeypatch.setenv("EPS_FLASH_STATE_DIR", str(state))
  current = SimpleNamespace(cp=car(), cp_raw=b"cp", parked=True)
  context = SimpleNamespace(sample=lambda: current, close=lambda: None)
  owner = EpsFlash(context, upload_dir=tmp_path / "uploads", clock=iter(range(1000)).__next__)
  monkeypatch.setattr(owner.cli(), "find_images", list)
  return owner, current, tmp_path


def upload(owner, name, data):
  return owner.upload(name, io.BytesIO(data), len(data))


def test_eps_firmware_reads_only_the_eps_entry():
  cp = SimpleNamespace(carFw=[SimpleNamespace(ecu="engine", fwVersion=b"X"), SimpleNamespace(ecu="eps", fwVersion=b"39990-TG7-A070\x00")])
  assert eps_firmware(cp) == "39990-TG7-A070"
  assert eps_firmware(SimpleNamespace(carFw=[])) is None
  assert eps_firmware(None) is None


def test_upload_lists_valid_image_matching_the_car(flasher):
  owner, _, _ = flasher
  result = upload(owner, "39990-TG7-A070 test+1.rwd", rwd_image())
  page = owner.page()
  assert page["visible"] and page["parked"] and page["carFw"] == "A" and not page["worker"]["active"]
  [image] = page["images"]
  assert image["id"] == result["id"] and image["flashable"] and image["matches"] and image["problem"] is None


def test_images_from_every_folder_labeled_by_folder(tmp_path, monkeypatch):
  tools, saved = tmp_path / "eps_tools", tmp_path / "saved"
  (tools / "rwd").mkdir(parents=True)
  data = rwd_image()
  (tools / "rwd" / "copied.rwd").write_bytes(data)
  (tools / "loose.RWD").write_bytes(data)
  context = SimpleNamespace(sample=lambda: SimpleNamespace(cp=car(), cp_raw=b"cp", parked=True), close=lambda: None)
  owner = EpsFlash(context, upload_dir=saved)
  cli = owner.cli()
  monkeypatch.setattr(cli, "RWD_DIR", str(tools / "rwd"))
  monkeypatch.setattr(cli, "HERE", str(tools))
  monkeypatch.setattr(cli, "SAVED_DIR", str(saved))
  upload(owner, "uploaded.rwd", data)
  assert {Path(p).name for p in cli.find_images()} == {"copied.rwd", "loose.RWD", "uploaded.rwd"}  # flash.py sees uploads too
  assert {i["name"]: i["source"] for i in owner.page()["images"]} == {"copied.rwd": "rwd", "loose.RWD": "eps_tools", "uploaded.rwd": "saved"}


@pytest.mark.parametrize("name", ["../x.rwd", ".hidden.rwd", "x.bin", "a/b.rwd", "", "x" * 130 + ".rwd", "naïve.rwd"])
def test_upload_rejects_unsafe_names(flasher, name):
  owner, _, tmp_path = flasher
  with pytest.raises(ValueError):
    upload(owner, name, rwd_image())
  assert not list((tmp_path / "uploads").glob("*")) if (tmp_path / "uploads").exists() else True


def test_upload_refuses_image_eps_update_would_refuse(flasher):
  owner, _, tmp_path = flasher
  data = bytearray(rwd_image())
  data[-40] ^= 0xFF  # firmware checksum no longer matches
  with pytest.raises(EpsFlashRefused, match="can't be flashed"):
    upload(owner, "broken.rwd", bytes(data))
  with pytest.raises(EpsFlashRefused):
    upload(owner, "garbage.rwd", b"not an rwd")
  assert list((tmp_path / "uploads").iterdir()) == []


def test_upload_size_limits(flasher):
  owner, _, _ = flasher
  with pytest.raises(ValueError):
    owner.upload("x.rwd", io.BytesIO(b""), 0)
  with pytest.raises(ValueError):
    owner.upload("x.rwd", io.BytesIO(b""), eps_flash.MAX_UPLOAD_BYTES + 1)
  with pytest.raises(OSError):
    owner.upload("x.rwd", io.BytesIO(b"short"), 100)


def test_dropped_invalid_image_is_listed_but_never_started(flasher, monkeypatch):
  owner, _, tmp_path = flasher
  folder = tmp_path / "uploads"
  folder.mkdir()
  data = bytearray(rwd_image())
  data[-40] ^= 0xFF
  (folder / "bad.rwd").write_bytes(bytes(data))
  [image] = owner.page()["images"]
  assert not image["flashable"] and image["problem"]
  monkeypatch.setattr(eps_flash.subprocess, "Popen", refuse_worker)
  with pytest.raises(EpsFlashRefused, match="can't be flashed"):
    owner.start({"image": image["id"], "acceptMismatch": True})


def test_start_refusals(flasher, monkeypatch):
  owner, current, _ = flasher
  image_id = upload(owner, "good.rwd", rwd_image())["id"]
  monkeypatch.setattr(eps_flash.subprocess, "Popen", refuse_worker)
  for payload in (None, {}, {"image": 1}, {"image": image_id, "acceptMismatch": "yes"}, {"image": image_id, "extra": 1}):
    with pytest.raises(ValueError):
      owner.start(payload)
  with pytest.raises(EpsFlashRefused, match="no longer available"):
    owner.start({"image": image_id + ".gone"})
  current.parked = False
  with pytest.raises(EpsFlashRefused, match="fully off"):
    owner.start({"image": image_id})
  current.parked, current.cp = True, car(brand="toyota")
  with pytest.raises(EpsFlashRefused, match="Honda"):
    owner.start({"image": image_id})
  current.cp = car(fw="B")
  with pytest.raises(EpsFlashRefused, match="confirm the warning"):
    owner.start({"image": image_id})


def test_start_spawns_detached_worker_for_matching_image(flasher, monkeypatch):
  owner, _, _ = flasher
  image_id = upload(owner, "good.rwd", rwd_image())["id"]
  ipc = owner.ipc()
  calls = []

  def popen(cmd, **kwargs):
    calls.append((cmd, kwargs))
    ipc.write_status({"state": "waiting_for_panda", "allowed": []})
  monkeypatch.setattr(eps_flash.subprocess, "Popen", popen)
  result = owner.start({"image": image_id})
  [(cmd, kwargs)] = calls
  assert cmd[1:] == [str(TOOLS / "flash_worker.py"), "--image", image_id]
  assert kwargs["start_new_session"] and kwargs["stdin"] is eps_flash.subprocess.DEVNULL
  assert result["status"]["state"] == "waiting_for_panda"


def test_start_refused_while_a_flash_runs(flasher, monkeypatch):
  owner, _, _ = flasher
  image_id = upload(owner, "good.rwd", rwd_image())["id"]
  monkeypatch.setattr(owner.ipc(), "active_pid", lambda: 1234)
  with pytest.raises(EpsFlashRefused, match="already running"):
    owner.start({"image": image_id})


def test_commands_need_a_worker_allowed_action_and_flash_confirm(flasher, monkeypatch):
  owner, _, _ = flasher
  ipc = owner.ipc()
  sent = []
  monkeypatch.setattr(ipc, "send_command", lambda action, **args: sent.append((action, args)))
  for payload in (None, {"action": 1}, {"action": "flash", "args": []}, {"action": "abort", "args": {"bus": 1}},
                  {"action": "set_bus", "args": {"bus": "1"}}, {"action": "flash", "extra": 1}):
    with pytest.raises(ValueError):
      owner.command(payload)
  with pytest.raises(EpsFlashRefused, match="Press FLASH"):
    owner.command({"action": "flash", "args": {"confirm": "flash"}})
  with pytest.raises(EpsFlashRefused, match="No flash"):
    owner.command({"action": "abort"})
  monkeypatch.setattr(ipc, "active_pid", lambda: 1234)
  ipc.write_status({"state": "await_dry_run", "allowed": ["dry_run", "skip_dry_run", "abort"]})
  with pytest.raises(EpsFlashRefused, match="isn't available"):
    owner.command({"action": "flash", "args": {"confirm": "FLASH"}})
  assert owner.command({"action": "dry_run"}) == {"sent": "dry_run"}
  ipc.write_status({"state": "await_confirm", "allowed": ["flash", "dry_run", "abort"]})
  owner.command({"action": "flash", "args": {"confirm": "FLASH"}})
  assert sent == [("dry_run", {}), ("flash", {"confirm": "FLASH"})]
