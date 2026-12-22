"""While the Galaxy EPS flasher owns the panda, pandad stays stopped and reboot/shutdown/uninstall wait for it."""
import os
from types import SimpleNamespace
from typing import cast

import pytest

from opendbc.car.structs import car
from openpilot.common.params import Params
import openpilot.system.manager.process_config as process_config
from openpilot.system.manager.manager import exit_requests

NO_PARAMS = cast(Params, None)    # pandad_allowed is stubbed: never read
NO_CP = cast(car.CarParams, None)


@pytest.fixture
def lock(tmp_path, monkeypatch):
  path = tmp_path / "lock"
  monkeypatch.setattr(process_config, "EPS_FLASH_LOCK", str(path))
  return path


def test_lock_counts_only_a_live_flash_worker(lock, monkeypatch):
  assert not process_config.eps_flash_active()  # no lock
  lock.write_text("not a pid")
  assert not process_config.eps_flash_active()
  lock.write_text(str(os.getpid()))  # a live process, but not the worker (pid reuse after a crash)
  assert not process_config.eps_flash_active()
  real_open = open

  def fake_open(path, *args, **kwargs):
    if path == f"/proc/{os.getpid()}/cmdline":
      return real_open(lock.parent / "cmdline", *args, **kwargs)
    return real_open(path, *args, **kwargs)
  (lock.parent / "cmdline").write_bytes(b"python3\x00/data/openpilot/eps_tools/flash_worker.py\x00--image\x00x.rwd\x00")
  monkeypatch.setattr("builtins.open", fake_open)
  assert process_config.eps_flash_active()


def test_pandad_stops_only_while_flashing(monkeypatch):
  monkeypatch.setattr(process_config, "pandad_allowed", lambda started, params, CP: True)
  monkeypatch.setattr(process_config, "eps_flash_active", lambda: False)
  assert process_config.pandad_run(False, NO_PARAMS, NO_CP)
  monkeypatch.setattr(process_config, "eps_flash_active", lambda: True)
  assert not process_config.pandad_run(False, NO_PARAMS, NO_CP)
  monkeypatch.setattr(process_config, "pandad_allowed", lambda started, params, CP: False)
  monkeypatch.setattr(process_config, "eps_flash_active", lambda: False)
  assert not process_config.pandad_run(False, NO_PARAMS, NO_CP)  # the XCP one-shot gate still applies
  assert process_config.managed_processes["pandad"].should_run is process_config.pandad_run


def test_exit_requests_wait_for_the_flash_and_log_once(monkeypatch):
  set_params = {"DoReboot", "DoShutdown"}
  params = cast(Params, SimpleNamespace(get_bool=lambda key: key in set_params))
  warnings = []
  monkeypatch.setattr("openpilot.system.manager.manager.cloudlog.warning", warnings.append)
  deferred: set[str] = set()
  assert exit_requests(params, True, deferred) == []
  assert exit_requests(params, True, deferred) == []
  assert sorted(warnings) == ["DoReboot deferred until the EPS flash finishes", "DoShutdown deferred until the EPS flash finishes"]
  assert exit_requests(params, False, deferred) == ["DoShutdown", "DoReboot"]
  assert deferred == set()
  set_params.clear()
  assert exit_requests(params, False, deferred) == []
