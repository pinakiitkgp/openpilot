"""Tests for `enable_bosch_a_xcp.py --auto` (decision logic after the unlock).

Real: argument parsing, the --enable path (fake radar from test_enable_bosch_a_xcp), the real FW-normalization
helper that imports xcp_radar_logger, backups. Mocked at the module boundary: run_flash_survey, Params
(openpilot.common.params needs the native libparams), and _car_capable (needs CarParamsPersistent).
"""
from __future__ import annotations

from pathlib import Path

import pytest

import openpilot.starpilot.car.honda.enable_bosch_a_xcp as tool
from openpilot.starpilot.car.honda.tests.test_enable_bosch_a_xcp import _FakeRadar

FD07 = bytes.fromhex("010d271821" + "00" * 43)
SUPPORTED_FW = "36802-TBA-A150"
UNSUPPORTED_FW = "36802-ZZZ-A999"


class _FakeParams:
  def __init__(self):
    self.store: dict[str, bool] = {}
    self.puts: list[str] = []

  def put_bool(self, key, val):
    self.puts.append(key)
    self.store[key] = val

  def get_bool(self, key):
    return self.store.get(key, False)


@pytest.fixture
def env(monkeypatch):
  params = _FakeParams()
  calls = {"survey": 0, "params_made": 0}

  def fake_survey(xcp, *, radar_fw, out_path, pages_to_scan):
    calls["survey"] += 1
    Path(out_path).write_text("{}")
    return {"pages": [{"page_addr": "0xa6000"}], "reconstructed": None}

  def make_params():
    calls["params_made"] += 1
    return params

  monkeypatch.setattr(tool, "run_flash_survey", fake_survey)
  monkeypatch.setattr(tool, "_make_params", make_params)
  monkeypatch.setattr(tool, "_car_capable", lambda p: (True, ""))
  return params, calls


def _run(radar, argv):
  return tool.run(argv, panda=radar, skip_proc_check=True, passive_listen_s=0.01, post_write_wait_s=0.01)


def test_supported_fw_sets_both_params_and_skips_survey(env, tmp_path, capsys):
  params, calls = env
  radar = _FakeRadar(fw=SUPPORTED_FW, fd07=FD07)
  res = _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert radar.fd07[7] == 1 and radar.nvm_writes == 1
  assert params.store == {"AlphaHondaXcpRadarAssist": True}
  assert calls["survey"] == 0
  assert res["mode"] == "auto" and res["auto"]["supported"] is True
  assert f"FW {SUPPORTED_FW} supported: XCP unlocked, XCP Radar Assist ON. Restart openpilot / reboot." in capsys.readouterr().out


def test_unsupported_fw_unlocks_surveys_and_leaves_params(env, tmp_path, capsys):
  params, calls = env
  radar = _FakeRadar(fw=UNSUPPORTED_FW, fd07=FD07)
  res = _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert radar.fd07[7] == 1 and radar.nvm_writes == 1  # unlocked
  assert calls["survey"] == 1
  assert calls["params_made"] == 0 and params.puts == []
  assert res["auto"]["supported"] is False
  out = capsys.readouterr().out
  assert "send this file to the Biscuit Labs devs" in out and f"{UNSUPPORTED_FW}_xcp_survey.json" in out


def test_survey_failure_exits_nonzero_keeps_unlock(env, tmp_path, monkeypatch, capsys):
  params, _ = env

  def boom(*a, **k):
    raise TimeoutError("link died")

  monkeypatch.setattr(tool, "run_flash_survey", boom)
  radar = _FakeRadar(fw=UNSUPPORTED_FW, fd07=FD07)
  with pytest.raises(RuntimeError, match="--disable"):
    _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert radar.fd07[7] == 1 and params.puts == []


def test_guard_failure_touches_nothing(env, tmp_path, monkeypatch, capsys):
  params, calls = env
  radar = _FakeRadar(fw=SUPPORTED_FW, fd07=FD07)

  # 1. missing --parked
  with pytest.raises(RuntimeError, match="requires --parked"):
    _run(radar, ["--auto", "--backup-dir", str(tmp_path)])

  # 2. openpilot/pandad still running
  def running():
    raise RuntimeError("pandad is running")

  monkeypatch.setattr(tool, "check_pandad_stopped", running)
  with pytest.raises(RuntimeError, match="pandad"):
    tool.run(["--auto", "--parked", "--backup-dir", str(tmp_path)], panda=radar, passive_listen_s=0.01, post_write_wait_s=0.01)
  # main() maps the RuntimeError to a non-zero exit before it ever opens a panda
  assert tool.main(["--auto", "--parked", "--backup-dir", str(tmp_path)]) == 1
  assert tool.main(["--auto", "--backup-dir", str(tmp_path)]) == 1

  assert radar.nvm_writes == 0 and radar.fd07[7] == 0
  assert calls == {"survey": 0, "params_made": 0} and params.puts == []
  assert not list(tmp_path.iterdir())  # no backup written either


def test_fingerprint_fallback_only_is_unsupported(monkeypatch):
  from openpilot.starpilot.car.honda import xcp_radar_logger as logger

  # An unknown FW still resolves through the logger's Civic fingerprint fallback when carFw is empty; --auto must not.
  assert logger._resolve_array_b_layout_optional(type("CP", (), {"carFw": [], "carFingerprint": "HONDA_CIVIC_BOSCH"})()) is not None
  assert tool._radar_fw_supported(UNSUPPORTED_FW) is False
  assert tool._radar_fw_supported("") is False
  assert tool._radar_fw_supported(SUPPORTED_FW) is True
  assert tool._radar_fw_supported(SUPPORTED_FW + "\x00\x00 ") is True  # same normalization as the logger


def test_incapable_car_unlocks_but_leaves_toggles(env, tmp_path, monkeypatch, capsys):
  params, calls = env
  monkeypatch.setattr(tool, "_car_capable", lambda p: (False, "release branch"))
  radar = _FakeRadar(fw=SUPPORTED_FW, fd07=FD07)
  res = _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert radar.fd07[7] == 1 and params.puts == [] and calls["survey"] == 0
  assert res["auto"]["capable"] is False
  assert "NOT turned on: release branch" in capsys.readouterr().out


def _progress_lines(out):
  return [line.split(" ", 3)[1:] for line in out.splitlines() if line.startswith("XCP_PROGRESS ")]


def test_auto_prints_progress_lines_in_order(env, tmp_path, capsys):
  _run(_FakeRadar(fw=SUPPORTED_FW, fd07=FD07), ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert _progress_lines(capsys.readouterr().out) == [
    ["1", "8", "Checking car is parked"], ["2", "8", "Reading radar firmware"], ["3", "8", "Security access"],
    ["4", "8", "Saving backup"], ["5", "8", "Writing radar setting"], ["6", "8", "Verifying setting"],
    ["7", "8", "Checking XCP answers"], ["8", "8", "Turning on XCP Radar Assist"]]


def test_auto_unmapped_fw_finishes_with_survey_step(env, tmp_path, capsys):
  _run(_FakeRadar(fw=UNSUPPORTED_FW, fd07=FD07), ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  steps = _progress_lines(capsys.readouterr().out)
  assert [s[0] for s in steps] == [str(n) for n in range(1, 9)] and steps[-1] == ["8", "8", "Capturing radar survey"]


def test_disable_prints_progress_lines_in_order(tmp_path, capsys):
  unlocked = bytearray(FD07)
  unlocked[7] = 1
  _run(_FakeRadar(fw=SUPPORTED_FW, fd07=bytes(unlocked)), ["--disable", "--parked", "--backup-dir", str(tmp_path)])
  assert _progress_lines(capsys.readouterr().out) == [
    ["1", "7", "Checking car is parked"], ["2", "7", "Reading radar firmware"], ["3", "7", "Security access"],
    ["4", "7", "Saving backup"], ["5", "7", "Writing stock setting"], ["6", "7", "Verifying setting"],
    ["7", "7", "Checking XCP answers"]]


def test_manual_modes_print_no_progress_lines(tmp_path, capsys):
  _run(_FakeRadar(fw=SUPPORTED_FW, fd07=FD07), ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert "XCP_PROGRESS" not in capsys.readouterr().out
