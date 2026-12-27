"""Galaxy "Set up XCP automatically": request/result/state files, grey-out, and the manager one-shot."""
import io
import json
from importlib.util import find_spec
import pytest
import subprocess
import threading
from pathlib import Path
from types import SimpleNamespace

from openpilot.starpilot.car.honda import xcp_auto_setup as files
from openpilot.starpilot.car.honda import xcp_radar_logger as logger
from openpilot.system.manager.xcp_auto_oneshot import XcpAutoSetup, pandad_allowed, ONESHOT


def _nn(value):
  """The value, asserted not None (narrows Optional results for the type checker)."""
  assert value is not None
  return value

MAPPED_FW = next(iter(logger._ARRAY_B_LAYOUT_BY_FW))


def _cp_with_fw(fw):
  return SimpleNamespace(carFw=[SimpleNamespace(ecu="fwdRadar", fwVersion=fw.encode())])


class _FakeProc:
  """Stands in for subprocess.Popen: stdout/stderr are readable streams, wait() returns the exit code (or times out)."""

  def __init__(self, cmd, rc=0, out="", err="", hang=False, release=None):
    self.cmd, self.returncode, self.hang, self.release, self.killed = cmd, rc, hang, release, False
    self.stdout, self.stderr = io.StringIO(out), io.StringIO(err)

  def wait(self, timeout=None):
    if self.hang and not self.killed:
      raise subprocess.TimeoutExpired(self.cmd, timeout or 0.0)
    if self.release is not None:
      assert self.release.wait(10)
    return self.returncode

  def kill(self):
    self.killed = True


def _oneshot(tmp_path, popen, alive=lambda: False, **kw):
  return XcpAutoSetup(tmp_path, popen=popen, sleep=lambda s: None, threaded=False, **kw), alive


def _done(rc=0, out="FW x supported: XCP unlocked\n", err=""):
  return lambda cmd, **k: _FakeProc(cmd, rc, out, err)


# ---- ignition-session id (xcpd's drive id) ----------------------------------------------------------------------

def test_drive_session_written_only_on_offroad_to_onroad_transition(tmp_path):
  o, alive = _oneshot(tmp_path, _done())
  o.step(False, alive)
  assert files.drive_session_id(tmp_path) is None  # offroad: nothing yet
  o.step(True, alive)
  first = files.drive_session_id(tmp_path)
  assert first is not None
  for _ in range(5):
    o.step(True, alive)
  assert files.drive_session_id(tmp_path) == first  # onroad: unchanged
  o.step(False, alive)
  assert files.drive_session_id(tmp_path) == first  # going offroad keeps it until the next ignition
  o.step(True, alive)
  second = files.drive_session_id(tmp_path)
  assert second is not None and second != first


def test_drive_session_kept_when_manager_starts_onroad(tmp_path):
  o, alive = _oneshot(tmp_path, _done())
  o.step(True, alive)  # no file yet: made
  sid = files.drive_session_id(tmp_path)
  assert sid is not None
  o2, alive2 = _oneshot(tmp_path, _done())  # manager restarted mid-drive: same session
  o2.step(True, alive2)
  assert files.drive_session_id(tmp_path) == sid


def test_drive_session_id_fails_to_none(tmp_path):
  assert files.drive_session_id(tmp_path) is None
  (tmp_path / files.SESSION_NAME).write_text("not json")
  assert files.drive_session_id(tmp_path) is None
  (tmp_path / files.SESSION_NAME).write_text('{"id": "../x"}')
  assert files.drive_session_id(tmp_path) is None


# ---- grey-out -------------------------------------------------------------------------------------------------

def test_available_when_capable_and_not_done(tmp_path):
  ok, value, reason = files.button_status(MAPPED_FW, True, tmp_path)
  assert ok and value == "Ready" and reason


def test_greyed_when_mapped_fw_and_unlock_confirmed(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  ok, value, reason = files.button_status(MAPPED_FW, True, tmp_path)
  assert not ok and value == "Done" and MAPPED_FW in reason


def test_state_for_other_fw_or_locked_does_not_grey(tmp_path):
  files.write_state(tmp_path, fw="36802-OTHER-0000", unlocked=True, survey="not_needed")
  assert files.button_status(MAPPED_FW, True, tmp_path)[0]
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=False, survey="needed")
  assert files.button_status(MAPPED_FW, True, tmp_path)[0]


def test_unmapped_fw_stays_available_even_after_unlock(tmp_path):
  files.write_state(tmp_path, fw="36802-NEW-0000", unlocked=True, survey="done")
  assert files.button_status("36802-NEW-0000", True, tmp_path)[0]  # may need to be re-run for a fresh survey


def test_greyed_when_not_capable(tmp_path):
  ok, value, reason = files.button_status(MAPPED_FW, False, tmp_path)
  assert not ok and reason


def test_greyed_when_request_pending(tmp_path):
  assert files.write_request(tmp_path)
  ok, value, reason = files.button_status(MAPPED_FW, True, tmp_path)
  assert not ok and value == "Requested"


def test_last_result_is_shown(tmp_path):
  files.write_result(tmp_path, {"status": "ok", "action": "setup", "headline": "XCP unlocked"})
  _, value, reason = files.button_status(MAPPED_FW, True, tmp_path)
  assert value == "Ok" and "XCP unlocked" not in reason  # the outcome is the row headline, not repeated in the description (V4)
  assert files.finished_headline(tmp_path, "setup") == ("ok", "XCP unlocked")


# ---- Galaxy request write -------------------------------------------------------------------------------------

def test_write_request_is_atomic_and_has_timestamp(tmp_path):
  assert files.write_request(tmp_path, now=lambda: 123.0)
  assert json.loads((tmp_path / files.REQUEST_NAME).read_text()) == {"requested_at": 123.0}
  assert [p.name for p in tmp_path.iterdir()] == [files.REQUEST_NAME]


def test_feature_apply_setup_writes_request_only_on_confirm(tmp_path):
  from openpilot.starpilot.ui.honda_xcp_radar_feature import HondaXcpRadarFeature

  cp = SimpleNamespace(brand="honda")
  owner = SimpleNamespace(vehicle_params=lambda: cp, params=None, authority=lambda name: True,
                          vehicle_fingerprint=lambda: "FP")
  feature = HondaXcpRadarFeature(owner, galaxy=lambda: True)
  feature.directory = tmp_path
  feature.capability = lambda: ("honda", "xcp")
  feature._setup_status = lambda result=None: (True, "Ready", "")

  def req(**kw):
    base = {"key": files.KEY, "value": "confirm", "dependencies": (), "related_source": None,
            "capability": ("honda", "xcp"), "vehicle_fingerprint": "FP"}
    base.update(kw)
    return SimpleNamespace(**base)

  assert not feature.apply_setup(req(value="On"))
  assert not feature.apply_setup(req(vehicle_fingerprint="OTHER"))
  assert not feature.apply_setup(req(capability=("x", "y")))
  assert not files.pending(tmp_path)
  feature._setup_status = lambda result=None: (False, "Done", "already")
  assert not feature.apply_setup(req())
  assert not files.pending(tmp_path)
  feature._setup_status = lambda result=None: (True, "Ready", "")
  assert feature.apply_setup(req())
  assert files.pending(tmp_path)


# ---- manager one-shot -----------------------------------------------------------------------------------------

def test_no_request_does_nothing(tmp_path):
  calls = []
  o, alive = _oneshot(tmp_path, lambda *a, **k: calls.append(a))
  o.step(False, alive)
  assert not calls and not o.held.is_set()


def test_request_runs_script_holds_pandad_and_writes_result(tmp_path):
  files.write_request(tmp_path)
  seen = {}

  def popen(cmd, **kw):
    seen["cmd"] = cmd
    seen["held"] = o.held.is_set()
    seen["request_gone"] = not files.pending(tmp_path)
    return _FakeProc(cmd, 0, "noise\nFW x supported: XCP unlocked\n")

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert seen["cmd"][-2:] == ["--auto", "--parked"] and o.timeout == 180
  assert seen["held"] and seen["request_gone"]  # pandad held and the request deleted BEFORE the child ran
  assert not o.held.is_set()  # released afterwards
  res = files.read_result(tmp_path) or {}
  assert res["status"] == "ok" and res["exit_code"] == 0 and "supported" in res["headline"]


def test_waits_for_pandad_exit_before_running(tmp_path):
  files.write_request(tmp_path)
  state: dict = {"alive": 3, "ran_while_alive": None}

  def alive():
    state["alive"] -= 1
    return state["alive"] > 0

  def popen(cmd, **kw):
    state["ran_while_alive"] = state["alive"] > 0
    return _FakeProc(cmd, 0, "ok")

  o, _ = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert state["ran_while_alive"] is False


def test_pandad_never_exits_is_refused_without_running(tmp_path):
  files.write_request(tmp_path)
  calls = []
  o, _ = _oneshot(tmp_path, lambda *a, **k: calls.append(a), pandad_wait=1.0)
  o.step(False, lambda: True)
  assert not calls and (files.read_result(tmp_path) or {})["status"] == "refused" and not o.held.is_set()


def test_onroad_is_refused_and_request_deleted(tmp_path):
  files.write_request(tmp_path)
  calls = []
  o, alive = _oneshot(tmp_path, lambda *a, **k: calls.append(a))
  o.step(True, alive)
  assert not calls and not files.pending(tmp_path) and not o.held.is_set()
  res = files.read_result(tmp_path) or {}
  assert res["status"] == "refused" and "onroad" in res["headline"] and "Offroad" in res["headline"]


def test_timeout_writes_result_and_releases(tmp_path):
  files.write_request(tmp_path)

  procs = []

  def popen(cmd, **kw):
    procs.append(_FakeProc(cmd, hang=True))
    return procs[0]

  o, alive = _oneshot(tmp_path, popen, timeout=0.02)
  o.step(False, alive)
  assert (files.read_result(tmp_path) or {})["status"] == "timeout" and not o.held.is_set()
  assert procs[0].killed  # the child is killed, not left running


def test_child_failure_recorded(tmp_path):
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done(1, "", "ERROR: pandad is running\n"))
  o.step(False, alive)
  res = files.read_result(tmp_path) or {}
  assert res["status"] == "failed" and res["exit_code"] == 1 and "ERROR" in res["headline"]


def test_crash_cannot_loop_and_releases_hold(tmp_path):
  files.write_request(tmp_path)

  def popen(cmd, **kw):
    raise RuntimeError("boom")

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert not files.pending(tmp_path) and not o.held.is_set()
  assert (files.read_result(tmp_path) or {})["status"] == "failed"
  calls = []
  o.run = lambda *a, **k: calls.append(a)
  o.step(False, alive)  # nothing left to run
  assert not calls


def test_pandad_gate_follows_hold():
  assert pandad_allowed(False, None, None)
  ONESHOT.held.set()
  try:
    assert not pandad_allowed(False, None, None)
  finally:
    ONESHOT.held.clear()
  assert pandad_allowed(False, None, None)


def test_script_explains_itself_unless_launched_by_galaxy(monkeypatch, capsys):
  from openpilot.starpilot.car.honda import enable_bosch_a_xcp as script

  monkeypatch.setattr(script, "run", lambda argv=None: None)
  monkeypatch.delenv("XCP_AUTO_FROM_GALAXY", raising=False)
  assert script.main([]) == 0
  out = capsys.readouterr().out
  assert "Galaxy" in out and "--restore" in out and "--auto --parked" in out
  monkeypatch.setenv("XCP_AUTO_FROM_GALAXY", "1")
  script.main([])
  assert capsys.readouterr().out == ""


# ---- unlock gate (hides/blocks XCP Radar Assist until the automatic unlock succeeded) ----------------

def test_unlock_completed_gate(tmp_path):
  assert files.unlock_completed(tmp_path) is False  # missing
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=False, survey="needed")
  assert files.unlock_completed(tmp_path) is False
  (tmp_path / files.STATE_NAME).write_text("{not json")
  assert files.unlock_completed(tmp_path) is False  # corrupt
  (tmp_path / files.STATE_NAME).write_text('{"unlocked": "yes"}')
  assert files.unlock_completed(tmp_path) is False  # not exactly True
  files.write_state(tmp_path, fw="unmapped-fw", unlocked=True, survey="needed")
  assert files.unlock_completed(tmp_path) is True  # any FW


def test_runtime_gate_follows_state_file(tmp_path, monkeypatch):
  from openpilot.starpilot.car.honda import xcp_radar_assist as assist

  class SavedParams:
    def get_param_path(self, key=""):
      return str(tmp_path / "params" / key)

  (tmp_path / "params").mkdir()
  (tmp_path / "params" / assist.KEY).write_bytes(b"1")
  monkeypatch.setattr(files, "DIR", tmp_path / "state")
  cp = _cp_with_fw(MAPPED_FW)
  assert assist._toggle_on(SavedParams(), cp) is False  # stored "1" ignored without the unlock
  files.write_state(tmp_path / "state", fw="36802-NEW-0000", unlocked=True, survey="done")
  assert assist._toggle_on(SavedParams(), _cp_with_fw("36802-NEW-0000")) is False  # unlocked but the FW is not mapped and not verified
  files.write_state(tmp_path / "state", fw=MAPPED_FW, unlocked=True, survey="not_needed")
  assert assist._toggle_on(SavedParams(), cp) is True


def _two_mapped_fws():
  fws = list(logger._ARRAY_B_LAYOUT_BY_FW)
  assert len(fws) >= 2
  return fws[0], fws[1]


def test_runtime_gate_requires_state_fw_to_match_connected_radar(tmp_path, monkeypatch):
  """H1: a state file written for one car must not enable XCP when the device is in another car."""
  from openpilot.starpilot.car.honda import xcp_radar_assist as assist
  from openpilot.starpilot.car.honda.tests.conftest import cp_with_radar_fw
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface as HondaInterface
  from opendbc.car.honda.values import CAR as HondaCAR

  mine, other = _two_mapped_fws()
  state = tmp_path / "state"
  files.write_state(state, fw=mine, unlocked=True, survey="not_needed")
  monkeypatch.setattr(files, "DIR", state)
  monkeypatch.setattr(files, "_mismatch_logged", set())
  logged = []
  import openpilot.common.swaglog as swaglog
  monkeypatch.setattr(swaglog.cloudlog, "warning", lambda msg, *a, **k: logged.append(msg))
  (tmp_path / "params").mkdir()

  class SavedParams:
    def get_param_path(self, key=""):
      return str(tmp_path / "params" / key)

  def civic(fw):
    cp = HondaInterface.get_params(HondaCAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)
    return cp_with_radar_fw(cp, fw) if fw else cp

  assert assist.enabled(SavedParams(), civic(mine)) is True  # same radar: on
  for _ in range(3):
    assert assist.enabled(SavedParams(), civic(other)) is False  # another car's radar: off
  assert len(logged) == 1 and mine in logged[0] and other in logged[0]  # logged once, not per call
  assert assist.enabled(SavedParams(), civic(None)) is False  # no radar FW in CarParams: cannot confirm, off
  assert files.runtime_unlocked(None, state) is False
  assert files.runtime_unlocked(_cp_with_fw(mine), state) is True
  assert files.runtime_unlocked(_cp_with_fw(other), state, verified=False) is False
  # xcpd's start condition (verified=False) still needs the match, but not a verified derived layout
  files.write_state(state, fw="36802-NEW-0000", unlocked=True, survey="done")
  assert files.runtime_unlocked(_cp_with_fw("36802-NEW-0000"), state) is False
  assert files.runtime_unlocked(_cp_with_fw("36802-NEW-0000"), state, verified=False) is True


def test_state_is_read_once_and_unreadable_state_fails_closed(tmp_path, monkeypatch):
  """S1: one snapshot answers both questions; a missing/unreadable state is never "verified"."""
  mine, _ = _two_mapped_fws()
  assert files.fw_verified_for_features(tmp_path) is False  # no state file
  assert files.features_unlocked(tmp_path) is False
  files.write_state(tmp_path, fw=mine, unlocked=True, survey="not_needed")
  real_read, calls = files.read_state, []

  def counting_read(directory=files.DIR):
    calls.append(1)
    return real_read(directory)

  monkeypatch.setattr(files, "read_state", counting_read)
  assert files.runtime_unlocked(_cp_with_fw(mine), tmp_path) is True and len(calls) == 1
  calls.clear()
  assert files.features_unlocked(tmp_path) is True and len(calls) == 1
  # a read that fails after the first one (flaky storage) must not be able to turn the answer on
  monkeypatch.setattr(files, "read_state", lambda directory=files.DIR: None)
  assert files.runtime_unlocked(_cp_with_fw(mine), tmp_path) is False
  assert files.features_unlocked(tmp_path) is False


def test_oneshot_refuses_stale_request_without_ignition(tmp_path):
  calls = []
  oneshot, alive = _oneshot(tmp_path, lambda *a, **k: calls.append(a))
  files.write_request(tmp_path)
  oneshot.step(False, alive, ignition=False)
  assert not calls and not files.pending(tmp_path) and _nn(files.read_result(tmp_path))["status"] == "refused"


# ---- Lock XCP (back to stock) -----------------------------------------------------------------------------------

def test_lock_button_hidden_until_unlocked(tmp_path):
  assert files.lock_button_status(True, tmp_path) is None
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  assert files.lock_button_status(False, tmp_path) is None  # not capable
  ok, value, _ = _nn(files.lock_button_status(True, tmp_path))
  assert ok and value == "Ready"
  files.write_lock_request(tmp_path)
  assert _nn(files.lock_button_status(True, tmp_path))[0] is False and files.pending(tmp_path)


def test_lock_request_runs_disable_and_flips_state(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  calls = []
  oneshot, alive = _oneshot(tmp_path, lambda cmd, **k: calls.append(cmd) or _done(out="XCP post-disable CONNECT: NO REPLY (disabled cleanly)\n")(cmd))
  files.write_lock_request(tmp_path)
  oneshot.step(False, alive)
  assert calls and calls[0][2:] == ["--disable", "--parked"]
  assert not files.pending(tmp_path) and _nn(files.read_result(tmp_path))["status"] == "ok"
  assert files.unlock_completed(tmp_path) is False and _nn(files.read_state(tmp_path))["fw"] == MAPPED_FW


def test_lock_failure_keeps_state(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  oneshot, alive = _oneshot(tmp_path, _done(rc=1, out="ERROR: radar did not answer\n"))
  files.write_lock_request(tmp_path)
  oneshot.step(False, alive)
  assert files.unlock_completed(tmp_path) is True
  assert _nn(files.read_result(tmp_path))["status"] == "failed" and "radar did not answer" in _nn(files.read_result(tmp_path))["headline"]


def test_lock_refused_when_onroad_or_not_unlocked(tmp_path):
  calls = []
  oneshot, alive = _oneshot(tmp_path, lambda *a, **k: calls.append(a))
  files.write_lock_request(tmp_path)
  oneshot.step(False, alive)  # no state file: nothing to lock
  assert not calls and _nn(files.read_result(tmp_path))["status"] == "refused"
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_lock_request(tmp_path)
  oneshot.step(True, alive)  # onroad
  assert not calls and files.unlock_completed(tmp_path) is True


# ---- XCP toggles: always visible, locked until the unlock completed ----------------------------------------------

def _feature(tmp_path, monkeypatch):
  from openpilot.starpilot.ui import honda_xcp_radar_feature as mod

  class Owner:
    params = None

    def authority(self, name):
      return True

    def vehicle_fingerprint(self):
      return "fp"

    def vehicle_params(self):
      return None

  feature = mod.HondaXcpRadarFeature(Owner(), galaxy=lambda: True)
  feature.directory = tmp_path
  monkeypatch.setattr(mod, "capability", lambda cp, params=None: ("cap",))
  monkeypatch.setattr(mod, "assist_capability", lambda cp, params=None: ("cap",))
  monkeypatch.setattr(mod, "read_saved", lambda params, key, n: (None, True))
  return feature, mod


def test_toggles_visible_but_locked_until_unlocked(tmp_path, monkeypatch):
  from openpilot.starpilot.ui.feature_settings_state import FeatureSettingsRequest
  feature, mod = _feature(tmp_path, monkeypatch)
  rows = feature.toggle_rows()
  assert [r.key for r in rows] == ["AlphaHondaXcpRadarAssist", "HondaXcpAnchorOnly"]  # combined toggle, then Anchor-Only
  assert all(r.value == files.LOCKED_VALUE and not r.choices and r.reason == files.LOCKED_MESSAGE for r in rows)
  assert [r.key for r in feature.rows()][:1] == [files.KEY]  # Vehicle page: setup row first, then the toggles
  assert not any(r.key == files.LOCK_KEY for r in feature.rows())
  req = FeatureSettingsRequest("AlphaHondaXcpRadarAssist", None, "On", confirmation=True, capability=("cap",), vehicle_fingerprint="fp")
  assert feature.apply(req) is False
  assert feature.apply(FeatureSettingsRequest("HondaXcpLeadPolicy", None, "On", confirmation=True)) is False  # deprecated key

  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  rows = feature.toggle_rows()
  assert all(r.value == "On" and r.default_value == "On" and r.choices == ("Off", "On") for r in rows)  # both default on once unlocked
  assert files.LOCK_KEY in [r.key for r in feature.rows()]


def test_galaxy_locked_toggle_question_is_the_unlock_message():
  pytest.importorskip("raylib_nb")  # galaxy.settings imports the device UI stack
  from dataclasses import replace
  from openpilot.starpilot.galaxy import settings as galaxy
  from openpilot.starpilot.ui.feature_settings_state import FeatureRow, FeatureSettingsRequest
  row = FeatureRow("AlphaHondaXcpRadarAssist", "XCP Radar Assist", files.LOCKED_VALUE, available=True)
  assert galaxy._xcp_locked(row) and not galaxy._xcp_locked(replace(row, value="Off"))
  assert galaxy._question(row, FeatureSettingsRequest(row.key, None, "confirm", confirmation=True)) == files.LOCKED_MESSAGE


def test_device_tap_on_locked_row_is_an_info_action_with_no_request():
  from openpilot.starpilot.ui import feature_settings_state as fs
  assert fs.LOCKED_VALUE == files.LOCKED_VALUE
  row = fs.FeatureRow("AlphaHondaXcpRadarAssist", "XCP Radar Assist", files.LOCKED_VALUE, available=True, reason=files.LOCKED_MESSAGE)
  state = fs.FeatureSettingsState(rows=(row,), title="Vehicle")
  top = fs.feature_row_top(state)
  action = fs.FeatureInput.target(1900, top + fs.FEATURE_ROW_HEIGHT // 2, state)
  assert action == fs.FeatureUiAction("locked", row)
  assert fs.value_request(state, action) is None
  unlocked = fs.FeatureRow(row.key, row.label, "Off", choices=("Off", "On"), available=True, reason="x")
  assert _nn(fs.FeatureInput.target(1900, top + fs.FEATURE_ROW_HEIGHT // 2, fs.FeatureSettingsState(rows=(unlocked,), title="Vehicle"))).kind == "change"


# ---- running state, discarded presses, XCP still answering, retry wording -----------------------------------------

def test_second_and_lock_requests_during_a_run_are_discarded(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_request(tmp_path)
  started, release, calls = threading.Event(), threading.Event(), []

  def popen(cmd, **kw):
    calls.append(cmd)
    started.set()
    return _FakeProc(cmd, 0, "FW x supported: XCP unlocked\n", release=release)

  o = XcpAutoSetup(tmp_path, popen=popen, sleep=lambda s: None, threaded=True)
  o.step(False, lambda: False)
  assert started.wait(10)
  assert _nn(files.read_result(tmp_path))["status"] == "running"
  files.write_request(tmp_path)
  files.write_lock_request(tmp_path)
  o.step(False, lambda: False)
  assert not files.pending(tmp_path)  # deleted, not left queued
  release.set()
  for _ in range(1000):
    if not o._busy:
      break
    threading.Event().wait(0.01)
  assert not o._busy and not o.held.is_set()
  o.step(False, lambda: False)  # nothing queued behind the run
  assert len(calls) == 1 and calls[0][-2:] == ["--auto", "--parked"]
  assert _nn(files.read_result(tmp_path))["status"] == "ok"


def test_buttons_disabled_while_running(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_result(tmp_path, {"status": "running", "action": "setup", "started_at": files._now() - 5})
  assert files.button_status("36802-NEW-0000", True, tmp_path)[:2] == (False, "Running")
  assert _nn(files.lock_button_status(True, tmp_path))[:2] == (False, "Running")
  seen = {}

  def popen(cmd, **kw):
    seen["setup"] = files.button_status("36802-NEW-0000", True, tmp_path)
    seen["lock"] = files.lock_button_status(True, tmp_path)
    return _FakeProc(cmd, 0, "ok")

  o, alive = _oneshot(tmp_path, popen)
  files.write_lock_request(tmp_path)
  o.step(False, alive)  # real run: the row must say Running from inside the child
  assert seen["setup"][:2] == (False, "Running") and seen["lock"][:2] == (False, "Running")
  assert files.running(tmp_path) is False  # finished result replaced it


def test_stale_running_result_does_not_block(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_result(tmp_path, {"status": "running", "action": "setup", "started_at": files._now() - files.RUNNING_STALE_S - 5})
  assert files.running(tmp_path) is False
  assert files.button_status("36802-NEW-0000", True, tmp_path)[:2] == (True, "Interrupted")
  assert _nn(files.lock_button_status(True, tmp_path))[:2] == (True, "Ready")  # a stale SETUP run: the Lock row shows no value of it
  files.write_result(tmp_path, {"status": "running", "action": "lock", "started_at": files._now() - files.RUNNING_STALE_S - 5})
  assert _nn(files.lock_button_status(True, tmp_path))[:2] == (True, "Interrupted")
  files.write_result(tmp_path, {"status": "running"})  # no timestamp: not trusted either
  assert files.running(tmp_path) is False


def test_oneshot_timeout_matches_staleness_limit():
  assert files.RUNNING_STALE_S > XcpAutoSetup(Path("/nonexistent")).timeout


def test_lock_with_xcp_still_answering_gets_turn_car_off_headline(tmp_path):
  from openpilot.starpilot.car.honda import enable_bosch_a_xcp as script

  assert script.XCP_STILL_ANSWERS == files.XCP_STILL_ANSWERS
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  out = f"Wrote DID 0xFD07[3] = 0x00 (ACK + readback verified)\nXCP post-disable CONNECT: ff0001080000\n{files.XCP_STILL_ANSWERS}\n"
  o, alive = _oneshot(tmp_path, _done(out=out))
  files.write_lock_request(tmp_path)
  o.step(False, alive)
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "ok" and res["headline"] == "Locked, but the radar still answers XCP. Turn the car fully off and on."
  assert files.unlock_completed(tmp_path) is False  # the FD07 write was verified


def test_setup_failed_or_timeout_says_retry_is_safe(tmp_path):
  for popen in (_done(1, "", "ERROR: XCP CONNECT failed\n"), lambda cmd, **kw: _FakeProc(cmd, hang=True)):
    files.write_request(tmp_path)
    o, alive = _oneshot(tmp_path, popen, timeout=0.02)
    o.step(False, alive)
    res = _nn(files.read_result(tmp_path))
    assert res["status"] in ("failed", "timeout")
    assert "Nothing was changed" in res["headline"] and "press Set up again" in res["headline"]  # no step reported: nothing was written


# ---- live progress -----------------------------------------------------------------------------------------------

def test_parse_progress_line():
  assert files.parse_progress("XCP_PROGRESS 3 8 Saving backup\n") == (3, 8, "Saving backup")
  for bad in ("", "noise", "XCP_PROGRESS", "XCP_PROGRESS 3 8", "XCP_PROGRESS x 8 a", "XCP_PROGRESS 0 8 a", "XCP_PROGRESS 9 8 a",
              "XCP_PROGRESS 1 100 a", "see XCP_PROGRESS 3 8 a"):
    assert files.parse_progress(bad) is None


def _watch_progress(tmp_path, lines, seen):
  """stdout stream that records the result file and button text after each line was handled (readers run line by line)."""
  def stream():
    for line in lines:
      yield line
      seen.append((files.read_result(tmp_path), files.running_progress(tmp_path), files.button_status("36802-NEW-0000", True, tmp_path),
                   files.lock_button_status(True, tmp_path)))
  return stream()


def test_progress_lines_update_the_running_result_and_button_text(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_request(tmp_path)
  seen: list = []
  lines = ["noise\n", "XCP_PROGRESS 3 8 Security access\n", "more noise\n", "XCP_PROGRESS 4 8 Saving backup\n"]

  def popen(cmd, **kw):
    proc = _FakeProc(cmd, 0, "")
    proc.stdout = _watch_progress(tmp_path, lines, seen)
    return proc

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert _nn(seen[0][0])["status"] == "running" and "step" not in _nn(seen[0][0]) and seen[0][1] is None  # no progress yet
  assert seen[0][2][1] == "Running"
  running = _nn(seen[1][0])
  assert (running["status"], running["action"], running["step"], running["steps"], running["label"]) == ("running", "setup", 3, 8, "Security access")
  assert running["started_at"] == _nn(seen[3][0])["started_at"]  # the original start time is kept
  assert seen[1][1] == (3, 8, "Security access")
  assert seen[1][2] == (False, "Running 3/8", "Security access…")
  assert seen[3][3][1] == "Running"  # the Lock row shows no step count for another action's run
  assert files.running_progress(tmp_path) is None
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "ok" and res["step"] == 4 and files.running_progress(tmp_path) is None  # the last step is kept, no longer "progress"
  assert "XCP_PROGRESS 4 8 Saving backup" in res["lines"] and "noise" in res["lines"]  # all lines still collected


def test_lock_progress_and_still_answers_detection_survive_streaming(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_lock_request(tmp_path)
  seen: list = []
  out = ["XCP_PROGRESS 5 7 Writing stock setting\n", f"{files.XCP_STILL_ANSWERS}\n"]

  def popen(cmd, **kw):
    proc = _FakeProc(cmd, 0, "")
    proc.stdout = _watch_progress(tmp_path, out, seen)
    return proc

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert _nn(seen[0][0])["action"] == "lock" and seen[0][3] == (False, "Running 5/7", "Writing stock setting…")
  assert _nn(files.read_result(tmp_path))["headline"].startswith("Locked, but the radar still answers XCP")


def test_malformed_progress_is_ignored_and_stale_running_has_no_progress(tmp_path):
  files.write_request(tmp_path)
  seen: list = []

  def popen(cmd, **kw):
    proc = _FakeProc(cmd, 0, "")
    proc.stdout = _watch_progress(tmp_path, ["XCP_PROGRESS 9 8 bad\n", "XCP_PROGRESS a b c\n"], seen)
    return proc

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert all("step" not in _nn(s[0]) for s in seen)
  files.write_result(tmp_path, {"status": "running", "started_at": files._now() - files.RUNNING_STALE_S - 5, "step": 3, "steps": 8, "label": "x"})
  assert files.running_progress(tmp_path) is None


def test_popen_gets_pipes_env_and_script_args(tmp_path):
  files.write_request(tmp_path)
  seen = {}

  def popen(cmd, **kw):
    seen.update(kw, cmd=cmd)
    return _FakeProc(cmd, 0, "ok")

  o, alive = _oneshot(tmp_path, popen)
  o.step(False, alive)
  assert seen["stdout"] == subprocess.PIPE and seen["stderr"] == subprocess.PIPE and seen["text"] is True
  assert seen["errors"] == "replace"  # a stray non-UTF-8 byte must not kill the reader thread
  assert seen["env"]["XCP_AUTO_FROM_GALAXY"] == "1" and seen["cmd"][-2:] == ["--auto", "--parked"]


def test_feature_rows_carry_progress_only_while_running(tmp_path, monkeypatch):
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  setup, lock = feature.rows()[:2]
  assert (setup.key, lock.key) == (files.KEY, files.LOCK_KEY) and setup.progress is None
  files.write_result(tmp_path, {"status": "running", "action": "setup", "started_at": files._now() - 5,
                                "step": 3, "steps": 8, "label": "Saving backup"})
  setup, lock = feature.rows()[:2]
  assert setup.value == "Running 3/8" and setup.reason == "Saving backup…" and not setup.available
  assert setup.progress == (3, 8, "Saving backup")
  assert lock.value == "Running" and lock.progress is None  # the other action's row shows no bar
  if find_spec("raylib_nb") is not None:  # galaxy.settings imports the device UI stack
    from openpilot.starpilot.galaxy.settings import _projection
    assert _projection(setup)["progress"] == {"step": 3, "steps": 8, "label": "Saving backup"}
  files.write_result(tmp_path, {"status": "ok", "headline": "done", "exit_code": 0, "lines": [], "finished_at": files._now()})
  assert feature.rows()[0].progress is None


# ---- live log (terminal box) and finished headline -----------------------------------------------------------------

class _Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


def _stream(tmp_path, lines, seen, clock=None, dt=0.0):
  """stdout stream: after each line is handled, record the result file (and advance the fake monotonic clock by dt before the next)."""
  def gen():
    for line in lines:
      if clock is not None:
        clock.t += dt
      yield line
      seen.append(files.read_result(tmp_path))
  return gen()


def _run(tmp_path, lines, *, lock=False, clock=None, dt=0.0, rc=0, err="", seen=None):
  (files.write_lock_request if lock else files.write_request)(tmp_path)
  seen = [] if seen is None else seen

  def popen(cmd, **kw):
    proc = _FakeProc(cmd, rc, "", err)
    proc.stdout = _stream(tmp_path, lines, seen, clock, dt)
    return proc

  kw = {"monotonic": clock} if clock is not None else {}
  o, alive = _oneshot(tmp_path, popen, **kw)
  o.step(False, alive)
  return seen


def test_log_tail_is_capped_at_200_lines_and_200_chars_each(tmp_path):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  lines = [f"line {i} " + "x" * 400 + "\n" for i in range(250)]
  _run(tmp_path, lines)
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "ok" and len(res["log"]) == 200
  assert res["log"][0].startswith("line 50 ") and res["log"][-1].startswith("line 249 ")
  assert all(len(entry) == 200 and not entry.endswith("\n") for entry in res["log"])
  assert len(res["lines"]) <= 15  # the summary keeps its own, shorter, tail
  assert files.log_tail(tmp_path, "setup") == tuple(res["log"])


def test_log_writes_are_rate_limited_but_progress_and_final_always_write(tmp_path):
  clock = _Clock()
  lines = ["a\n", "b\n", "c\n", "d\n", "XCP_PROGRESS 2 8 Reading radar firmware\n", "e\n"]
  seen = _run(tmp_path, lines, clock=clock, dt=0.1)  # 0.1 s between lines: a plain write only every 0.5 s
  assert [_nn(r)["log"] for r in seen[:4]] == [[]] * 4  # a-d arrived within 0.5 s of the start: not written yet
  progress = _nn(seen[4])  # the XCP_PROGRESS line writes immediately, log included
  assert progress["step"] == 2 and progress["log"][-1] == "XCP_PROGRESS 2 8 Reading radar firmware"
  assert _nn(seen[5])["log"] == progress["log"]  # "e" arrived 0.1 s later: still not written
  final = _nn(files.read_result(tmp_path))
  assert final["status"] == "ok" and final["log"][-1] == "e"  # the final result has everything


def test_log_writes_again_once_half_a_second_passed(tmp_path):
  clock = _Clock()
  seen = _run(tmp_path, ["a\n", "b\n", "c\n"], clock=clock, dt=0.6)
  assert [r["log"] for r in map(_nn, seen[:3])] == [["a"], ["a", "b"], ["a", "b", "c"]]


def test_stderr_goes_to_the_log_too_so_a_failure_is_readable(tmp_path):
  _run(tmp_path, ["XCP_PROGRESS 3 8 Security access\n"], rc=1, err="ERROR: UDS 27 62 timeout\n")
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "failed" and "ERROR: UDS 27 62 timeout" in res["log"] and res["log"][0].startswith("XCP_PROGRESS 3 8")


@pytest.mark.parametrize("line,expected", [
  ("seed: 1a2b3c4d", "seed: …"),
  ("UDS seed = 0x1A2B3C4D received", "UDS seed = … received"),
  ("security key 5f6e7d8c sent", "security key … sent"),
  ("key=5f6e7d8c", "key=…"),
  ("Unexpected 27 61 response: 67611a2b3c4d", "Unexpected 27 61 response: …"),
  ("ERROR: UDS 27 62 unexpected response: 7f2735", "ERROR: UDS 27 62 unexpected response: 7f2735"),  # negative response: no secret
  ("DID 0xFD07 (48B): 00ff00ff  [byte[7] = 0x00]", "DID 0xFD07 (48B): 00ff00ff  [byte[7] = 0x00]"),
  ("GET_SEED response 1a2b3c4d", "GET_SEED response …"),
  ("seed_hex=1a2b3c4d", "seed_hex=…"),
  ("SEED_KEY 5f6e7d8c9a", "SEED_KEY …"),
  ("UDS 2761 unexpected response: 67611a2b3c4d5e6f", "UDS 2761 unexpected response: …"),
  ("UDS 27 61 unexpected response: 6761aabbccdd", "UDS 27 61 unexpected response: …"),
  ("UDS 2762aabbccdd unexpected response: 7f2735", "UDS 2762 unexpected response: 7f2735"),  # the key bytes go, the negative response stays
  ("FW 36802-TVA-A060 supported: XCP unlocked", "FW 36802-TVA-A060 supported: XCP unlocked"),
  ("NRC invalidKey 0x35", "NRC invalidKey 0x35"),
])
def test_seed_and_key_hex_are_redacted(line, expected):
  from openpilot.system.manager.xcp_auto_oneshot import redact
  assert redact(line) == expected


def test_redaction_applies_to_log_and_summary_lines(tmp_path):
  _run(tmp_path, ["seed 1a2b3c4d\n", "key 5f6e7d8c\n"], err="Unexpected 27 61 response: 67611a2b3c4d\n")
  res = _nn(files.read_result(tmp_path))
  blob = json.dumps(res)
  for secret in ("1a2b3c4d", "5f6e7d8c", "67611a2b3c4d"):
    assert secret not in blob
  assert {"seed …", "key …", "Unexpected 27 61 response: …"} <= set(res["log"])


def test_timeout_keeps_the_log_and_final_results_carry_the_action(tmp_path):
  files.write_request(tmp_path)

  def popen(cmd, **kw):
    proc = _FakeProc(cmd, 0, "", hang=True)
    proc.stdout = io.StringIO("Saved FD07 backup\n")
    return proc

  o, alive = _oneshot(tmp_path, popen, timeout=0.02)
  o.step(False, alive)
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "timeout" and res["action"] == "setup" and res["log"] == ["Saved FD07 backup"]
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  _run(tmp_path, ["bye\n"], lock=True)
  assert _nn(files.read_result(tmp_path))["action"] == "lock"


def test_new_run_starts_with_an_empty_log_and_refusals_have_none(tmp_path):
  _run(tmp_path, ["old output\n"])
  seen = _run(tmp_path, ["fresh\n"])
  assert _nn(files.read_result(tmp_path))["log"] == ["fresh"]
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done())
  o.step(True, alive)  # onroad: refused
  res = _nn(files.read_result(tmp_path))
  assert res["status"] == "refused" and res["log"] == [] and res["action"] == "setup" and seen


def test_log_tail_and_headline_helpers_only_answer_for_the_result_action(tmp_path):
  files.write_result(tmp_path, {"status": "failed", "headline": "ERROR: bad", "action": "setup", "log": ["a", "b", 3], "finished_at": files._now()})
  assert files.log_tail(tmp_path, "setup") == ("a", "b") and files.log_tail(tmp_path, "lock") == () and files.log_tail(tmp_path) == ()
  assert files.finished_headline(tmp_path, "setup") == ("failed", "ERROR: bad")
  assert files.finished_headline(tmp_path, "lock") == ("", "")
  files.write_result(tmp_path, {"status": "running", "headline": "", "action": "setup", "log": ["x"], "started_at": files._now()})
  assert files.log_tail(tmp_path, "setup") == ("x",) and files.finished_headline(tmp_path, "setup") == ("", "")
  files.write_result(tmp_path, {"status": "ok", "headline": "done", "log": ["a" * 500] * 300, "action": "lock"})
  tail = files.log_tail(tmp_path, "lock")
  assert len(tail) == 200 and all(len(line) == 200 for line in tail)


def test_only_the_active_action_row_gets_progress_log_and_headline(tmp_path, monkeypatch):
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_result(tmp_path, {"status": "running", "action": "lock", "started_at": files._now() - 5, "step": 5, "steps": 7,
                                "label": "Writing stock setting", "log": ["one", "two"]})
  setup, lock = feature.rows()[:2]
  assert (lock.progress, lock.log, lock.headline) == ((5, 7, "Writing stock setting"), ("one", "two"), None)
  assert (setup.progress, setup.log, setup.headline) == (None, (), None) and setup.value == "Running" and lock.value == "Running 5/7"
  files.write_result(tmp_path, {"status": "failed", "action": "lock", "headline": "ERROR: radar said no", "log": ["one", "ERROR: radar said no"],
                                "finished_at": files._now()})
  setup, lock = feature.rows()[:2]
  assert (lock.progress, lock.log, lock.headline) == (None, ("one", "ERROR: radar said no"), ("failed", "ERROR: radar said no"))
  assert (setup.log, setup.headline) == ((), None)
  files.write_result(tmp_path, {"status": "ok", "action": "setup", "headline": "FW x supported", "log": ["z"], "finished_at": files._now()})
  setup, lock = feature.rows()[:2]
  assert (setup.log, setup.headline) == (("z",), ("ok", "FW x supported")) and (lock.log, lock.headline) == ((), None)
  assert setup.progress is None


@pytest.mark.skipif(find_spec("raylib_nb") is None, reason="galaxy.settings imports the device UI stack")
def test_projection_serialises_log_and_headline_when_the_ui_stack_is_available(tmp_path, monkeypatch):
  from openpilot.starpilot.galaxy.settings import _projection
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_result(tmp_path, {"status": "failed", "action": "setup", "headline": "ERROR: x", "log": ["a"], "finished_at": files._now()})
  setup, lock = feature.rows()[:2]
  row = _projection(setup)
  assert row["log"] == ["a"] and row["headline"] == "ERROR: x" and row["headlineStatus"] == "failed"
  assert "log" not in _projection(lock) and "headline" not in _projection(lock)


# ---- Lock stays reachable after a half unlock (M1) ------------------------------------------------------------------

def _setup_result(tmp_path, status, **extra):
  files.write_result(tmp_path, {"status": status, "action": "setup", "headline": "x", "finished_at": files._now(), **extra})


@pytest.mark.parametrize("status,step,offered", [
  ("failed", 7, True), ("failed", 5, True), ("failed", None, True), ("timeout", 6, True), ("failed", 4, False), ("timeout", 1, False),
  ("ok", 8, False), ("refused", None, False),
])
def test_lock_offered_after_a_setup_that_may_have_written(tmp_path, status, step, offered):
  _setup_result(tmp_path, status, **({} if step is None else {"step": step, "steps": 8}))
  assert files.lock_offered(tmp_path) is offered
  assert files.unlock_completed(tmp_path) is False  # the runtime gate is unchanged
  assert (files.lock_button_status(True, tmp_path) is not None) is offered
  assert files.lock_button_status(False, tmp_path) is None


def test_lock_offered_after_an_interrupted_late_setup_but_not_after_a_lock_or_unlocked_state_check(tmp_path):
  files.write_result(tmp_path, {"status": "running", "action": "setup", "started_at": files._now() - files.RUNNING_STALE_S - 5, "step": 6, "steps": 8})
  assert files.lock_offered(tmp_path) is True
  files.write_result(tmp_path, {"status": "failed", "action": "lock", "step": 6, "finished_at": files._now()})
  assert files.lock_offered(tmp_path) is False
  assert files.lock_offered(tmp_path / "missing") is False


def test_half_unlock_can_be_locked_and_the_lock_row_survives_a_failed_or_refused_lock(tmp_path):
  _setup_result(tmp_path, "failed", step=7, steps=8)
  calls = []
  o, alive = _oneshot(tmp_path, lambda cmd, **k: calls.append(cmd) or _FakeProc(cmd, 1, "XCP_PROGRESS 2 7 Reading radar firmware\n", "ERROR: boom\n"))
  files.write_lock_request(tmp_path)
  o.step(False, alive)  # no state file, but FD07 may be set: the lock runs
  assert calls and calls[0][-2:] == ["--disable", "--parked"]
  assert _nn(files.read_result(tmp_path))["status"] == "failed" and files.lock_offered(tmp_path) is True  # failed lock: still offered
  files.write_lock_request(tmp_path)
  o.step(False, alive, ignition=False)  # refused early: still offered
  assert _nn(files.read_result(tmp_path))["status"] == "refused" and files.lock_button_status(True, tmp_path) is not None
  o2, alive = _oneshot(tmp_path, _done(out="XCP post-disable CONNECT: NO REPLY (disabled cleanly)\n"))
  files.write_lock_request(tmp_path)
  o2.step(False, alive)
  assert _nn(files.read_result(tmp_path))["status"] == "ok" and files.lock_offered(tmp_path) is False  # locked: row goes away
  files.write_lock_request(tmp_path)
  o2.step(False, alive)
  assert "nothing to lock" in _nn(files.read_result(tmp_path))["headline"] and files.lock_offered(tmp_path) is False


def test_early_setup_failure_after_half_unlock_keeps_lock_offered(tmp_path):
  _setup_result(tmp_path, "timeout", step=6, steps=8)
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done(1, "XCP_PROGRESS 1 8 Checking car is parked\n", "ERROR: vehicle moving\n"))
  o.step(False, alive)
  assert _nn(files.read_result(tmp_path))["step"] == 1 and files.lock_offered(tmp_path) is True


# ---- failure headlines: where, why in plain words, what to do (M2, S1, S2, N2, N3, V5) --------------------------------

def _fail(tmp_path, stdout, stderr="", *, lock=False, rc=1):
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  (files.write_lock_request if lock else files.write_request)(tmp_path)
  o, alive = _oneshot(tmp_path, _done(rc, stdout, stderr))
  o.step(False, alive)
  return _nn(files.read_result(tmp_path))


def test_early_failure_says_nothing_was_changed_and_is_not_cut(tmp_path):
  res = _fail(tmp_path, "XCP_PROGRESS 1 8 Checking car is parked\n", "ERROR: vehicle is moving\n")
  assert res["headline"] == ("Failed at step 1/8 (Checking car is parked): ERROR: vehicle is moving " +
                             "Nothing was changed. Fix the problem above (car parked, ignition on, Drive Mode Offroad) and press Set up again.")
  assert "may already be changed" not in res["headline"] and res["step"] == 1 and res["steps"] == 8
  res = _fail(tmp_path, "", "ERROR: no progress at all\n")  # no step line: also before the write
  assert res["headline"].endswith("Nothing was changed. Fix the problem above (car parked, ignition on, Drive Mode Offroad) and press Set up again.")
  res = _fail(tmp_path, "XCP_PROGRESS 4 7 Saving backup\n", "ERROR: disk full\n", lock=True)
  assert res["headline"] == "Failed at step 4/7 (Saving backup): ERROR: disk full Nothing was changed. Fix the problem above and press Lock again."


def test_late_failure_gets_the_retry_note_with_the_error_kept_to_300_chars(tmp_path):
  assert files.WRITE_STEP == 5
  res = _fail(tmp_path, "XCP_PROGRESS 5 8 Writing radar setting\n", "ERROR: " + "x" * 400 + "\n")
  from openpilot.system.manager.xcp_auto_oneshot import RETRY_NOTE
  assert RETRY_NOTE.startswith("The radar setting may already be changed. Press Set up again (safe: it skips the write if already set and keeps the " +
                               "original backup), or press Lock XCP to go back to stock. If it keeps failing, turn the car fully off and on")
  assert res["headline"].startswith("Failed at step 5/8 (Writing radar setting): ERROR: xxx") and res["headline"].endswith(RETRY_NOTE)
  assert res["headline"].count("x") == 300 - len("ERROR: ")  # the error line itself is capped at 300 characters, the note is not cut
  assert files.finished_headline(tmp_path, "setup")[1] == res["headline"]
  res = _fail(tmp_path, "XCP_PROGRESS 6 7 Verifying setting\n", "ERROR: readback differs\n", lock=True)
  assert res["headline"].endswith("The radar setting may already be changed. Press Lock again (safe).") and "Nothing was changed" not in res["headline"]


def test_timeout_headline_says_where_it_stopped(tmp_path):
  late, early = "XCP_PROGRESS 7 8 Checking XCP answers\n", "XCP_PROGRESS 2 8 Reading radar firmware\n"
  for step_line, expect in ((late, "may already be changed"), (early, "Nothing was changed")):
    files.write_request(tmp_path)

    def popen(cmd, line=step_line, **kw):
      proc = _FakeProc(cmd, 0, "", hang=True)
      proc.stdout = io.StringIO(line)
      return proc

    o, alive = _oneshot(tmp_path, popen, timeout=0.02)
    o.step(False, alive)
    res = _nn(files.read_result(tmp_path))
    assert res["status"] == "timeout" and res["headline"].startswith("Failed at step ") and "timeout after 0.02 s" in res["headline"]
    assert expect in res["headline"]


def test_every_refused_or_timed_out_try_is_logged(tmp_path, monkeypatch):
  """The result file keeps only the last try, so each one must reach the system log, ignition off included."""
  import openpilot.common.swaglog as swaglog
  logged = []
  monkeypatch.setattr(swaglog.cloudlog, "warning", lambda msg, *a, **k: logged.append(msg))
  tries = [
    ((False, lambda: False, False), "refused: ignition is off. Turn the ignition fully ON or start the engine"),
    ((True, lambda: False, True), "refused: onroad."),
    ((False, lambda: True, True), "refused: pandad did not stop in time"),
    ((False, lambda: False, True), "timeout after 0.02 s"),
  ]
  for args, text in tries:
    logged.clear()
    files.write_request(tmp_path)
    o, _ = _oneshot(tmp_path, lambda cmd, **k: _FakeProc(cmd, hang=True), timeout=0.02, pandad_wait=1.0)
    o.step(*args)
    assert len([m for m in logged if text in m]) == 1, (text, logged)


def test_refusal_wording_and_internal_errors(tmp_path):
  files.write_request(tmp_path)
  o, _ = _oneshot(tmp_path, _done(), pandad_wait=1.0)
  o.step(False, lambda: True)
  assert _nn(files.read_result(tmp_path))["headline"] == ("refused: pandad did not stop in time; nothing was changed. " +
                                                          "Wait a minute and press again; if it repeats, reboot the device.")
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done())

  def alive_then_onroad():  # pandad stops, then the car goes onroad before the child would start
    o.started = True
    return False

  o.step(False, alive_then_onroad)
  assert _nn(files.read_result(tmp_path))["headline"] == ("refused: the car went onroad before the setup started; nothing was changed. " +
                                                          "Park it, set Drive Mode to Offroad, and press again.")

  def boom(cmd, **kw):
    raise RuntimeError("boom")

  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, boom)
  o.step(False, alive)
  from openpilot.system.manager.xcp_auto_oneshot import RETRY_NOTE
  assert _nn(files.read_result(tmp_path))["headline"] == "internal error: RuntimeError: boom " + RETRY_NOTE
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_lock_request(tmp_path)
  o, alive = _oneshot(tmp_path, boom)
  o.step(False, alive)
  assert _nn(files.read_result(tmp_path))["headline"] == "internal error: RuntimeError: boom The radar may already be locked; press Lock again."


LOCKOUT = "The radar is locked out after a failed key; turn the car fully off, wait 10 s, turn ignition on and try again."
SESSION = "The radar does not accept this request in its current session; turn the car fully off and on, then try again."
NO_ANSWER = "The radar did not answer. Check the ignition is fully ON or the engine is running, then try again."
CONDITIONS = "The radar refused (conditions not correct): make sure the car is parked with ignition on."


@pytest.mark.parametrize("error,expected", [
  ("ERROR: UDS 27 62 unexpected response: 7f2735", "The radar rejected the security key."),
  ("ERROR: UDS 2762 unexpected response: 7f2736", LOCKOUT),
  ("ERROR: UDS 2762 unexpected response: 7f2737", LOCKOUT),
  ("ERROR: UDS 10 60 unexpected response: 7f1022", CONDITIONS),
  ("ERROR: UDS 22fd07 unexpected response: 7f2231", "The radar refused the request (out of range); this radar firmware may not be supported."),
  ("ERROR: UDS 2761 unexpected response: 7f2733", "The radar denied security access; turn the car fully off and on, then try again."),
  ("ERROR: UDS 2e fd07 unexpected response: 7f2e7f", SESSION),
  ("ERROR: UDS 2761 unexpected response: 7f2711", "The radar does not support this request."),
  ("ERROR: UDS 2761 unexpected response: 7f2712", "The radar does not support this request."),
  ("ERROR: XCP CONNECT still failed after enabling FD07[7]: NO REPLY", NO_ANSWER),
  ("ERROR: UDS 22f181 unexpected response: ", NO_ANSWER),
  ("ERROR: radar timeout", NO_ANSWER),
])
def test_friendly_errors(error, expected):
  assert files.friendly_error(error) == expected


def test_unmapped_errors_stay_raw_and_the_plain_text_replaces_the_raw_code_in_the_headline_only(tmp_path):
  assert files.friendly_error("ERROR: Unexpected multi-byte FD07 diff") is None
  assert files.friendly_error("ERROR: UDS 27 62 unexpected response: 7f2799") is None  # unknown NRC
  res = _fail(tmp_path, "XCP_PROGRESS 3 8 Security access\n", "ERROR: UDS 27 62 unexpected response: 7f2735\n")
  assert res["headline"].startswith("Failed at step 3/8 (Security access): The radar rejected the security key. Nothing was changed.")
  assert "7f2735" not in res["headline"] and "ERROR: UDS 27 62 unexpected response: 7f2735" in res["log"]  # the raw code stays in the log


# ---- interrupted run (M3) --------------------------------------------------------------------------------------------

def test_stale_running_result_reads_as_interrupted_with_buttons_enabled(tmp_path, monkeypatch):
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  stale = {"status": "running", "action": "setup", "started_at": files._now() - files.RUNNING_STALE_S - 5, "step": 6, "steps": 8,
           "label": "Verifying setting", "log": ["── a", "b"]}
  files.write_result(tmp_path, stale)
  assert files.interrupted(tmp_path) and files.running_progress(tmp_path) is None
  setup, lock = feature.rows()[:2]
  assert (setup.value, setup.available, setup.progress) == ("Interrupted", True, None)
  assert setup.headline == ("failed", files.INTERRUPTED_HEADLINE) and setup.log == ("── a", "b") and lock.headline is None
  assert files.INTERRUPTED_HEADLINE == ("Interrupted (the device restarted?). The radar setting may already be changed; press Set up again (safe) " +
                                        "or Lock XCP to go back to stock.")
  assert lock.available and lock.value == "Ready"
  files.write_result(tmp_path, {**stale, "started_at": files._now() - 5})  # a live run is not interrupted
  assert not files.interrupted(tmp_path) and files.finished_headline(tmp_path, "setup") == ("", "")


def test_oneshot_can_start_again_after_an_interrupted_run(tmp_path):
  files.write_result(tmp_path, {"status": "running", "action": "setup", "started_at": files._now() - 999, "step": 6, "steps": 8, "label": "x"})
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done())
  o.step(False, alive)
  assert _nn(files.read_result(tmp_path))["status"] == "ok" and not files.interrupted(tmp_path)


# ---- tones, log markers, Setup row shows a finished lock, one read per refresh ---------------------------------------

def test_attention_oks_get_the_warning_tone(tmp_path):
  for headline in ("FW x is supported and XCP is unlocked, but the toggles were NOT turned on: car not capable.",
                   "Locked, but the radar still answers XCP. Turn the car fully off and on."):
    files.write_result(tmp_path, {"status": "ok", "action": "lock", "headline": headline, "finished_at": files._now()})
    assert files.finished_headline(tmp_path, "lock") == ("warning", headline)
  files.write_result(tmp_path, {"status": "ok", "action": "lock", "headline": "disabled cleanly", "finished_at": files._now()})
  assert files.finished_headline(tmp_path, "lock")[0] == "ok"


def test_progress_markers_read_as_step_headings_in_the_log_tail(tmp_path):
  files.write_result(tmp_path, {"status": "failed", "action": "setup", "finished_at": files._now(),
                                "log": ["XCP_PROGRESS 3 8 Security access", "ERROR: x", "XCP_PROGRESS 9 8 bad", "see XCP_PROGRESS 1 8 y"]})
  assert files.log_tail(tmp_path, "setup") == ("── Step 3/8 · Security access ──", "ERROR: x", "XCP_PROGRESS 9 8 bad", "see XCP_PROGRESS 1 8 y")


def test_setup_row_keeps_the_last_lock_result_when_the_lock_row_is_hidden(tmp_path, monkeypatch):
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=False, survey="not_needed")
  files.write_result(tmp_path, {"status": "ok", "action": "lock", "headline": "XCP post-disable: disabled cleanly",
                                "log": ["XCP_PROGRESS 7 7 Checking XCP answers", "done"], "lock_offered": False, "finished_at": files._now()})
  rows = feature.rows()
  assert rows[0].key == files.KEY and all(row.key != files.LOCK_KEY for row in rows)
  assert rows[0].headline == ("ok", "XCP post-disable: disabled cleanly") and rows[0].log == ("── Step 7/7 · Checking XCP answers ──", "done")
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")  # Lock row shown: it owns the lock result
  setup, lock = feature.rows()[:2]
  assert setup.headline is None and setup.log == () and lock.headline == ("ok", "XCP post-disable: disabled cleanly")


def test_rows_read_the_result_file_once(tmp_path, monkeypatch):
  feature, _ = _feature(tmp_path, monkeypatch)
  files.write_state(tmp_path, fw=MAPPED_FW, unlocked=True, survey="not_needed")
  files.write_result(tmp_path, {"status": "failed", "action": "lock", "headline": "h", "log": ["a"], "finished_at": files._now()})
  reads = []
  real = files.read_result
  monkeypatch.setattr(files, "read_result", lambda directory=files.DIR: reads.append(directory) or real(directory))
  assert len(feature.rows()) == 4  # setup, lock, XCP Radar Assist, Anchor-Only
  assert len(reads) == 1


# ---- reader/worker races and the silent stretch (S4, S6) -----------------------------------------------------------------

def test_late_reader_output_never_overwrites_the_final_result(tmp_path):
  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, _done())
  o.step(False, alive)
  final = files.read_result(tmp_path)
  o._ingest("straggler\n", [])
  o._progress(3, 8, "late")
  o._write_running()
  assert files.read_result(tmp_path) == final
  idle, _ = _oneshot(tmp_path, _done())
  idle._write_running()  # never started: nothing to write either
  assert files.read_result(tmp_path) == final


def test_log_is_flushed_while_the_script_is_silent(tmp_path):
  clock = _Clock()
  files.write_request(tmp_path)
  seen: list = []
  consumed = threading.Event()

  def stdout():
    yield "XCP_PROGRESS 2 8 Reading radar firmware\n"
    yield "survey page 1\n"  # within 0.5 s of the progress write: held back
    consumed.set()

  class SilentProc(_FakeProc):
    def __init__(self, cmd):
      super().__init__(cmd)
      self.stdout, self.calls = stdout(), 0

    def wait(self, timeout=None):
      assert consumed.wait(5)
      assert timeout is not None and timeout <= 0.5
      self.calls += 1
      seen.append((clock.t, list((files.read_result(tmp_path) or {}).get("log", []))))
      if self.calls <= 3:
        clock.t += 0.6  # a silent stretch: the script prints nothing, the wait times out
        raise subprocess.TimeoutExpired(self.cmd, timeout)
      return 0

  o, alive = _oneshot(tmp_path, lambda cmd, **kw: SilentProc(cmd), monotonic=clock)
  o.step(False, alive)
  assert seen[0][1] == ["XCP_PROGRESS 2 8 Reading radar firmware"]  # the held-back line is not on disk yet
  assert seen[1][1] == ["XCP_PROGRESS 2 8 Reading radar firmware", "survey page 1"]  # flushed by the wait loop, no new output needed
  assert _nn(files.read_result(tmp_path))["status"] == "ok"


def test_wait_loop_respects_the_overall_timeout(tmp_path):
  clock = _Clock()
  waits = []

  class Hung(_FakeProc):
    def wait(self, timeout=None):
      waits.append(timeout)
      if self.killed:
        return 0
      clock.t += timeout or 0.0
      raise subprocess.TimeoutExpired(self.cmd, timeout or 0.0)

  files.write_request(tmp_path)
  o, alive = _oneshot(tmp_path, lambda cmd, **kw: Hung(cmd), monotonic=clock, timeout=1.2)
  o.step(False, alive)
  assert waits[:3] == [0.5, 0.5, pytest.approx(0.2)] and _nn(files.read_result(tmp_path))["status"] == "timeout"
