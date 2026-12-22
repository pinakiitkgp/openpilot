"""One combined XCP Radar Assist toggle: lead policy follows it, it defaults on, and on is inert until the XCP unlock."""
from pathlib import Path

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HondaCAR
from openpilot.starpilot.car.honda import xcp_auto_setup as files, xcp_radar_assist as assist
from openpilot.starpilot.car.honda.tests.conftest import cp_with_radar_fw
from openpilot.starpilot.car.honda.xcp_radar_logger import _ARRAY_B_LAYOUT_BY_FW

REPO = Path(__file__).resolve().parents[5]


def _cp():
  return cp_with_radar_fw(HondaInterface.get_params(HondaCAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False))


def _saved(tmp_path):
  (tmp_path / "params").mkdir(exist_ok=True)

  class SavedParams:
    def get_param_path(self, key=""):
      return str(tmp_path / "params" / key)

  return SavedParams()


def test_default_is_on():
  header = (REPO / "openpilot/common/params_keys.h").read_text()
  assert '{"AlphaHondaXcpRadarAssist", {PERSISTENT, BOOL, "1"}}' in header
  assert "DEPRECATED" in next(ln for ln in header.splitlines() if '"HondaXcpLeadPolicy"' in ln)


def test_default_on_when_unlocked_and_lead_policy_follows_the_toggle(tmp_path):
  params, cp = _saved(tmp_path), _cp()  # conftest provides the unlock state with a table FW
  key_file = tmp_path / "params" / assist.KEY
  assert assist.enabled(params, cp) is True and assist.lead_policy_enabled(params, cp) is True  # nothing saved: default on
  for raw, expect in ((b"1", True), (b"0", False), (b"2", False), (b"", False), (b"1", True)):
    key_file.write_bytes(raw)
    assert assist.enabled(params, cp) is expect
    assert assist.lead_policy_enabled(params, cp) is assist.enabled(params, cp) is expect
  # the deprecated lead-policy key is never read
  key_file.write_bytes(b"1")
  (tmp_path / "params" / assist.LEAD_POLICY_KEY).write_bytes(b"0")
  assert assist.lead_policy_enabled(params, cp) is True
  key_file.write_bytes(b"0")
  (tmp_path / "params" / assist.LEAD_POLICY_KEY).write_bytes(b"1")
  assert assist.lead_policy_enabled(params, cp) is False


def test_default_on_but_not_unlocked_both_features_off(tmp_path, monkeypatch):
  params, cp = _saved(tmp_path), _cp()
  monkeypatch.setattr(files, "DIR", tmp_path / "no_state")  # no unlock state file
  assert assist.enabled(params, cp) is False and assist.lead_policy_enabled(params, cp) is False
  (tmp_path / "params" / assist.KEY).write_bytes(b"1")  # even an explicit on
  assert assist.enabled(params, cp) is False and assist.lead_policy_enabled(params, cp) is False
  # unlocked but FW neither mapped nor verified: still off
  files.write_state(tmp_path / "state", fw="36802-NEW-0000", unlocked=True, survey="done")
  monkeypatch.setattr(files, "DIR", tmp_path / "state")
  assert assist.enabled(params, cp) is False and assist.lead_policy_enabled(params, cp) is False
  files.write_state(tmp_path / "state", fw=next(iter(_ARRAY_B_LAYOUT_BY_FW)), unlocked=True, survey="not_needed")
  assert assist.enabled(params, cp) is True and assist.lead_policy_enabled(params, cp) is True


def test_one_row_locked_without_unlock(tmp_path, monkeypatch):
  from types import SimpleNamespace
  from openpilot.starpilot.ui.honda_xcp_radar_feature import HondaXcpRadarFeature
  cp = _cp()
  owner = SimpleNamespace(params=_saved(tmp_path), vehicle_params=lambda: cp, vehicle_fingerprint=lambda: cp.carFingerprint,
                          authority=lambda _: True)
  feature = HondaXcpRadarFeature(owner, galaxy=lambda: True)
  feature.directory = tmp_path / "no_state"
  rows = feature.toggle_rows()
  assert [r.key for r in rows] == [assist.KEY, assist.ANCHOR_ONLY_KEY]
  assert all(r.value == files.LOCKED_VALUE and r.reason == files.LOCKED_MESSAGE and not r.choices for r in rows)
