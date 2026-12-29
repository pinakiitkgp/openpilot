"""Tests for the single combined XCP toggle (AlphaHondaXcpRadarAssist) as the xcpd row and start condition."""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HondaCAR, HondaFlags
from openpilot.common.params import Params
from openpilot.starpilot.car.honda import xcp_auto_setup as files
from openpilot.starpilot.car.honda.tests.conftest import cp_with_radar_fw
from openpilot.starpilot.car.honda.xcp_radar_assist import ANCHOR_ONLY_KEY, ANCHOR_ONLY_LABEL, anchor_only_enabled
from openpilot.starpilot.car.honda.xcpd_toggle import DEPRECATED_DAEMON_KEY, KEY, LABEL, capability, enabled
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_reset_question import feature_reset_question
from openpilot.starpilot.ui.feature_settings_state import (
  FEATURE_ROW_HEIGHT, FeatureInput, FeaturePage, FeatureSettingsRequest, FeatureSettingsState, FeatureUiAction, feature_row_top,
)
from openpilot.starpilot.ui.honda_xcp_radar_feature import HondaXcpRadarFeature as HondaXcpDaemonFeature


def _civic_cp():
  return cp_with_radar_fw(HondaInterface.get_params(HondaCAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False))


def test_capability_supported_and_unsupported(tmp_path):
  params = Params(str(tmp_path))
  cp = _civic_cp()
  assert capability(cp, params) is not None
  assert capability(None, params) is None
  other = SimpleNamespace(brand="toyota", carFingerprint="TOYOTA_RAV4_TSS2_2023", radarUnavailable=False,
                          notCar=False, passive=False, dashcamOnly=False)
  assert capability(other, params) is None
  radarless = SimpleNamespace(brand=cp.brand, carFingerprint=cp.carFingerprint, radarUnavailable=False, notCar=False,
                              passive=False, dashcamOnly=False, flags=int(cp.flags) | int(HondaFlags.BOSCH_RADARLESS),
                              alternativeExperience=0, openpilotLongitudinalControl=True, pcmCruise=False)
  assert capability(radarless, params) is None
  canfd = SimpleNamespace(**{**vars(radarless), "flags": int(cp.flags) | int(HondaFlags.BOSCH_CANFD)})
  assert capability(canfd, params) is None


def _owner(params, cp, galaxy=True, on_device=False):
  return FeatureSettingsOwner(params, lambda _: True, vehicle_fingerprint=lambda: cp.carFingerprint,
                              vehicle_params=lambda: cp, galaxy=lambda: galaxy, on_device=on_device)


def test_rows_and_apply(tmp_path):
  params = Params(str(tmp_path))
  cp = _civic_cp()
  owner = _owner(params, cp)
  feature = HondaXcpDaemonFeature(owner, galaxy=lambda: True)
  # Setup button, the Lock button (shown because the autouse conftest fixture provides the completed-unlock state), then the one
  # combined toggle, then XCP Anchor-Only Mode; no separate Lead Policy row.
  assert len(feature.rows()) == 4
  setup_row, lock_row, row, anchor_row = feature.rows()
  assert setup_row.label == "Set up XCP automatically"
  assert lock_row.label == "Lock XCP (back to stock)"
  assert anchor_row.key == ANCHOR_ONLY_KEY and anchor_row.label == ANCHOR_ONLY_LABEL
  assert anchor_row.value == "On" and anchor_row.default_value == "On" and anchor_row.choices == ("Off", "On") and anchor_row.available
  assert row.key == KEY and row.label == LABEL and row.value == "On" and row.default_value == "On"
  assert row.choices == ("Off", "On") and row.available

  def request(value, **kw):
    base = {
      "key": KEY, "value": value, "expected": None, "dependencies": (), "related_source": None, "display_unit": None,
      "direction": 0, "capability": row.capability, "vehicle_fingerprint": row.vehicle_fingerprint,
    }
    base.update(kw)
    return SimpleNamespace(**base)

  assert feature.apply(request("On"))
  assert params.get_bool(KEY) is True
  assert feature.apply(request("Off", expected=b"1"))
  assert params.get_bool(KEY) is False
  assert anchor_only_enabled(params) is True  # default on: nothing saved yet
  assert feature.apply(request("Off", key=ANCHOR_ONLY_KEY))
  assert anchor_only_enabled(params) is False
  assert feature.apply(request("On", key=ANCHOR_ONLY_KEY, expected=b"0"))
  assert anchor_only_enabled(params) is True
  assert feature.apply(request("Off", key=ANCHOR_ONLY_KEY, expected=b"1"))
  assert anchor_only_enabled(params) is False
  # Wrong capability / fingerprint / key / value are rejected and leave the file alone.
  assert not feature.apply(request("On", expected=b"0", capability=("honda", "x")))
  assert not feature.apply(request("On", expected=b"0", vehicle_fingerprint="OTHER"))
  assert not feature.apply(request("On", expected=b"0", key=DEPRECATED_DAEMON_KEY))
  assert not feature.apply(request("Maybe", expected=b"0"))
  assert params.get_bool(KEY) is False

  # Hidden for a saved vehicle in Galaxy (neither galaxy nor on_device), and on an unsupported car.
  assert HondaXcpDaemonFeature(owner, galaxy=lambda: False).rows() == ()
  toyota = SimpleNamespace(brand="toyota", carFingerprint="TOYOTA_RAV4_TSS2_2023", radarUnavailable=False,
                           notCar=False, passive=False, dashcamOnly=False)
  assert HondaXcpDaemonFeature(_owner(params, toyota), galaxy=lambda: True).rows() == ()


def test_galaxy_integration(tmp_path):
  params = Params(str(tmp_path))
  cp = _civic_cp()
  ctx_src = Mock(sample=lambda: AuthorityContext(True, cp, cp.to_bytes(), editing_saved_vehicle=False))
  gateway = SettingsGateway(params, ctx_src, clock=lambda: 10)
  try:
    for page_name in ("vehicle", "profiles"):
      page = gateway.page(page_name, "sess", b"gen")
      row = next(r for r in page["rows"] if r["label"] == LABEL)
      assert row["value"] == "On" and row["choices"] == ["Off", "On"] and row["available"] is True
    page = gateway.page("vehicle", "sess", b"gen")
    idx = next(i for i, r in enumerate(page["rows"]) if r["label"] == LABEL)
    intent = gateway.preview(page["view"], idx, 1, "sess", b"gen")
    assert intent["proposed"] == "Off"  # default on, so the next step is Off
    assert "Applies on the next drive" in intent["question"]
    assert gateway.confirm(intent["intent"], "sess", b"gen")
    assert params.get_bool(KEY) is False
    for page_name in ("vehicle", "profiles"):
      page = gateway.page(page_name, "sess", b"gen")
      arow = next(r for r in page["rows"] if r["label"] == ANCHOR_ONLY_LABEL)
      assert arow["value"] == "On" and arow["choices"] == ["Off", "On"] and arow["available"] is True  # Anchor-Only defaults on too
    page = gateway.page("vehicle", "sess", b"gen")
    aidx = next(i for i, r in enumerate(page["rows"]) if r["label"] == ANCHOR_ONLY_LABEL)
    aintent = gateway.preview(page["view"], aidx, 1, "sess", b"gen")
    assert aintent["proposed"] == "Off"
    assert "Applies on the next drive" in aintent["question"]
    assert gateway.confirm(aintent["intent"], "sess", b"gen")
    assert anchor_only_enabled(params) is False
  finally:
    gateway.close()
  non_galaxy = _owner(params, cp, galaxy=False)
  assert all(r.key != KEY for r in non_galaxy.snapshot(FeaturePage.VEHICLE, parked=True, system_long=True,
                                                       lateral_context=True, metric=False).rows)


def test_label_and_single_row(tmp_path):
  assert LABEL == "XCP Radar Assist (Bosch-A)"
  params = Params(str(tmp_path))
  cp = _civic_cp()
  snap = _owner(params, cp).snapshot(FeaturePage.VEHICLE, parked=True, system_long=True, lateral_context=True, metric=False)
  keys = [r.key for r in snap.rows]
  assert keys.count(KEY) == 1 and DEPRECATED_DAEMON_KEY not in keys
  assert not any("XCP Radar Reader" in r.label for r in snap.rows)


def test_assist_on_starts_xcpd_and_daemon_param_is_ignored(tmp_path):
  from openpilot.system.manager import process_config
  params = Params(str(tmp_path))
  cp = _civic_cp()
  try:
    process_config._xcpd_latch = None
    assert enabled(params) is False
    params.put_bool(KEY, True, block=True)
    assert enabled(params) is True
    params.put("CarParams", cp.to_bytes(), block=True)
    assert process_config.xcpd_enabled(True, params, cp) is True
    # Assist Off with the deprecated daemon param still "1": xcpd must not start.
    process_config.xcpd_enabled(False, params, cp)
    params.put_bool(KEY, False, block=True)
    params.put_bool(DEPRECATED_DAEMON_KEY, True, block=True)
    assert enabled(params) is False
    assert process_config.xcpd_enabled(True, params, cp) is False
  finally:
    process_config._xcpd_latch = None


def _device_owner(params, car=HondaCAR.HONDA_ACCORD, fw=None):
  cp = HondaInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
  return _owner(params, cp_with_radar_fw(cp, fw), galaxy=False, on_device=True)


def _vehicle_rows(owner):
  return owner.snapshot(FeaturePage.VEHICLE, parked=True, system_long=True, lateral_context=True, metric=False).rows


@pytest.mark.parametrize("car", sorted(VERIFIED_BOSCH_A_CARS))
def test_supported_cars_have_the_toggles_on_the_comma_without_galaxy(tmp_path, car):
  params = Params(str(tmp_path))
  owner = _device_owner(params, car)
  if owner.honda_xcp_radar.capability() is None:  # radarless / CAN FD / radar unavailable: not an XCP car
    assert all(r.key not in (KEY, files.KEY) for r in _vehicle_rows(owner))
    assert capability(owner.vehicle_params(), params) is None
    return
  rows = {r.key: r for r in _vehicle_rows(owner)}
  assert rows[KEY].value == "On" and rows[KEY].choices == ("Off", "On") and rows[KEY].available
  assert ANCHOR_ONLY_KEY in rows and files.KEY not in rows and files.LOCK_KEY not in rows  # unlocked: no setup button
  row = rows[KEY]
  assert owner.apply(FeatureSettingsRequest(KEY, None, "Off", capability=row.capability, vehicle_fingerprint=row.vehicle_fingerprint))
  assert params.get_bool(KEY) is False


def test_saved_vehicle_and_unsupported_car_have_no_rows(tmp_path, monkeypatch):
  monkeypatch.setattr(files, "DIR", tmp_path / "xcp")  # locked: the setup button would show
  params = Params(str(tmp_path / "p"))
  accord = _device_owner(params).vehicle_params()
  assert all(r.key not in (KEY, files.KEY) for r in _vehicle_rows(_owner(params, accord, galaxy=False)))
  radarless = _device_owner(params, HondaCAR.HONDA_CIVIC_2022)
  assert all(r.key not in (KEY, files.KEY) for r in _vehicle_rows(radarless))


@pytest.mark.parametrize("car,fw", [
  (HondaCAR.HONDA_ACCORD, "36802-TVA-A170"),
  (HondaCAR.HONDA_CRV_5G, "36802-TNY-A030"),
  (HondaCAR.HONDA_CRV_5G, "36802-TLA-A060"),
])
def test_setup_button_on_the_comma_while_locked(tmp_path, monkeypatch, car, fw):
  monkeypatch.setattr(files, "DIR", tmp_path / "xcp")
  owner = _device_owner(Params(str(tmp_path / "p")), car=car, fw=fw)
  setup, toggle = (next(r for r in _vehicle_rows(owner) if r.key == k) for k in (files.KEY, KEY))
  assert setup.available and toggle.value == files.LOCKED_VALUE
  state = FeatureSettingsState(rows=(setup,), title="Vehicle")
  assert FeatureInput.target(1900, feature_row_top(state) + FEATURE_ROW_HEIGHT // 2, state) == FeatureUiAction("reset", setup)
  assert feature_reset_question(setup.key, setup) == files.SETUP_QUESTION
  request = FeatureSettingsRequest(setup.key, setup.source, "confirm", confirmation=True, capability=setup.capability,
                                   vehicle_fingerprint=setup.vehicle_fingerprint)
  assert owner.apply(request) and files.pending(files.DIR)
  # A failed run explains itself in the row's text, since the comma has no headline.
  (files.DIR / files.REQUEST_NAME).unlink()
  files.write_result(files.DIR, {"status": "refused", "headline": "refused: ignition is off.", "action": "setup"})
  assert next(r for r in _vehicle_rows(owner) if r.key == files.KEY).reason == "refused: ignition is off."
  # Set up: the button goes away and the toggle works.
  files.write_state(files.DIR, fw=fw, unlocked=True, survey="not_needed")
  rows = {r.key: r for r in _vehicle_rows(owner)}
  assert files.KEY not in rows and rows[KEY].choices == ("Off", "On")
