"""Galaxy Driving Personality setting shares saved LongitudinalPersonality Params."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsGateway
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner


def _gateway(tmp_path, cp=None, raw=None):
  params = Params(str(tmp_path))
  current = SimpleNamespace(parked=True, cp=cp, raw=raw)
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)


def _personality_row(gateway):
  page = gateway.page("profiles", "session", b"generation")
  index = next(i for i, row in enumerate(page["rows"]) if row["label"] == "Driving Personality")
  return page, index, page["rows"][index]


def test_galaxy_personality_appears_and_saves_without_cp(tmp_path):
  params, _, gateway = _gateway(tmp_path)
  page, index, row = _personality_row(gateway)
  assert index == 0
  assert row["value"] == "Standard" and row["defaultValue"] == "Standard"
  assert row["available"] and row["choices"] == ["Aggressive", "Standard", "Relaxed"]

  for choice, expected_bytes in (("Aggressive", b"0"), ("Relaxed", b"2"), ("Standard", b"1")):
    page, index, _ = _personality_row(gateway)
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=choice)
    assert intent["proposed"] == choice
    assert gateway.confirm(intent["intent"], "session", b"generation")
    assert Path(params.get_param_path("LongitudinalPersonality")).read_bytes() == expected_bytes
    assert _personality_row(gateway)[2]["value"] == choice

  assert not params.get_bool("OnroadCycleRequested")


def test_galaxy_personality_blocked_under_safe_mode(tmp_path):
  params, _, gateway = _gateway(tmp_path)
  params.put_bool("SafeMode", True, block=True)
  page, index, row = _personality_row(gateway)
  assert not row["available"]


def test_non_galaxy_owner_keeps_profiles_without_personality(tmp_path):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  owner = FeatureSettingsOwner(params, lambda _group: True, vehicle_fingerprint=lambda: cp.carFingerprint,
                               vehicle_params=lambda: cp, galaxy=lambda: False)
  state = owner.snapshot("profiles", parked=True, system_long=True, lateral_context=True, metric=False)
  assert all(row.key != "LongitudinalPersonality" for row in state.rows)
