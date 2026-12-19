"""Galaxy global boolean preferences share saved Params and fresh authority."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.starpilot import saved_document
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsChanged, SettingsGateway
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner


@pytest.fixture(params=[
  ("LeadApproachBuffer", "Approaching lead buffer", "Off"),
  ("FasterLeadTakeoff", "Faster Takeoffs", "Off"),
  ("AccelBoost", "Accel Boost", "On"),
  ("ConvergeToSetSpeed", "Add Extra Boost", "On"),
  ("LowSpeedCruiseOnSet", "Low-Speed Cruise Start", "Off"),
  ("ExperimentalEngageAtSetSpeed", "Engage at set speed in Experimental", "Off"),
  ("SetSpeedAssist", "Set Speed Assist", "Off"),
  ("DisengageOnAccelerator", "Disengage on Accelerator Pedal", "Off"),
])
def setup(tmp_path, request):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  assert cp.openpilotLongitudinalControl and cp.pcmCruise
  key, label, default = request.param
  if key == "ExperimentalEngageAtSetSpeed":
    params.put_bool("UseStarPilotLongitudinalPlanner", False, block=True)
  current = SimpleNamespace(parked=True, cp=cp, raw=b"current-honda-cp", key=key, label=label, default=default)
  context = SimpleNamespace(sample=lambda: AuthorityContext(current.parked, current.cp, current.raw))
  return params, current, SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)


def page_row(gateway, label, section=None):
  section = section or "profiles"
  page = gateway.page(section, "session", b"generation")
  index = next(index for index, row in enumerate(page["rows"]) if row["label"] == label)
  return page, index, page["rows"][index]


def test_galaxy_get_select_apply_without_cp_or_profile_health(setup):
  params, current, gateway = setup
  current.cp = None
  current.raw = None
  Path(params.get_param_path("LongitudinalPersonalityProfiles")).write_bytes(b"{invalid")
  Path(params.get_param_path("CustomPersonalities")).write_bytes(b"invalid")
  page, index, row = page_row(gateway, current.label)
  assert row["value"] == current.default and row["defaultValue"] == current.default
  assert row["available"] and row["choices"] == ["Off", "On"]
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert intent["proposed"] == "On"
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"
  page, index, row = page_row(gateway, current.label)
  assert row["value"] == "On"
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="Off")
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"0"
  assert not params.get_bool("OnroadCycleRequested")


@pytest.mark.parametrize("field,value", [("openpilotLongitudinalControl", False), ("passive", True),
                                          ("dashcamOnly", True), ("notCar", True), ("carFingerprint", "")])
def test_galaxy_saved_preference_remains_editable_with_unqualified_cp(setup, field, value):
  params, current, gateway = setup
  setattr(current.cp, field, value)
  page, index, row = page_row(gateway, current.label)
  assert row["available"]
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"


def test_galaxy_intent_rechecks_context_session_and_exact_saved_source(setup):
  params, current, gateway = setup
  path = Path(params.get_param_path(current.key))
  for revocation in ("context", "session", "source"):
    page, index, _ = page_row(gateway, current.label)
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
    if revocation == "context":
      current.raw = b"different-car-source"
      with pytest.raises(SettingsChanged):
        gateway.confirm(intent["intent"], "session", b"generation")
      current.raw = b"current-honda-cp"
    elif revocation == "session":
      with pytest.raises(SettingsChanged):
        gateway.confirm(intent["intent"], "session", b"generation", session_valid=lambda: False)
    else:
      path.write_bytes(b"0")
      assert not gateway.confirm(intent["intent"], "session", b"generation")
      path.unlink()
    assert not path.exists()


def test_saved_global_preference_remains_editable_onroad(setup):
  params, current, gateway = setup
  page, index, _ = page_row(gateway, current.label)
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  current.parked = False
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Path(params.get_param_path(current.key)).read_bytes() == b"1"


def test_native_parameter_changes_are_visible_in_galaxy(setup):
  params, current, gateway = setup
  for desired in (True, False):
    params.put_bool(current.key, desired, block=True)
    _, _, row = page_row(gateway, current.label)
    assert row["value"] == ("On" if desired else "Off")


def test_invalid_saved_preference_is_not_editable(setup):
  params, current, gateway = setup
  path = Path(params.get_param_path(current.key))
  path.write_bytes(b"invalid")
  page, index, row = page_row(gateway, current.label)
  assert not row["available"] and not row["choices"]
  with pytest.raises(SettingsChanged):
    gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert path.read_bytes() == b"invalid"


def test_session_rechecked_after_parameter_lock(setup):
  params, current, gateway = setup
  page, index, _ = page_row(gateway, current.label)
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  authorized = True
  acquire = saved_document.acquire_native_lock

  def revoke(fd):
    nonlocal authorized
    acquire(fd)
    authorized = False

  with patch.object(saved_document, "acquire_native_lock", side_effect=revoke):
    assert not gateway.confirm(intent["intent"], "session", b"generation", session_valid=lambda: authorized)
  assert not Path(params.get_param_path(current.key)).exists()


@pytest.mark.parametrize("galaxy", [False, True])
def test_accelerator_row_is_only_added_to_galaxy(tmp_path, galaxy):
  params = Params(str(tmp_path))
  owner = FeatureSettingsOwner(params, lambda _: True, vehicle_fingerprint=lambda: None, galaxy=lambda: galaxy)
  rows = owner.snapshot("profiles", parked=True, system_long=False, lateral_context=False, metric=False).rows
  assert any(row.key == "DisengageOnAccelerator" for row in rows) == galaxy


def test_galaxy_boost_slider_round_trip_and_planner_preference(tmp_path):
  from openpilot.starpilot.longitudinal.encouragement import BOOST_KEYS, BOOST_STRENGTH_KEYS, NudgePreferences

  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  context = SimpleNamespace(sample=lambda: AuthorityContext(True, cp, b"current-honda-cp"))
  gateway = SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)
  viewer = NudgePreferences(params)
  assert not viewer.sample(1_000_000_000)
  assert viewer.boost_scales == {"relaxed": 1., "standard": 1., "aggressive": 1., "traffic": 2.}
  assert viewer.boost_strengths == {"relaxed": None, "standard": None, "aggressive": None}
  params.put(BOOST_KEYS["standard"], 150., block=True)
  _, _, legacy = page_row(gateway, "End to End Boost Strength", "standard")
  assert float(legacy["value"]) == 75.0
  params.remove(BOOST_KEYS["standard"])
  for name, default, chosen in (("relaxed", 0, 100), ("standard", 50, 100), ("aggressive", 100, 100), ("traffic", 200, 100)):
    page, index, row = page_row(gateway, "End to End Boost Strength", name)
    assert (float(row["value"]), float(row["defaultValue"]), row["minimum"], row["maximum"], row["step"], row["unit"]) == (default, default, 0, 200, 5, "%")
    assert row["available"] and row["level"] == "advanced"
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=str(chosen))
    assert gateway.confirm(intent["intent"], "session", b"generation")
    assert params.get(BOOST_STRENGTH_KEYS.get(name, BOOST_KEYS[name])) == chosen
  _, _, nudge = page_row(gateway, "Add Extra Boost")
  assert nudge["level"] == "simple" and nudge["value"] == nudge["defaultValue"] == "On"
  assert not viewer.sample(2_000_000_000)
  assert viewer.boost_strengths == {"relaxed": 1., "standard": 1., "aggressive": 1.}
  assert viewer.boost_scales == {"relaxed": 2., "standard": 1.5, "aggressive": 1., "traffic": 1.}
  for name, default in (("relaxed", 0), ("standard", 50), ("aggressive", 100)):
    params.put(BOOST_STRENGTH_KEYS[name], float(default), block=True)
  assert not viewer.sample(3_000_000_000)
  assert viewer.boost_strengths == {"relaxed": 0., "standard": .5, "aggressive": 1.}
  assert viewer.boost_scales == {"relaxed": 1., "standard": 1., "aggressive": 1., "traffic": 1.}
  Path(params.get_param_path(BOOST_STRENGTH_KEYS["relaxed"])).write_bytes(b"201")
  assert not viewer.sample(4_000_000_000)
  assert viewer.boost_strengths["relaxed"] == viewer.boost_scales["relaxed"] == 0.


def test_longitudinal_toggles_follow_planner_and_set_speed_assist(tmp_path):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  context = SimpleNamespace(sample=lambda: AuthorityContext(True, cp, b"crv-cp"))
  gateway = SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)

  def rows():
    return {row["id"]: row for row in gateway.page("profiles", "session", b"generation")["rows"]}

  def change(label, value):
    page, index, _ = page_row(gateway, label)
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=value)
    assert gateway.confirm(intent["intent"], "session", b"generation")

  params.put_bool("ForceStops", False, block=True)
  params.put_bool("AccelBoost", True, block=True)
  params.put_bool("ConvergeToSetSpeed", True, block=True)
  page, index, _ = page_row(gateway, "Accel Boost")
  stale = gateway.preview(page["view"], index, 0, "session", b"generation", value="Off")
  change("Set Speed Assist", "On")
  assert not gateway.confirm(stale["intent"], "session", b"generation")
  nudge = rows()["ConvergeToSetSpeed"]
  assert nudge["value"] == "Off" and not nudge["available"] and not nudge["resetAvailable"]
  assert "while Set Speed Assist is on" in nudge["reason"]
  assert not params.get_bool("ConvergeToSetSpeed")
  assert not page_row(gateway, "End to End Boost Strength", "standard")[2]["available"]
  assert not page_row(gateway, "End to End Boost Strength", "traffic")[2]["available"]

  change("Set Speed Assist", "Off")
  assert rows()["AccelBoost"]["available"] and rows()["AccelBoost"]["value"] == "Off"
  assert rows()["LeadApproachBuffer"]["available"]
  assert not rows()["ExperimentalEngageAtSetSpeed"]["available"]
  assert not rows()["ForceStopDistanceOffset"]["available"]
  assert not rows()["DownhillSpeedSurplus"]["available"]

  change("Use StarPilot Longitudinal Planner", "Off")
  stock = rows()
  for key in ("ForceStops", "ForceStopDistanceOffset", "LeadApproachBuffer", "FasterLeadTakeoff",
              "ConvergeToSetSpeed", "profile:global_acceleration", "profile:global_braking",
              "profile:stopped_gap", "CustomPersonalities"):
    assert not stock[key]["available"], key
    assert "Requires the StarPilot longitudinal planner" in stock[key]["reason"], key
  assert stock["AccelBoost"]["available"] and stock["SetSpeedAssist"]["available"]
  assert stock["ExperimentalEngageAtSetSpeed"]["available"]
  assert not stock["ExperimentalEngageSpeedMph"]["available"]
  change("Engage at set speed in Experimental", "On")
  assert rows()["ExperimentalEngageSpeedMph"]["available"]
  assert not page_row(gateway, "End to End Boost Strength", "standard")[2]["available"]
  assert not page_row(gateway, "Gentle Curve Slowdown", "curve")[2]["available"]
  change("Use StarPilot Longitudinal Planner", "On")
  assert rows()["ExperimentalEngageAtSetSpeed"]["value"] == "Off"
  assert params.get_bool("ExperimentalEngageAtSetSpeed")
  assert rows()["LeadApproachBuffer"]["available"]


@pytest.mark.parametrize("starpilot", [False, True], ids=["stock", "starpilot"])
def test_accel_boost_is_locked_while_set_speed_assist_is_on(tmp_path, starpilot):
  params = Params(str(tmp_path))
  params.put_bool("UseStarPilotLongitudinalPlanner", starpilot, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  context = SimpleNamespace(sample=lambda: AuthorityContext(True, cp, b"crv-cp"))
  gateway = SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)

  def change(label, value):
    page, index, row = page_row(gateway, label)
    assert row["available"] and row["value"] != value
    intent = gateway.preview(page["view"], index, 0, "session", b"generation", value=value)
    assert gateway.confirm(intent["intent"], "session", b"generation")

  def check(*, boost, assist):
    for label, key, enabled in (("Accel Boost", "AccelBoost", boost), ("Set Speed Assist", "SetSpeedAssist", assist)):
      row = page_row(gateway, label)[2]
      assert row["available"] is (key != "AccelBoost" or not assist)
      assert row["value"] == ("On" if enabled else "Off")
      assert params.get_bool(key) is enabled

  # The missing Accel Boost setting defaults to On and still must be saved Off.
  change("Set Speed Assist", "On")
  check(boost=False, assist=True)
  assert Path(params.get_param_path("AccelBoost")).read_bytes() == b"0"
  page, index, row = page_row(gateway, "Accel Boost")
  assert "while Set Speed Assist is on" in row["reason"]
  with pytest.raises(SettingsChanged):
    gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  change("Set Speed Assist", "Off")
  change("Accel Boost", "On")
  check(boost=True, assist=False)
  change("Accel Boost", "Off")
  check(boost=False, assist=False)
  change("Accel Boost", "On")
  change("Set Speed Assist", "On")
  check(boost=False, assist=True)
  change("Set Speed Assist", "Off")
  check(boost=False, assist=False)

  # Older installs could have saved Accel Boost On behind active Set Speed Assist.
  params.put_bool("AccelBoost", True, block=True)
  params.put_bool("SetSpeedAssist", True, block=True)
  stale_boost = page_row(gateway, "Accel Boost")[2]
  assert stale_boost["value"] == "Off" and not stale_boost["available"]
  change("Set Speed Assist", "Off")
  check(boost=False, assist=False)


@pytest.mark.parametrize("starpilot", [False, True], ids=["stock", "starpilot"])
def test_crv_stop_go_is_opt_in_and_requires_ssa(tmp_path, starpilot):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  context = SimpleNamespace(sample=lambda: AuthorityContext(True, cp, b"crv-cp"))
  gateway = SettingsGateway(params, Mock(wraps=context), clock=lambda: 10.0)
  params.put_bool("UseStarPilotLongitudinalPlanner", starpilot, block=True)
  label = "CR-V Personalized Stop & Go"
  assert params.get_default_value("CrvPersonalizedStopGo") is False
  assert not page_row(gateway, label)[2]["available"]
  params.put_bool("SetSpeedAssist", True, block=True)
  page, index, row = page_row(gateway, label)
  assert row["available"] and row["value"] == row["defaultValue"] == "Off"
  intent = gateway.preview(page["view"], index, 0, "session", b"generation", value="On")
  assert gateway.confirm(intent["intent"], "session", b"generation")
  assert Params(str(tmp_path)).get_bool("CrvPersonalizedStopGo")
  assert params.get_bool("SetSpeedAssist")
  params.put_bool("SetSpeedAssist", False, block=True)
  assert not page_row(gateway, label)[2]["available"]
  params.put_bool("SetSpeedAssist", True, block=True)
  assert page_row(gateway, label)[2]["value"] == "On"
