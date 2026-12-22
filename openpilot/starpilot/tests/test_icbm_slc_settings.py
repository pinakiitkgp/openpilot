"""ICBM on a stock-ACC Honda: SLC and vision speed-limit settings are configurable and the runtime gives control."""

from pathlib import Path
from tempfile import TemporaryDirectory

from openpilot.starpilot.car.honda.icbm_planner import icbm_planner_active, planner_cp
from openpilot.starpilot.feature_runtime import slc_runtime_settings, vision_control_enabled
from openpilot.starpilot.galaxy.settings import AuthorityContext, _qualified
from openpilot.starpilot.tests.test_feature_runtime import Files, stock_cp


class IcbmParams(Files):
  def __init__(self, root: Path, icbm: bool):
    super().__init__(root)
    self.icbm = icbm

  def get_bool(self, key):
    assert key == 'ICBM'
    return self.icbm


def _ctx(cp):
  return AuthorityContext(True, cp, b'raw')


def test_galaxy_slc_group_follows_icbm():
  with TemporaryDirectory() as t:
    cp = stock_cp()
    on, off = IcbmParams(Path(t), True), IcbmParams(Path(t), False)
    assert icbm_planner_active(cp, on)
    assert _qualified(_ctx(cp), 'slc', params=on)
    assert not _qualified(_ctx(cp), 'slc', params=off)


def test_icbm_unlocks_cem_and_curve_only():
  with TemporaryDirectory() as t:
    cp = stock_cp()
    on, off = IcbmParams(Path(t), True), IcbmParams(Path(t), False)
    for group in ('conditional', 'conditional_wheel', 'curve'):
      assert _qualified(_ctx(cp), group, params=on), group
      assert not _qualified(_ctx(cp), group, params=off), group
    # saved profile documents / traffic / cruise steps (group "long") and long_output stay closed
    for group in ('long', 'long_output'):
      assert not _qualified(_ctx(cp), group, params=on), group


def test_icbm_guards_still_apply():
  with TemporaryDirectory() as t:
    on = IcbmParams(Path(t), True)
    cp = stock_cp()
    cp.dashcamOnly = True
    assert not _qualified(_ctx(cp), 'slc', params=on)


def test_runtime_gives_control_with_planner_cp_under_icbm_and_vision_selected():
  with TemporaryDirectory() as t:
    root = Path(t)
    params = IcbmParams(root, True)
    (root / 'SpeedLimitController').write_bytes(b'1')
    (root / 'SLCPriority1').write_bytes(b'Dashboard')
    (root / 'SLCPriority2').write_bytes(b'Vision')
    real = stock_cp().as_reader()
    planner = planner_cp(real)
    # The real CP (olc False) stays display-only; plannerd and card hand the ICBM planner CP to these gates.
    assert not slc_runtime_settings(params, real, {}).enabled
    assert not vision_control_enabled(params, real)
    settings = slc_runtime_settings(params, planner, {})
    assert settings.enabled and not settings.acceptance.display_only
    assert vision_control_enabled(params, planner)


def test_conditional_and_curve_runtime_gates_pass_with_planner_cp_only():
  from openpilot.starpilot.feature_runtime import enabled
  with TemporaryDirectory() as t:
    root = Path(t)
    params = IcbmParams(root, True)
    (root / 'CurveSpeedController').write_bytes(b'1')
    real = stock_cp().as_reader()
    planner = planner_cp(real)
    for feature in ('conditional', 'curve'):
      assert not enabled(params, real, feature, {}), feature
      assert enabled(params, planner, feature, {}), feature


# key or group -> unlocked under ICBM (reason). Kept-locked reasons are file:line facts from the trace.
ICBM_TABLE = {
  'slc': True, 'conditional': True, 'conditional_wheel': True, 'curve': True,
  'long_plan': True,   # planner choice, ForceStops, personality/jerk/follow, boosts, lead approach/takeoff, SSA, coast downhills, cruise-button steps
  'long': False,       # profile documents, traffic: need an op-long vehicle capability
  'long_output': False,  # actuator output ICBM never sends
}


def test_icbm_table_groups_and_off_is_all_locked():
  with TemporaryDirectory() as t:
    cp = stock_cp()
    on, off = IcbmParams(Path(t), True), IcbmParams(Path(t), False)
    for group, unlocked in ICBM_TABLE.items():
      assert _qualified(_ctx(cp), group, params=on) is unlocked, group
      assert not _qualified(_ctx(cp), group, params=off), group


def test_icbm_table_keys_alpha_lock():
  from openpilot.starpilot.galaxy.settings import _alpha_long_rows, icbm_open_long_keys
  from openpilot.starpilot.ui.feature_settings_state import FeatureRow
  from openpilot.starpilot.ui.icbm_notes import icbm_note
  open_keys = icbm_open_long_keys()
  unlocked = {'UseStarPilotLongitudinalPlanner', 'ForceStops', 'ForceStopDistanceOffset', 'LeadApproachBuffer', 'FasterLeadTakeoff',
              'ConvergeToSetSpeed', 'SetSpeedAssist', 'CoastDownhills', 'DownhillSpeedSurplus', 'AggressiveFollow', 'StandardJerkDanger',
              'RelaxedFollowHigh', 'AggressivePersonalityBoostStrength', 'CustomCruise', 'CustomCruiseLong'}
  kept_locked = {'ExperimentalEngageAtSetSpeed', 'ExperimentalEngageSpeedMph', 'LowSpeedCruiseOnSet', 'profile:global_acceleration',
                 'CustomPersonalities', 'TrafficPersonalityBoostStrength', 'longdev:delay'}
  assert unlocked <= open_keys, unlocked - open_keys
  assert not (kept_locked & open_keys)
  rows = tuple(FeatureRow(k, k, 'On', b'1', ('Off', 'On'), available=True) for k in sorted(unlocked | kept_locked))
  with TemporaryDirectory():
    cp = stock_cp()
    for icbm in (True, False):
      _, locked, _ = _alpha_long_rows('profiles', cp, rows, slc_available=False, icbm=icbm)
      if icbm:
        assert not (locked & unlocked), locked & unlocked
        assert kept_locked <= locked, kept_locked - locked
      else:
        assert unlocked <= locked
  for key in unlocked:
    assert icbm_note(key).startswith('With ICBM:'), key
  assert 'StarPilot planner only' not in icbm_note('ForceStops') and '25 mph' in icbm_note('ForceStops')


def test_icbm_cruise_step_capability_and_authority_group():
  """CustomCruise / CustomCruiseLong: the row capability needs ICBM on a stock-ACC Honda; the authority group is long_plan.
  (The full row snapshot needs the compiled Params library, which this host lacks.)"""
  from openpilot.starpilot.ui.cruise_steps_feature import _software_group
  from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
  with TemporaryDirectory() as t:
    cp = stock_cp()
    def owner(icbm):
      return FeatureSettingsOwner(IcbmParams(Path(t), icbm), lambda group: True, vehicle_fingerprint=lambda: str(cp.carFingerprint),
                                  vehicle_params=lambda: cp, show_cruise_intervals=True)
    assert owner(False)._cruise_capability() is None
    assert owner(True)._cruise_capability() is not None
    assert _software_group(owner(False)) == 'long' and _software_group(owner(True)) == 'long_plan'
