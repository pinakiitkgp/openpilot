"""Galaxy's vehicle page shows ICBM only on a stock-ACC Honda Bosch and writes the same bytes as the device row."""
from dataclasses import replace
from types import SimpleNamespace

from openpilot.starpilot.galaxy.setting_descriptions import description
from openpilot.starpilot.galaxy.settings import AuthorityContext, _qualified, _question
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, row_change


class Params:
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    return str(self.path / key)


def honda(**over):
  from opendbc.car.honda.values import HondaFlags
  base = {'brand': 'honda', 'flags': int(HondaFlags.BOSCH), 'pcmCruise': True, 'openpilotLongitudinalControl': False,
          'carFingerprint': 'CIVIC_BOSCH'}
  return SimpleNamespace(**{**base, **over})


def owner(cp, params):
  # Same authority callback the Galaxy gateway builds: the real _qualified, not a blanket True.
  return FeatureSettingsOwner(params, lambda group: _qualified(AuthorityContext(False, cp, None), group),
                              vehicle_fingerprint=lambda: cp.carFingerprint, vehicle_params=lambda: cp)


def change(row):
  request = row_change(row)
  assert request is not None
  return request


def icbm_rows(o):
  state = o.snapshot(FeaturePage.VEHICLE, parked=False, system_long=False, lateral_context=False, metric=False)
  return [row for row in state.rows if row.key == 'ICBM']


def test_eligible_honda_has_a_writable_icbm_row_that_writes_the_device_bytes(tmp_path):
  params = Params(tmp_path)
  o = owner(honda(), params)
  row, = icbm_rows(o)
  assert row.available and row.value == 'Off'
  assert 'next time you start the car' in row.reason
  assert o.apply(replace(change(row), confirmation=True))
  assert (tmp_path / 'ICBM').read_bytes() == b'1'
  row, = icbm_rows(o)
  assert row.value == 'On'
  assert o.apply(replace(change(row), confirmation=True))
  assert (tmp_path / 'ICBM').read_bytes() == b'0'


def test_row_is_hidden_when_openpilot_longitudinal_is_on_or_the_car_is_not_a_honda_bosch(tmp_path):
  assert icbm_rows(owner(honda(openpilotLongitudinalControl=True), Params(tmp_path))) == []
  assert icbm_rows(owner(honda(brand='toyota'), Params(tmp_path))) == []
  assert icbm_rows(owner(honda(pcmCruise=False), Params(tmp_path))) == []


def test_confirmation_and_description_say_it_applies_at_the_next_start(tmp_path):
  row, = icbm_rows(owner(honda(), Params(tmp_path)))
  question = _question(row, change(row))
  assert 'ICBM' in question and 'next time you start the car' in question
  assert 'next time you start the car' in description(row)
