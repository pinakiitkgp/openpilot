"""Planner tests in this directory build LongitudinalPlanner without a params store. Its Set Speed Assist controller then reads the
device's real SetSpeedAssist setting, so a device with Set Speed Assist saved on silently turned every Add Extra Boost / Encouragement
expectation off (Set Speed Assist wins). Default that read to a store with nothing saved; a test that passes its own params is unaffected."""
import pytest

from openpilot.starpilot.longitudinal.set_speed_assist import controller


class _NothingSaved:
  def get_bool(self, key):
    return False


@pytest.fixture(autouse=True)
def _no_saved_set_speed_assist(monkeypatch):
  monkeypatch.setattr(controller, 'Params', _NothingSaved)


class _NothingSavedFollow:
  def get_param_path(self, key):
    return '/nonexistent/' + key


@pytest.fixture(autouse=True)
def _no_saved_follow_gate(monkeypatch):
  """Same for Follow Distance From Planner (StockFollowMpcWins): a planner built without a params store reads nothing saved, not the device's."""
  from openpilot.starpilot.longitudinal import follow_gate
  monkeypatch.setattr(follow_gate, '_default_params', _NothingSavedFollow)
