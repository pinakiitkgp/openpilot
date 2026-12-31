"""Honda AnglePTM startup and live settings using an isolated params directory."""
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import pytest

from opendbc.car import structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.meps.modified_eps import ModifiedEpsSettings
from opendbc.car.honda.meps.protocol import V3_DRIVE, V3_STANDBY
from opendbc.car.honda.tests import test_angleptm as angleptm
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from openpilot.common.params import Params
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.ui.sunnypilot.honda_angle import MODE_KEY, OPTIONS, can_edit_angle
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params, refresh_honda_angle_settings


@pytest.fixture
def params(tmp_path):
  return Params(str(tmp_path))


def test_default_on_and_explicit_off(params):
  def startup(settings, recognized=True):
    ci = angleptm.interface(enabled=False) if recognized else angleptm.interface(None)
    setup_interfaces(CarInterface, ci.CP, ci.CP_SP, settings)
    return ci.CP.steerControlType

  assert params.get(MODE_KEY) is None
  assert params.get_default_value(MODE_KEY) is True
  assert startup([]) == 'angle'
  assert startup(initialize_params(params)) == 'angle'
  assert startup(initialize_params(params), recognized=False) == 'torque'
  params.put_bool(MODE_KEY, False, block=True)
  assert startup(initialize_params(params)) == 'torque'


def test_refresh_without_restarting_controller(params):
  ci = angleptm.interface()
  sender = ci.CC.angle_sender
  card = SimpleNamespace(CI=ci, params=params, v_cruise_helper=Mock())

  def tick():
    event = Mock()
    event.is_set.side_effect = [False, True]
    with patch("openpilot.selfdrive.car.card.time.sleep"):
      Car.params_thread(card, event)
    assert ci.CC.angle_sender is sender
    assert ci.CP.steerControlType == 'angle'

  tick()
  assert ci.CC.angle_settings == ModifiedEpsSettings(1, 170)
  params.put_bool(MODE_KEY, False, block=True)
  params.put("HondaMinSteerSpeed", 8, block=True)
  params.put("HondaEpsAngleRateLimit", 20, block=True)
  tick()
  snapshot = ci.CC.angle_settings
  assert snapshot == ModifiedEpsSettings(8, 20)
  tick()
  assert ci.CC.angle_settings is snapshot
  params.put("HondaMinSteerSpeed", -1, block=True)
  params.remove("HondaEpsAngleRateLimit")
  tick()
  assert ci.CC.angle_settings is snapshot
  for speed, rate, expected in [(99, 250, (45, 170)), (0, 0, (0, 0))]:
    params.put("HondaMinSteerSpeed", speed, block=True)
    params.put("HondaEpsAngleRateLimit", rate, block=True)
    tick()
    assert ci.CC.angle_settings == ModifiedEpsSettings(*expected)
  assert snapshot == ModifiedEpsSettings(8, 20)


def test_live_limits_on_simulated_0x16_frames(params):
  sim = angleptm.TestAnglePTM()
  sim.setUp()

  def run(speed, rate, marker):
    params.put("HondaMinSteerSpeed", speed, block=True)
    params.put("HondaEpsAngleRateLimit", rate, block=True)
    refresh_honda_angle_settings(sim.ci, params)
    for _ in range(25):
      sim.frame(kph=0.)
      sim.safety.set_controls_allowed(True)
      msg = sim.command(target=90.)
      assert msg[1][2] == marker
      assert sim.safety.safety_tx_hook(angleptm.packet(*msg))
    return sim.ci.CC.angle_sender.apply_rate

  assert run(1, 170, V3_STANDBY) == 0.
  assert 0. < run(0, 10, V3_DRIVE) <= 10.
  assert 10. < run(0, 120, V3_DRIVE) <= 120.
  assert run(1, 120, V3_STANDBY) == 0.


def test_torque_and_read_errors():
  params = Mock()
  refresh_honda_angle_settings(angleptm.interface(enabled=False), params)
  params.get.assert_not_called()
  ci = angleptm.interface()
  ci.CC.angle_settings = ModifiedEpsSettings(5, 40)
  params.get.side_effect = [1, OSError()]
  refresh_honda_angle_settings(ci, params)
  assert ci.CC.angle_settings == ModifiedEpsSettings(5, 40)


def test_live_settings_require_park_and_disengagement():
  cs = structs.CarState(canValid=True, standstill=True, gearShifter='park')
  state = Mock(CP=angleptm.interface().CP, engaged=False)
  state.sm = MagicMock()
  state.sm.__getitem__.return_value = cs
  state.sm.all_checks.return_value = True
  state.received_since_started.return_value = True
  state.is_offroad.return_value = False
  assert not can_edit_angle(state)
  assert [can_edit_angle(state, dynamic=o.dynamic) for o in OPTIONS] == [True, True, False]
  for field, value in (("standstill", False), ("gearShifter", 'drive'), ("canValid", False), ("canTimeout", True)):
    original = getattr(cs, field)
    setattr(cs, field, value)
    assert not can_edit_angle(state, dynamic=True)
    setattr(cs, field, original)
  state.engaged = True
  assert not can_edit_angle(state, dynamic=True)
  state.engaged = False
  state.sm.all_checks.return_value = False
  assert not can_edit_angle(state, dynamic=True)
  state.sm.all_checks.return_value = True
  state.received_since_started.return_value = False
  assert not can_edit_angle(state, dynamic=True)
  state.is_offroad.return_value = True
  assert can_edit_angle(state)
