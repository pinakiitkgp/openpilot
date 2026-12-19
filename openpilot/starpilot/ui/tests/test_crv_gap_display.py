"""The wheel, onroad gap widget and Honda ACC_HUD share an independent CR-V selection."""
from dataclasses import replace
from types import SimpleNamespace as NS
import time
from unittest.mock import Mock

import pytest

from opendbc.can import CANParser
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.honda import hondacan
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.starpilot.longitudinal import crv_follow_distance as gap
from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame
from openpilot.starpilot.ui.onroad_personality import PersonalityWidget
from openpilot.starpilot.ui.presentation import Profile
from openpilot.starpilot.ui.shell import ShellMode
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, RuntimeSnapshotAdapter, vehicle_ui
from openpilot.starpilot.vehicle_preferences import VehicleStartupPreferences


@pytest.fixture
def crv(tmp_path, monkeypatch):
  monkeypatch.setattr(gap, 'DEFAULT_PATH', str(tmp_path / 'gap.json'))
  return CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)


def test_live_selection_and_fallback(crv, tmp_path):
  display = gap.CrvGapDisplay(crv)
  assert display.bars(1) == 2
  selection = gap.CrvFollowDistance(crv)
  display.start()
  try:
    for expected in (1, 3, 2, 1):
      selection.cycle(1)
      deadline = time.monotonic() + 2.
      while display.bars(1) != expected and time.monotonic() < deadline:
        time.sleep(.01)
      assert display.bars(1) == expected
      assert display.bars(2) == expected
      assert gap.CrvGapDisplay(crv).bars(1) == expected
  finally:
    display.close()
  for invalid in ('{', '{"bar":false}', '{"bar":3}', '{"bar":-1}'):
    (tmp_path / 'gap.json').write_text(invalid)
    assert gap.CrvGapDisplay(crv).bars(1) == 2


def publish_control(cp):
  controls = Controls.__new__(Controls)
  controls.CP = cp
  controls.crv_gap_display = gap.CrvGapDisplay(cp)
  controls.sm = Frame()
  controls.sm['selfdriveState'].personality = 'standard'
  for name in ('longitudinalPlan', 'driverMonitoringState', 'driverAssistance'):
    controls.sm[name] = getattr(messaging.new_message(name), name)
    controls.sm.valid[name] = True
    controls.sm.logMonoTime[name] = NOW
  controls.curvature = controls.desired_curvature = controls.lane_centering_applied = 0.
  controls.steer_limited_by_safety = False
  controls.calibrated_pose = controls.last_lane_centering_result = None
  controls.longitudinal_inputs = NS(lead_visible=bool)
  controls.LoC = LongControl(cp)
  controls.vehicle_startup_preferences = VehicleStartupPreferences()
  controls.LaC = NS()
  sent = {}
  controls.pm = NS(send=lambda name, event: sent.update({name: event}))
  lateral = messaging.new_message('controlsState').controlsState.lateralControlState.init(
    'angleState' if str(cp.steerControlType) == 'angle' else cp.lateralTuning.which() + 'State')
  cc = messaging.new_message('carControl').carControl
  cc.enabled = cc.longActive = True
  controls.publish(cc, lateral)
  return sent['carControl'].as_reader().carControl


@pytest.mark.parametrize('bars', (1, 2, 3))
def test_honda_packet_and_both_layouts_match_selection(crv, tmp_path, bars):
  (tmp_path / 'gap.json').write_text(f'{{"bar":{bars - 1}}}')
  control = publish_control(crv)
  dbc = DBC[CAR.HONDA_CRV_5G][Bus.pt]
  packet = hondacan.create_acc_hud(CANPacker(dbc), 1, crv, True, 0., 0., control.hudControl, 60, True, {})
  parser = CANParser(dbc, [('ACC_HUD', 0)], 1)
  parser.update([1, [packet]])
  assert parser.vl['ACC_HUD']['HUD_DISTANCE'] == bars

  ui = vehicle_ui(tmp_path / 'params', carFingerprint=crv.carFingerprint, brand='honda', openpilotLongitudinalControl=True)
  ui.sm.put('carControl', control)
  ui.sm['selfdriveState'].personality = 'standard'
  adapter = RuntimeSnapshotAdapter(ui)
  state = adapter.build(ShellMode.ONROAD, now_ns=NOW).onroad
  assert state.follow_bars == bars and state.personality == 1
  for profile in Profile:
    widget = PersonalityWidget(NS(profile=profile))
    widget.draw = Mock()
    widget.render(replace(state, camera_available=True))
    assert widget.draw.call_args.kwargs['follow_bars'] == bars
  ui.sm.recv_frame['carControl'] = 0
  assert adapter.build(ShellMode.ONROAD, now_ns=NOW + 1).onroad.follow_bars == 0


def test_unavailable_or_unrelated_hud_does_not_override_widget(crv):
  for value in (0, -1, 4, True, None):
    assert gap.hud_bars(crv, NS(hudControl=NS(leadDistanceBars=value))) == 0
  control = NS(hudControl=NS(leadDistanceBars=3))
  other = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  assert gap.hud_bars(other, control) == 0
  crv.openpilotLongitudinalControl = False
  assert gap.hud_bars(crv, control) == 0
