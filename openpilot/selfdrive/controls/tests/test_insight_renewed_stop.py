import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda import bosch_gas_alpha
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls


@pytest.mark.parametrize('radar', [False, True])
@pytest.mark.parametrize('car,launch,expected', [
  (CAR.HONDA_INSIGHT, .4, 'stopping'),
  (CAR.HONDA_INSIGHT, -.4, 'pid'),
  (CAR.HONDA_CIVIC_BOSCH, .4, 'pid'),
])
def test_first_renewed_stop_publishes_current_state(car, launch, expected, radar, monkeypatch, tmp_path):
  monkeypatch.setenv('SIMULATION', '1')
  monkeypatch.setenv(bosch_gas_alpha.PATH_ENV, str(tmp_path / 'alpha.json'))
  with OpenpilotPrefix():
    cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
    cp.radarUnavailable = not radar
    params = Params()
    params.put('CarParams', cp.to_bytes(), block=True)
    params.put_bool('FasterLeadTakeoff', False, block=True)
    controls = Controls()
    assert controls.pitch_offset_learner.wheel_travel == (car == CAR.HONDA_INSIGHT)
    assert not controls.longitudinal_inputs.publish_state

    controls.CI.update([])

    def tick(t, target, stop):
      state = messaging.new_message('carState', valid=True)
      state.carState.vEgo = .6
      state.carState.canValid = True
      state.carState.gearShifter = 'drive'
      drive = messaging.new_message('selfdriveState', valid=True)
      drive.selfdriveState.enabled = drive.selfdriveState.active = True
      plan = messaging.new_message('longitudinalPlan', valid=True)
      plan.longitudinalPlan.aTarget = target
      plan.longitudinalPlan.shouldStop = stop
      controls.sm.update_msgs(t, [messaging.log_from_bytes(msg.to_bytes()) for msg in (state, drive, plan)])
      command, _ = controls.state_control()
      assert command.longActive
      controls.CI.CS.out = state.carState.as_reader()
      output, frames = controls.CI.apply(command.as_reader(), int(t * 1e9))
      return command.actuators, output, frames

    # Align the first renewed stop with a 50 Hz ACC_CONTROL send.
    first, _, _ = tick(1., launch, False)
    assert first.accel * launch > 0.
    tick(1.01, launch, False)
    renewed, output, frames = tick(1.02, -.3, True)
    assert renewed.longControlState == expected
    assert renewed.accel <= 0.
    if car == CAR.HONDA_INSIGHT and launch > 0.:
      gas, = [int.from_bytes(data[:2], 'big', signed=True) for address, data, _ in frames if address == 0x1DF]
      assert output.accel <= 0.
      assert gas == -30000
    following, _, _ = tick(1.03, -.3, True)
    assert following.longControlState == 'stopping'
