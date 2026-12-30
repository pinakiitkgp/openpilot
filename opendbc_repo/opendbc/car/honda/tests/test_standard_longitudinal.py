"""Synthetic CR-V ACC_CONTROL traces from nrdr/opendbc fe5e316, without vehicle I/O."""
import math

import pytest

from opendbc.car import structs
from opendbc.car.honda import pbm_long
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_angleptm import interface, packet


def standard():
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": 1, "PbmRadar": True})
  assert ci.CP.radarUnavailable
  ci = CarInterface(ci.CP, ci.CP_SP)
  ci.update([])
  return ci


# Each row runs for two seconds at 100 Hz. Reference payloads are the last
# 0x1df packet in each row, including the Honda counter and checksum.
SCENARIOS = (
  # accel, speed, pitch, nominal, saved calibration, online calibration
  (.5, 4., 0., '019ca0065000003d', '01f0a00650000033', '01a4a00650000034'),
  (1.2, 13.4, .02, '0484a00f1000003e', '0530a00f10000036', '04e2a00f1000003a'),
  (0., 31.3, 0., '00d6a0001000003a', '0105a00010000037', '00fda00010000031'),
  (-.25, 40.2, 0., '0099a0fcf0000032', '00b7a0fcf0000032', '00c7a0fcf0000031'),
  (-1.1, 11., -.02, '8ad0a0f254000071', '8ad0a0f254000071', '8ad0a0f254000071'),
  (2., 25., .03, '0640a01910000039', '0640a01910000039', '0640a01910000039'),
  (-.1, 33., .02, '013da0fed0000033', '0177a0fed0000035', '01d9a0fed000003d'),
  (0., 0., 0., '8ad0a0001000003e', '0024a00010000037', '8ad0a0001000003e'),
  (.01, 2., .005, '0035a00030000033', '005fa00030000037', '0074a00030000030'),
  (1.1, 14., .01, '03eaa00dd0000039', '0483a00dd0000035', '0626a00dd0000036'),
  (-.1, 1., 0., '8ad0a0fed400007d', '8ad0a0fed400007d', '8ad0a0fed400007d'),
  (-.7, 0., 0., '8ad0a0fc4c000070', '8ad0a0fc4c000070', '8ad0a0fc4c000070'),
)


@pytest.mark.parametrize("column", range(3), ids=['nominal', 'saved', 'learning'])
def test_reference_frames(column):
  ci = standard()
  ctrl = ci.CC.pbm_controller
  if column == 1:
    ctrl.load_calibration(dict(ctrl.calibration(), gas=1.12, wind=.94, alpha=.04))
  ctrl.learning = column == 2
  cc = structs.CarControl(enabled=True, longActive=True)
  for i, (accel, speed, pitch, *expected) in enumerate(SCENARIOS):
    ci.CS.out.vEgo = speed
    ci.CS.out.aEgo = accel - .15
    cc.orientationNED = [0., pitch, 0.]
    cc.actuators.accel = accel
    cc.actuators.longControlState = 'stopping' if i == len(SCENARIOS) - 1 else 'pid'
    for frame in range(200):
      _, packets = ci.apply(cc.as_reader(), structs.CarControlSP(), (200 * i + frame) * 10_000_000)
      commands = [data for addr, data, _ in packets if addr == 0x1df]
      assert len(commands) == int(frame % 2 == 0)
      if frame == 198:
        assert commands[0].hex() == expected[column]
  if ctrl.learning:
    assert ctrl.learner.raw_gasfactor == pytest.approx(1.59933)
    assert ctrl.learner.raw_windfactor == pytest.approx(1.09294310)
    assert ctrl.learner.gasalpha == pytest.approx(0.0295)


@pytest.mark.parametrize("bad", [
  {"gas": math.nan}, {"wind": math.inf}, {"alpha": -1}, {"wind": 0.59}, {"gas": 1.61}, {"wind": True},
  {"gas": "1.0"}, {"fingerprint": "HONDA_CIVIC_BOSCH"}, {"version": 1}, {"alpha": None},
])
def test_calibration_rejected_as_a_unit(bad):
  ctrl = standard().CC.pbm_controller
  default = ctrl.calibration()
  record = dict(default, gas=1.2, wind=.88, alpha=.05)
  ctrl.load_calibration({**record, **bad})
  assert ctrl.calibration() == default


def test_stop_and_disengagement_reset_gas_ramp():
  ci = standard()
  ctrl = ci.CC.pbm_controller
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.actuators.longControlState = 'pid'
  ci.CS.out.vEgo = 13.4
  for _ in range(25):
    _, gas, _, _ = ctrl.update(cc, ci.CS, 1.)
  assert gas > 100.
  cc.actuators.longControlState = 'stopping'
  accel, gas, _, _ = ctrl.update(cc, ci.CS, -.2)
  assert accel <= 0 and gas == 0
  cc.actuators.longControlState = 'pid'
  assert ctrl.update(cc, ci.CS, 1.)[1] == 60.
  assert ctrl.update(cc, ci.CS, 1.)[1] == 120.
  cc.longActive = False
  assert ctrl.update(cc, ci.CS, 1.)[:3] == (0., 0., 0.)
  cc.longActive = True
  assert ctrl.update(cc, ci.CS, 1.)[1] == 60.


def test_angleptm_safety_accepts_compensated_commands_only_while_authorized():
  from opendbc.safety.tests.libsafety import libsafety_py

  ci = standard()
  cfg = ci.CP.safetyConfigs[-1]
  safety = libsafety_py.libsafety
  safety.init_tests()
  assert cfg.safetyParam == 0x3003
  assert safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
  ci.CS.out.vEgo = 22.4
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.actuators.longControlState = "pid"
  for i, accel in enumerate((2., 0., -.03, -1., -3.5)):
    cc.actuators.accel = accel
    _, packets = ci.apply(cc.as_reader(), structs.CarControlSP(), i * 20_000_000)
    msg, = [m for m in packets if m[0] == 0x1df]
    safety.set_controls_allowed(True)
    assert safety.safety_tx_hook(packet(*msg))
    safety.set_controls_allowed(False)
    assert not safety.safety_tx_hook(packet(*msg))
    ci.apply(cc.as_reader(), structs.CarControlSP(), i * 20_000_000 + 10_000_000)
  cc.longActive = cc.enabled = False
  _, packets = ci.apply(cc.as_reader(), structs.CarControlSP(), 100_000_000)
  neutral, = [m for m in packets if m[0] == 0x1df]
  assert safety.safety_tx_hook(packet(*neutral))
