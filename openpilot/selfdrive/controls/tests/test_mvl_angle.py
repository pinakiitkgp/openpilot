"""Exercise the actual curvature limiter and angle controller with simulated CR-V lane lines."""
import pytest

from opendbc.car.honda.pbm_long import Mode
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.nrdr.features.mvl_lane_centering import MvlCentering
from openpilot.nrdr.tests.test_mvl_boston import road
from openpilot.nrdr.tests.test_pbm_advanced import configured
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.controlsd import Controls, LongControl, LatControlAngle, VehicleModel


@pytest.mark.parametrize("mode", list(Mode))
def test_mvl_angle_control(tmp_path, mode):
  params = Params(str(tmp_path))
  params.put_bool("PbmMvlLaneCenter", True, block=True)
  c = Controls.__new__(Controls)
  c.CI = configured(mode)
  c.CP, c.CP_SP = c.CI.CP, convert_to_capnp(c.CI.CP_SP)
  c.VM = VehicleModel(c.CP)
  c.sm = sm = road()
  for key in ('longitudinalPlan', 'lateralDelay'):
    sm.data[key] = getattr(messaging.new_message(key), key)
  sm.data['onroadEvents'] = []
  sm['vehicleParameters'].steerRatio = 16.28
  sm['vehicleParameters'].stiffnessFactor = 1.
  c.calibrated_pose = None
  c.steer_limited_by_safety = False
  c.desired_curvature = 0.
  c.get_lat_active = lambda sm: True
  c.LoC = LongControl(c.CP, c.CP_SP)
  c.LaC = LatControlAngle(c.CP, c.CP_SP, c.CI, DT_CTRL)
  c.mvl_centering = MvlCentering.create(c.CP, params)
  for _ in range(100):
    prev = c.desired_curvature
    cc, _ = c.state_control()
    assert cc.actuators.torque == 0.
    assert abs(c.desired_curvature - prev) <= 5. * DT_CTRL / sm['carState'].vEgo ** 2 + 1e-9
  assert (abs(cc.actuators.steeringAngleDeg) > 0.) == (mode == Mode.MVL)

  sm['carState'].steeringPressed = True
  for _ in range(10):
    cc, _ = c.state_control()
  assert cc.actuators.steeringAngleDeg == 0.
