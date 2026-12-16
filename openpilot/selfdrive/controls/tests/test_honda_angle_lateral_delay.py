"""Honda angle mode keeps vfn's 0.1 s model-curvature smoothing (honda_angle_timing); torque mode (stock EPS) takes the default."""
from opendbc.car.honda.meps.angle_mode import apply_angle_mode
from opendbc.car.honda.tests.test_modified_eps import eps, params
from opendbc.car.honda.values import CAR
from openpilot.selfdrive.controls.lib.honda_angle_timing import LAT_SMOOTH_SECONDS, lateral_smooth_seconds

PTM = b'39990+TRW+A020\x00\x00'  # the Clarity's angle PTM image: only an angle image runs angle mode


def clarity(angle):
  cp = params(CAR.HONDA_CLARITY, [eps(PTM)])
  cp.carFw = [eps(PTM)]   # car_helpers sets it before the startup hook, which reads the image from it
  return apply_angle_mode(cp, angle)


def test_torque_mode_takes_the_default_smoothing():
  assert lateral_smooth_seconds(clarity(False), 0.0) == 0.0


def test_angle_mode_keeps_the_vfn_smoothing():
  assert lateral_smooth_seconds(clarity(True), 0.0) == LAT_SMOOTH_SECONDS == 0.1
