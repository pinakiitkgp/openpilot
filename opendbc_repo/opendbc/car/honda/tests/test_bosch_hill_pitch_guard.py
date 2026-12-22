"""Issue #305: the Bosch hill term must not follow a wrong locationd pitch (23 deg jump after a Jetlink handover)."""
import math

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.honda import bosch_longitudinal as BL
from opendbc.car.honda.tests.test_bosch_coast_softstart import frame, make

STEP_S = 0.02  # update() runs every 2nd 100 Hz control frame
EPS = 1e-9


def run(controller, seconds, pitch=None):
  cc, cs = frame()
  for _ in range(round(seconds / STEP_S)):
    if pitch is not None:
      controller.observe_orientation((0.0, pitch, 0.0))
    controller.update(cc, cs, 0.0)


def test_constants():
  assert BL.BOSCH_HILL_PITCH_MAX == math.radians(10.0)
  assert BL.BOSCH_HILL_PITCH_RATE == math.radians(2.0)


def test_pitch_step_to_23_deg_is_rate_limited_then_capped():
  controller = make(coast=False, pitch=0.0)
  run(controller, 0.1)
  assert controller.hill_pitch == 0.0
  peak = 0.0
  for second in range(30):
    run(controller, 1.0, pitch=0.40)
    peak = max(peak, controller.hill_pitch)
    if second == 0:
      assert controller.hill_pitch <= math.radians(2.0) + 1e-6
  assert peak <= BL.BOSCH_HILL_PITCH_MAX + EPS
  assert math.isclose(controller.hill_pitch, BL.BOSCH_HILL_PITCH_MAX)
  assert controller.pitch == 0.40  # raw observation untouched


def test_first_valid_observation_snaps():
  controller = make(coast=False, pitch=0.10)
  assert controller.hill_pitch == 0.0 and controller.hill_pitch_seeded is False
  run(controller, STEP_S)
  assert controller.hill_pitch == 0.10
  # a first observation beyond the cap snaps to the cap
  controller = make(coast=False, pitch=0.40)
  run(controller, STEP_S)
  assert math.isclose(controller.hill_pitch, BL.BOSCH_HILL_PITCH_MAX)


def test_no_valid_observation_keeps_zero():
  controller = make(coast=False)
  controller.pitch_valid = False
  controller.hill_pitch_seeded = False
  controller.pitch = 0.3
  run(controller, 0.2)
  assert controller.hill_pitch == 0.0


def test_slow_real_hill_ramp_is_tracked_exactly():
  controller = make(coast=False, pitch=0.0)
  run(controller, STEP_S)
  rate = math.radians(1.0)
  for i in range(1, 8 * 50 + 1):  # 8 s at 1 deg/s -> 8 deg
    controller.observe_orientation((0.0, rate * i * STEP_S, 0.0))
    run(controller, STEP_S)
    assert math.isclose(controller.hill_pitch, controller.pitch, abs_tol=1e-12)


def test_hill_brake_uses_hill_pitch(monkeypatch):
  controller = make(coast=False, pitch=0.0)
  run(controller, STEP_S)
  seen = []
  orig = BL.BoschLongitudinal._update_civic

  def spy(self, CC, CS, hill_brake, *a, **k):
    seen.append(hill_brake)
    return orig(self, CC, CS, hill_brake, *a, **k)
  monkeypatch.setattr(BL.BoschLongitudinal, "_update_civic", spy)
  controller.observe_orientation((0.0, 0.40, 0.0))
  run(controller, STEP_S)
  assert seen, "civic path not exercised"
  expected = math.sin(controller.hill_pitch) * ACCELERATION_DUE_TO_GRAVITY
  assert math.isclose(seen[-1], expected)
  assert seen[-1] < math.sin(0.40) * ACCELERATION_DUE_TO_GRAVITY / 4
