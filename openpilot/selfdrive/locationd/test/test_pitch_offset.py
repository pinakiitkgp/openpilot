import math
import random
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.locationd.pitch_offset import (PITCH_OFFSET_KEY, PITCH_OFFSET_LIMIT, PitchOffsetLearner,
                                                        load_pitch_offset, save_pitch_offset)

G = 9.81


class FakeParams:
  def __init__(self, value=None):
    self.store = {} if value is None else {PITCH_OFFSET_KEY: value}

  def get(self, key):
    return self.store.get(key)

  def put(self, key, value):
    self.store[key] = value


def grade_profile(t, mean=0.0):
  # rolling terrain: +-4% grade with two incommensurate periods, plus an optional constant slope
  return mean + 0.04 * math.sin(2 * math.pi * t / 410.0) + 0.02 * math.sin(2 * math.pi * t / 97.0 + 1.0)


def drive(learner, hours, bias, mean_grade=0.0, hz=10.0, v=22.0, seed=1, gps_valid=True, vacc=1.5, t0=0.0):
  """Synthetic drive. Returns (corrected_pitch_errors in m/s2, final t). pitch = atan(grade) + bias + noise."""
  rng = random.Random(seed)
  t, alt, errs = t0, 100.0, []
  dt = 1.0 / hz
  for _ in range(int(hours * 3600 * hz)):
    g = grade_profile(t, mean_grade)
    alt += v * dt * g / math.sqrt(1 + g * g)
    pitch = math.atan(g) + bias + rng.gauss(0.0, 0.004)
    off = learner.update(t, pitch, v, gps_valid, alt + rng.gauss(0.0, 0.15), vacc)
    errs.append(abs(math.sin(pitch - off) * G - math.sin(math.atan(g)) * G))
    t += dt
  return errs, t


def test_learns_constant_bias_and_corrects_hill_term():
  b = -0.014
  learner = PitchOffsetLearner()
  drive(learner, 2.0, b)
  assert abs(learner.offset - b) < 0.002
  # corrected sin(pitch)*g vs sin(atan(grade))*g over a fresh hour of terrain (noise-free pitch)
  err_sum, n, t = 0.0, 0, 7200.0
  for _ in range(36000):
    g = grade_profile(t)
    err_sum += math.sin(math.atan(g) + b - learner.offset) * G - math.sin(math.atan(g)) * G
    t += 0.1
    n += 1
  assert abs(err_sum / n) < 0.02
  # sign: the bias is pitch reading LOW, offset is negative, and corrected = pitch - offset raises it
  assert learner.offset < 0


def test_zero_bias_gives_zero_offset():
  learner = PitchOffsetLearner()
  drive(learner, 2.0, 0.0)
  assert abs(learner.offset) < 0.001


def test_invalid_gps_freezes_offset():
  learner = PitchOffsetLearner(initial_offset=-0.01)
  drive(learner, 1.0, -0.025, gps_valid=False)
  assert learner.offset == -0.01
  assert learner.windows_used == 0


def test_poor_vertical_accuracy_freezes_offset():
  learner = PitchOffsetLearner(initial_offset=-0.01)
  drive(learner, 1.0, -0.025, vacc=15.0)
  assert learner.offset == -0.01


def test_clamp_holds_for_large_bias():
  # |residual| = 0.1 is rejected as an outlier window, so the offset can never leave the clamp either way
  learner = PitchOffsetLearner()
  drive(learner, 2.0, -0.1)
  assert abs(learner.offset) <= PITCH_OFFSET_LIMIT
  # a bias just inside the outlier gate but beyond the clamp saturates at the clamp
  learner = PitchOffsetLearner()
  drive(learner, 3.0, -0.045)
  assert learner.offset == pytest.approx(-PITCH_OFFSET_LIMIT, abs=1e-9)


def test_low_speed_freezes_offset():
  learner = PitchOffsetLearner(initial_offset=-0.01)
  drive(learner, 1.0, -0.025, v=2.9)
  assert learner.offset == -0.01
  assert learner.windows_used == 0


def test_sustained_real_climb_learns_nothing():
  learner = PitchOffsetLearner()
  drive(learner, 2.0, 0.0, mean_grade=0.06)
  assert abs(learner.offset) < 0.002


def test_one_hz_gps_with_jitter_converges():
  rng = random.Random(5)
  learner = PitchOffsetLearner()
  b, v, alt, t = -0.014, 22.0, 100.0, 0.0
  while t < 2 * 3600:
    g = grade_profile(t)
    pitch = math.atan(g) + b + rng.gauss(0.0, 0.004)
    learner.update(t, pitch, v, True, alt + rng.gauss(0.0, 0.15), 1.5)
    step = 1.0 + rng.uniform(-0.15, 0.15)  # nominal 1 Hz, +-0.15 s timing jitter
    alt += v * step * g / math.sqrt(1 + g * g)
    t += step
  assert learner.windows_used > 500
  assert abs(learner.offset - b) < 0.002


def test_noisy_altitude_learns_with_scaled_window():
  rng = random.Random(11)
  b, v, t, alt_true = 0.0115, 25.0, 0.0, 100.0
  learner = PitchOffsetLearner()
  while t < 3 * 3600:
    g = grade_profile(t)
    pitch = math.atan(g) + b + rng.gauss(0.0, 0.004)
    learner.update(t, pitch, v, True, alt_true + rng.gauss(0.0, 8.0), 8.0)
    alt_true += v * g / math.sqrt(1 + g * g)
    t += 1.0
  assert learner.windows_used > 50
  assert abs(learner.offset - b) < 0.003


def test_window_distance_scales_with_worst_vacc_without_reset():
  learner = PitchOffsetLearner()
  assert learner._required_distance() == 50.0
  t = 0.0
  for vacc in (1.0, 1.0, 6.0):
    learner.update(t, 0.0, 10.0, True, 100.0, vacc)
    t += 1.0
  assert learner._required_distance() == pytest.approx(200.0)  # 50 * 6 / 1.5, same window still open
  assert len(learner._samples) == 3
  learner.update(t, 0.0, 10.0, True, 100.0, 15.0 - 1e-6)
  assert learner._required_distance() == pytest.approx(500.0, abs=0.01)  # the 15 m gate coincides with the 500 m cap


def test_single_gap_resets_only_that_window():
  b = -0.014
  learner = PitchOffsetLearner()
  _, t = drive(learner, 1.0, b)
  used = learner.windows_used
  # one 3 s gap (> MAX_DT) mid-drive: only the window in progress is lost
  _, t = drive(learner, 0.01, b, t0=t + 3.0, seed=7)
  _, t = drive(learner, 1.0, b, t0=t, seed=8)
  assert learner.windows_used > used + 1000
  assert abs(learner.offset - b) < 0.002
  # and a stream where every gap is 3 s learns nothing
  stale = PitchOffsetLearner()
  for i in range(2000):
    stale.update(3.0 * i, -0.02, 20.0, True, 100.0, 1.0)
  assert stale.offset == 0.0 and stale.windows_used == 0


@pytest.mark.parametrize("stored", [0.5, -0.031, float("nan"), float("inf"), "garbage", b"\xff\x00", None, [1]])
def test_out_of_range_or_corrupt_stored_value_falls_back_to_zero(stored):
  assert load_pitch_offset(FakeParams(stored)) == 0.0
  assert PitchOffsetLearner(initial_offset=stored if isinstance(stored, float) else 0.0).offset == 0.0


def test_valid_stored_value_roundtrip():
  p = FakeParams()
  save_pitch_offset(p, -0.0123)
  assert load_pitch_offset(p) == pytest.approx(-0.0123)
  assert PitchOffsetLearner(load_pitch_offset(p)).offset == pytest.approx(-0.0123)


def test_params_that_raise_do_not_break():
  class Boom:
    def get(self, key):
      raise RuntimeError("boom")

    def put(self, key, value):
      raise RuntimeError("boom")

  assert load_pitch_offset(Boom()) == 0.0
  save_pitch_offset(Boom(), 0.01)


class MotionSamples(dict):
  def __init__(self, second):
    super().__init__(carState=SimpleNamespace(canValid=True, vEgo=25.),
                     deviceMotion=SimpleNamespace(orientationNED=SimpleNamespace(valid=True), inputsOK=True, sensorsOK=True, posenetOK=True),
                     gpsLocation=SimpleNamespace(hasFix=True, altitude=100., verticalAccuracy=1.))
    self.logMonoTime = dict.fromkeys([*self, 'selfdriveState', 'extrinsicsCalibration'], (100 + second) * 1_000_000_000)
    self.valid = dict.fromkeys(self.logMonoTime, True)
    self.updated = {'gpsLocation': True}

  def all_checks(self, keys):
    return all(self.valid[key] for key in keys)


@pytest.mark.parametrize('fault', ['deviceMotion', 'carState', 'extrinsicsCalibration', 'orientation', 'inputsOK',
                                  'sensorsOK', 'posenetOK', 'canValid', 'speed', 'pitch', 'calibration'])
def test_invalid_motion_between_fixes_discards_window_only(fault):
  learner = PitchOffsetLearner(-.01)
  for second in (0, 1):
    learner.update_from_motion(MotionSamples(second), 'gpsLocation', -.02, True)
  sm = MotionSamples(1)
  sm.updated['gpsLocation'] = False
  if fault in ('deviceMotion', 'carState', 'extrinsicsCalibration'):
    sm.valid[fault] = False
  elif fault == 'orientation':
    sm['deviceMotion'].orientationNED.valid = False
  elif fault in ('inputsOK', 'sensorsOK', 'posenetOK'):
    setattr(sm['deviceMotion'], fault, False)
  elif fault == 'canValid':
    sm['carState'].canValid = False
  elif fault == 'speed':
    sm['carState'].vEgo = math.nan
  learner.update_from_motion(sm, 'gpsLocation', math.inf if fault == 'pitch' else -.02, fault != 'calibration')
  learner.update_from_motion(MotionSamples(2), 'gpsLocation', -.02, True)
  assert learner.windows_used == 0 and learner.offset == -.01
  for second in (3, 4):
    learner.update_from_motion(MotionSamples(second), 'gpsLocation', -.02, True)
  assert learner.windows_used == 1 and learner.offset < -.01


@pytest.mark.parametrize('service', ['deviceMotion', 'carState', 'extrinsicsCalibration', 'gpsLocation'])
def test_stale_motion_cannot_teach_from_a_valid_fix(service):
  learner = PitchOffsetLearner(-.01)
  for second in range(8):
    sm = MotionSamples(second)
    sm.logMonoTime[service] -= 2_000_000_000
    learner.update_from_motion(sm, 'gpsLocation', -.02, True)
  assert learner.windows_used == 0 and learner.offset == -.01


@pytest.mark.parametrize('bias', [-0.01, 0.0, 0.01])
def test_distance_weighted_pitch_on_changing_slopes(bias):
  learner = PitchOffsetLearner()
  angles = [-.08, -.07, .02, .045, .065]
  speeds = [10., 15., 15., 25., 25.]
  altitude = 100.
  for i, (angle, speed) in enumerate(zip(angles, speeds, strict=True)):
    if i:
      distance = .5 * (speed + speeds[i - 1])
      altitude += .5 * distance * (math.sin(angle) + math.sin(angles[i - 1]))
    learner.update(float(i), angle + bias, speed, True, altitude, 1.)
  assert learner.windows_used == 1
  assert learner.offset == pytest.approx(bias * 4. / 1800., abs=1e-12)


@pytest.mark.parametrize('slope', [-.12, .12])
def test_wheel_distance_is_distance_along_road(slope):
  learner = PitchOffsetLearner()
  for i in range(3):
    # At 12% grade a 25 m interval along the road projects to less than 25 m horizontally.
    rise = 25. * slope / math.hypot(1., slope)
    learner.update(float(i), math.atan(slope), 25., True, 100. + i * rise, 1.)
  assert learner.windows_used == 1
  assert learner.offset == pytest.approx(0., abs=1e-12)


@pytest.mark.parametrize('accuracy', [0., -1., math.inf, math.nan])
def test_missing_or_invalid_accuracy_cancels_partial_window(accuracy):
  learner = PitchOffsetLearner(-.01)
  for i in range(5):
    learner.update(float(i), -.02, 25., True, 100., accuracy if i == 2 else 1.)
  assert learner.windows_used == 0 and learner.offset == -.01
  learner.update(5., -.02, 25., True, 100., 1.)
  assert learner.windows_used == 1 and learner.offset < -.01


def test_receiver_change_cannot_bridge_two_altitude_references():
  learner = PitchOffsetLearner(-.01)
  for second in (0, 1):
    learner.update_from_motion(MotionSamples(second), 'gpsLocation', -.02, True)
  for second in (2, 3, 4):
    sm = MotionSamples(second)
    sm['gpsLocation'].altitude += 1.
    for values in (sm, sm.logMonoTime, sm.valid, sm.updated):
      values['gpsLocationExternal'] = values['gpsLocation']
    learner.update_from_motion(sm, 'gpsLocationExternal', -.02, True)
    if second < 4:
      assert learner.windows_used == 0 and learner.offset == -.01
  assert learner.windows_used == 1 and learner.offset < -.01


@pytest.mark.parametrize('pitch', [0., math.pi])
def test_infeasible_rise_or_reversed_projection_cannot_update(pitch):
  learner = PitchOffsetLearner(-.01)
  for i in range(3):
    learner.update(float(i), pitch, 25., True, 100. + (0. if pitch else 30. * i), 1.)
  assert learner.windows_used == 0 and learner.offset == -.01


# --- controlsd wiring (finding 10). controlsd cannot be imported on the Mac (msgq/_ipc.so is aarch64), so the two methods are
# lifted out of controlsd.py by AST and run against a fake self. This pins the attributes and the call that controlsd really makes.
def _controlsd_methods():
  import ast
  import pathlib
  import time
  from openpilot.selfdrive.locationd import pitch_offset as po
  path = pathlib.Path(__file__).resolve().parents[2] / "controls" / "controlsd.py"
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and any(
    isinstance(f, ast.FunctionDef) and f.name == "update_pitch_offset" for f in n.body))
  wanted = {"update_pitch_offset", "save_pitch_offset"}
  funcs = [f for f in cls.body if isinstance(f, ast.FunctionDef) and f.name in wanted]
  assert {f.name for f in funcs} == wanted
  for f in funcs:  # the method shares its name with the module-level helper it calls; keep the helper bound under that name
    f.name = "m_" + f.name
  ns = {"time": time, "save_pitch_offset": po.save_pitch_offset, "PITCH_OFFSET_SAVE_PERIOD": po.SAVE_PERIOD}
  exec(compile(ast.Module(body=funcs, type_ignores=[]), str(path), "exec"), ns)
  return ns["m_update_pitch_offset"], ns["m_save_pitch_offset"]


def _fake_controls(external_alive):
  import time
  update, save = _controlsd_methods()
  sm = MotionSamples(0)
  sm["gpsLocationExternal"] = sm["gpsLocation"]
  sm.logMonoTime["gpsLocationExternal"] = sm.logMonoTime["gpsLocation"]
  sm.valid["gpsLocationExternal"] = True
  sm.updated["gpsLocationExternal"] = True
  sm.alive = {"gpsLocationExternal": external_alive, "gpsLocation": True}
  fake = SimpleNamespace(
    sm=sm, pitch_offset_learner=PitchOffsetLearner(-.01), params=FakeParams(),
    pose_calibrator=SimpleNamespace(calib_valid=True),
    calibrated_pose=SimpleNamespace(orientation=SimpleNamespace(xyz=[0.0, -.02, 0.0])),
    pitch_offset_last_save=time.monotonic() - 1e6, pitch_offset_last_saved=-.01)
  fake.save_pitch_offset = lambda force=False: save(fake, force)
  return fake, update


@pytest.mark.parametrize("external_alive, service", [(True, "gpsLocationExternal"), (False, "gpsLocation")])
def test_controlsd_pitch_offset_wiring_learns_and_saves(external_alive, service):
  fake, update = _fake_controls(external_alive)
  for second in range(4):
    sm = MotionSamples(second)
    sm["gpsLocationExternal"] = sm["gpsLocation"]
    sm.logMonoTime["gpsLocationExternal"] = sm.logMonoTime["gpsLocation"]
    sm.valid["gpsLocationExternal"] = True
    sm.updated = {"gpsLocation": True, "gpsLocationExternal": True}
    sm.alive = {"gpsLocationExternal": external_alive, "gpsLocation": True}
    fake.sm = sm
    update(fake)
  assert fake.pitch_offset_learner._gps_service == service  # the receiver the controlsd picked is the one the learner follows
  assert fake.pitch_offset_learner.windows_used >= 1 and fake.pitch_offset_learner.offset < -.01
  assert fake.params.store[PITCH_OFFSET_KEY] == pytest.approx(fake.pitch_offset_learner.offset)  # saved through the real method


def test_controlsd_pitch_offset_wiring_with_no_pose_or_no_learner_is_a_noop():
  fake, update = _fake_controls(True)
  fake.calibrated_pose = None
  update(fake)
  assert fake.pitch_offset_learner.windows_used == 0 and fake.pitch_offset_learner.offset == -.01
  fake.pitch_offset_learner = None
  update(fake)  # no learner: returns without touching sm
