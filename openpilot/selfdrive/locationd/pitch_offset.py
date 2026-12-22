import math

PITCH_OFFSET_KEY = "LivePitchOffset"
PITCH_OFFSET_LIMIT = 0.03       # rad, clamp on the learned offset (and bound on a restored value)
WINDOW_DISTANCE = 50.0          # m of travel per learning window
TIME_CONSTANT = 1800.0          # s, first-order low-pass on the per-window residual
MIN_SPEED = 3.0                 # m/s, below this the window is discarded
# update() is called once per GNSS fix, so the learner expects 1-10 Hz GPS (gpsLocation 1 Hz ... gpsLocationExternal 10 Hz).
# MAX_DT must exceed the slowest expected tick interval plus jitter, or every window resets and nothing is ever learned.
MAX_DT = 2.5                    # s, a longer gap between samples discards the window
MAX_VERTICAL_ACCURACY = 15.0    # m, GNSS vertical accuracy at or above this discards the window
REFERENCE_VERTICAL_ACCURACY = 1.5  # m, window distance is WINDOW_DISTANCE at or below this vAcc
MAX_WINDOW_DISTANCE = 500.0     # m, cap on the vAcc-scaled window distance
MAX_GRADE = 0.15                # |grade| above this: window rejected as an outlier
MAX_RESIDUAL = 0.05             # residual before the altitude noise allowance
NOISE_GATE_SIGMAS = 2.0         # residual gate is widened by this many sigma of the altitude noise implied by vAcc and window length
MIN_SAMPLES = 3
MAX_MOTION_AGE_NS = 150_000_000  # three 20 Hz device motion periods
MAX_CALIBRATION_AGE_NS = 1_000_000_000  # four 4 Hz calibration periods
SAVE_PERIOD = 60.0              # s, minimum interval between persisted writes


def sanitize_offset(value) -> float:
  """Any missing, corrupt, non-finite or out-of-range stored value becomes 0.0."""
  try:
    v = float(value)
  except (TypeError, ValueError):
    return 0.0
  if not math.isfinite(v) or abs(v) > PITCH_OFFSET_LIMIT:
    return 0.0
  return v


def load_pitch_offset(params) -> float:
  try:
    return sanitize_offset(params.get(PITCH_OFFSET_KEY))
  except Exception:
    return 0.0


def save_pitch_offset(params, offset: float) -> None:
  try:
    params.put(PITCH_OFFSET_KEY, float(offset))
  except Exception:
    pass


class PitchOffsetLearner:
  """Learns the slow accelerometer-induced pitch bias from pitch and GNSS altitude over the same road distance.

  The Insight uses distance-weighted pitch over wheel travel. Other cars retain the mean tangent estimator.
  Corrected pitch is `pitch - offset`: a pitch that reads low (negative bias b) gives offset ~= b, so the
  correction adds |b|. Altitude grade is only trusted over >= 50 m windows of good, fast, level-enough driving.
  """

  def __init__(self, initial_offset: float = 0.0, *, wheel_travel: bool = False):
    self.wheel_travel = wheel_travel
    self._offset = sanitize_offset(initial_offset)
    self._gps_service: str | None = None
    self._reset_window()
    self.windows_used = 0

  @property
  def offset(self) -> float:
    return self._offset

  def _reset_window(self) -> None:
    self._last_t: float | None = None
    self._last_speed = 0.0
    self._s = 0.0
    self._vacc_max = 0.0
    self._start_t = 0.0
    self._samples: list[tuple[float, float, float]] = []  # (s, altitude, pitch)

  def update_from_motion(self, sm, gps_service: str, pitch: float | None, calibrated: bool) -> None:
    # Receivers can have different altitude datums, even at the same position.
    if self._gps_service != gps_service:
      self._reset_window()
      self._gps_service = gps_service

    # A valid GNSS fix alone cannot validate the cached pose or speed.
    # Drop a partial window even if motion goes bad between fixes.
    motion, car = sm['deviceMotion'], sm['carState']
    times = sm.logMonoTime
    now = times['selfdriveState']
    if not (calibrated and pitch is not None and math.isfinite(pitch) and car.canValid and math.isfinite(car.vEgo)
            and sm.all_checks(['deviceMotion', 'carState', 'extrinsicsCalibration'])
            and motion.orientationNED.valid and motion.inputsOK and motion.sensorsOK and motion.posenetOK
            and abs(times['deviceMotion'] - now) <= MAX_MOTION_AGE_NS and abs(times['carState'] - now) <= MAX_MOTION_AGE_NS
            and abs(times['extrinsicsCalibration'] - now) <= MAX_CALIBRATION_AGE_NS):
      self._reset_window()
      return
    if sm.updated[gps_service]:
      gps = sm[gps_service]
      fix = times[gps_service]
      aligned = all(abs(fix - times[key]) <= MAX_MOTION_AGE_NS for key in ('deviceMotion', 'carState', 'selfdriveState'))
      self.update(fix * 1e-9, pitch, float(car.vEgo), bool(aligned and sm.valid[gps_service] and gps.hasFix),
                  float(gps.altitude), float(gps.verticalAccuracy))

  def update(self, t: float, pitch: float, v_ego: float, gps_valid: bool, altitude: float, vertical_accuracy: float) -> float:
    finite = all(math.isfinite(x) for x in (t, pitch, v_ego, altitude, vertical_accuracy))
    accuracy_ok = vertical_accuracy < MAX_VERTICAL_ACCURACY and (not self.wheel_travel or vertical_accuracy > 0.)
    if not finite or not gps_valid or not accuracy_ok or v_ego < MIN_SPEED:
      self._reset_window()
      return self._offset

    if self._last_t is not None:
      dt = t - self._last_t
      if dt > MAX_DT or dt <= 0.0:
        self._reset_window()
    if self._last_t is None:
      self._start_t = t
    else:
      speed = 0.5 * (self._last_speed + v_ego) if self.wheel_travel else v_ego
      self._s += speed * (t - self._last_t)
    self._last_speed = v_ego
    self._last_t = t
    self._samples.append((self._s, altitude, pitch))
    # noisier altitude needs a longer baseline for the same grade noise; a worse sample grows the window, it never resets it
    self._vacc_max = max(self._vacc_max, vertical_accuracy)

    if self._s >= self._required_distance():
      self._close_window(t)
      self._reset_window()
    return self._offset

  def _required_distance(self) -> float:
    d = WINDOW_DISTANCE * max(1.0, self._vacc_max / REFERENCE_VERTICAL_ACCURACY)
    return min(max(d, WINDOW_DISTANCE), MAX_WINDOW_DISTANCE)

  def _close_window(self, t: float) -> None:
    n = len(self._samples)
    if n < MIN_SAMPLES:
      return
    s0, a0, _ = self._samples[0]
    s1, a1, _ = self._samples[-1]
    ds = s1 - s0
    if ds < self._required_distance():
      return
    grade = (a1 - a0) / ds
    if self.wheel_travel:
      residual = self._wheel_travel_residual(a1 - a0)
      if residual is None:
        return
    else:
      mean_tan_pitch = sum(math.tan(p) for _, _, p in self._samples) / n
      residual = mean_tan_pitch - grade
    # grade noise from two altitude fixes of accuracy vacc over ds; without this allowance a fixed gate truncates the
    # noisy-altitude residual distribution and biases the learned offset toward zero
    residual_gate = MAX_RESIDUAL + NOISE_GATE_SIGMAS * math.sqrt(2.0) * self._vacc_max / ds
    if abs(grade) > MAX_GRADE or abs(residual) > residual_gate:
      return
    duration = t - self._start_t
    alpha = min(1.0, duration / TIME_CONSTANT)
    new = self._offset + alpha * (residual - self._offset)
    self._offset = max(-PITCH_OFFSET_LIMIT, min(PITCH_OFFSET_LIMIT, new))
    self.windows_used += 1

  def _wheel_travel_residual(self, altitude_change: float) -> float | None:
    # Wheel speed gives distance along the road. GNSS rise is the integral of
    # sin(pitch - bias) over that distance. Integrate both components so speed
    # changes or irregular fix intervals do not give slow sections extra weight.
    rise, run = 0.0, 0.0
    prev_s, _, prev_pitch = self._samples[0]
    prev_sin, prev_cos = math.sin(prev_pitch), math.cos(prev_pitch)
    for s, _, pitch in self._samples[1:]:
      sin_pitch, cos_pitch = math.sin(pitch), math.cos(pitch)
      rise += 0.5 * (s - prev_s) * (prev_sin + sin_pitch)
      run += 0.5 * (s - prev_s) * (prev_cos + cos_pitch)
      prev_s, prev_sin, prev_cos = s, sin_pitch, cos_pitch

    # rise*cos(bias) - run*sin(bias) = a1 - a0. Use the small-angle solution.
    chord = math.hypot(rise, run)
    if run <= 0.0 or abs(altitude_change) >= chord:
      return None
    return math.atan2(rise, run) - math.asin(altitude_change / chord)
