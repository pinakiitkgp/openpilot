"""On-car learner for the zero-pedal (coast) deceleration used by Coast Before Braking (HondaBoschCoast).

Design: docs/replays/2026-12-09-coast-replay.md sections 8.2 and 8.3, with these frozen choices.

Convention (one of the two the design allowed): the learner fits the TOTAL measured level-road decel
  T(v) = c0 + c2 * v^2            [m/s^2, positive = slowing]
directly from  -(aEgo + g sin(pitch)).  The wind term is NOT subtracted from the samples and is never learned or written:
it is applied only at use, exactly as the fixed table is,  coast_force(v) = -T(v) + wind(v) * wind_factor
(get_honda_bosch_coast_force in bosch_longitudinal.py). So the learner has no coupling to the wind-factor learner.
The defaults c0 = 0.21, c2 = 5.6e-05 reproduce the commit-1 table to within 0.001 at 8..32 m/s (tested).

Parametrization (review by Edward 2026-12-10, finding 1): internally the estimator holds the predicted decel at two anchor
speeds, TL = T(V_LO = 10) and TH = T(V_HI = 30), with  w(v) = (v^2 - V_LO^2) / (V_HI^2 - V_LO^2),  T(v) = TL (1 - w) + TH w,
and RLS regressor x = [1 - w, w]. The (c0, c2) pair is the same line but its regressors [1, v^2] are nearly collinear when
the car is driven in a narrow speed band, so c0 and c2 drift against each other and clamping only the one that hit its
limit shifted the prediction at the speeds actually driven (highway-only synthetic: +0.095 bias at 28 m/s). TL and TH are
each clamped to [T_FIT_MIN, T_FIT_MAX] on their own; clamping one never moves the other, and there is no ordering
constraint. state() / load() and the stored params keep (c0, c2, samples): c2 = (TH - TL) / (V_HI^2 - V_LO^2) (may be
negative), c0 = TL - c2 V_LO^2.

Coverage (review by Edward 2026-12-10, finding 2): outside the speed range the drive has actually sampled the fit
extrapolates badly (town-only driving put T(30) 0.12 too high). In memory only (not persisted, cleared by reset() and at
construction, not restored by load()), accepted samples are counted in 2 m/s bins from MIN_V to 40 m/s. A bin is covered at
COVER_SAMPLES (30, 3 s of coasting) accepted samples this drive. coast_decel(v) returns None while no bin is covered (the
caller uses the table), otherwise the model at v clamped to [lower edge of the lowest covered bin, upper edge of the highest
covered bin], so outside that range the edge value is held. Gaps between covered bins count as inside. model_decel(v) is the
raw model with no coverage rule; the outlier gate in update() uses it.

Estimator: recursive least squares with exponential forgetting; the forgetting is per accepted
sample (10 Hz), so a 180 s horizon is 1800 accepted samples of coasting time, not of driving time.

Safety: coast is OFF (coast_decel None, no coast force) until TRUST_SAMPLES accepted samples and a covered bin (owner decision
2026-12-13; the fixed table is no longer a fallback); the total decel handed to the brake edge is clamped to
[DECEL_MIN, DECEL_MAX] at every speed whether it came from the table or the model (clamp_decel). The brake-on threshold is
min(stock ON, coast_force - margin) in BoschABrakeEdge, so it can never rise above stock; the clamp bounds how far it falls.
"""
import math

from opendbc.car.honda.values import CAR

DEFAULT_C0 = 0.21
DEFAULT_C2 = 5.6e-05
V_LO = 10.0  # m/s, anchor speeds of the estimator
V_HI = 30.0
_DV2 = V_HI ** 2 - V_LO ** 2
T_FIT_MIN = 0.0  # m/s^2, each anchor decel TL, TH is clamped to this range on its own
T_FIT_MAX = 0.70
DECEL_MIN = 0.10
DECEL_MAX = 0.35
# Per-car starting priors (c0, c2) of T(v) = c0 + c2 v^2, replay evidence only, 2026-12-13. They are where an untrusted learner
# starts; they never count as samples (samples start at 0), and coast stays off until the car's own learner is trusted.
#   HONDA_CIVIC_BOSCH:       one comma's learned estimate (1269 learned samples).
#   HONDA_CRV_5G:            replay of 37 rlogs, 255 driver-coast samples.
#   HONDA_ODYSSEY_5G_MMR:    replay of 28 rlogs, 610 samples. DORMANT: bosch_a_harness() excludes BOSCH_ALT_RADAR cars, so no
#                            learner is built for it today; the entry only takes effect if that gate is ever opened.
# Every other car keeps DEFAULT_C0 / DEFAULT_C2.
COAST_PRIORS = {
  CAR.HONDA_CIVIC_BOSCH: (0.0870, 1.32e-4),
  CAR.HONDA_CRV_5G: (0.0034, 3.49e-4),
  CAR.HONDA_ODYSSEY_5G_MMR: (0.293, 1.52e-4),
}
TRUST_SAMPLES = 200
SAMPLES_CAP = 1_000_000

SAMPLE_PERIOD = 0.1  # s, 10 Hz
SETTLE_S = 1.5  # zero-pedal time before a stretch yields samples. Was 0.8 (response lag tau = 0.48 s); raised after review by
# Edward 2026-12-10 (finding 4). Civic qlogs 12-03..12-10, 20 routes, driver coast >= 8 m/s, median vs 3-6 s after release:
# 0.8-1.05 s -0.120, 1.30-1.55 s -0.063, 1.55-1.80 s -0.022 (90% CI includes 0), 1.8-3 s within 0.01. Log analysis only;
# engaged coast >= 1.5 s is nearly absent (2 stretches in 15 routes), so in practice this learns from driver coast.
MIN_V = 8.0
BIN_W = 2.0  # m/s, coverage bins from MIN_V up to MAX_BIN_V
MAX_BIN_V = 40.0
N_BINS = int((MAX_BIN_V - MIN_V) / BIN_W)
COVER_SAMPLES = 30  # accepted samples (3 s of coasting) that make a bin covered in this drive
MAX_STEER_DEG = 45.0
OUTLIER = 0.5  # m/s^2 vs the current model
HORIZON_S = 180.0
G = 9.81

# Prior covariance of (TL, TH), diagonal. The old x = [1, (v/20)^2] prior of 0.45 gave Var T(20) = 0.45 * (1 + 1) = 0.90.
# At v = 20, w = 0.375, so Var T(20) = P * (0.625^2 + 0.375^2) = 0.531 P; P = 1.7 gives 0.90, the same prior uncertainty there.
# Loaded: old 0.05 gave 0.10 at 20 m/s; 0.19 * 0.531 = 0.10.
_P_FRESH = 1.7
_P_LOADED = 0.19
_P_MAX = 2.0  # (above _P_FRESH) forgetting inflates the covariance in directions the data does not excite; cap it


def coast_prior(fingerprint) -> tuple:
  """(c0, c2) the learner of this car starts from."""
  return COAST_PRIORS.get(fingerprint, (DEFAULT_C0, DEFAULT_C2))


def clamp_decel(decel: float) -> float:
  return min(max(decel, DECEL_MIN), DECEL_MAX)


def _weight(v: float) -> float:
  return (v * v - V_LO ** 2) / _DV2


def _clamp_t(t: float) -> float:
  return min(max(t, T_FIT_MIN), T_FIT_MAX)


class CivicCoastLearner:
  def __init__(self, dt: float = 0.02, prior=(DEFAULT_C0, DEFAULT_C2)):
    self.dt = dt
    self.prior = (float(prior[0]), float(prior[1]))
    self.lam = 1.0 - SAMPLE_PERIOD / HORIZON_S
    self.reset()

  def reset(self):
    self._tl = _clamp_t(self.prior[0] + self.prior[1] * V_LO ** 2)
    self._th = _clamp_t(self.prior[0] + self.prior[1] * V_HI ** 2)
    self.samples = 0
    self._p = [[_P_FRESH, 0.0], [0.0, _P_FRESH]]
    self._zero_pedal_s = 0.0
    self._since_sample = 0.0
    self._bins = [0] * N_BINS

  def load(self, c0, c2, samples):
    """Stored estimate. Anything non-finite, out of range or not a count falls back to this car's prior and zero samples.
    Zero stored samples is the params default (nothing learned yet), so it also keeps the prior rather than the stored pair.
    The coverage bins are not stored: they start empty, so the table is used until this drive has sampled some speeds."""
    try:
      c0, c2, samples = float(c0), float(c2), int(samples)
    except (TypeError, ValueError, OverflowError):
      self.reset()
      return
    if not (math.isfinite(c0) and math.isfinite(c2)) or not (0 <= samples <= SAMPLES_CAP):
      self.reset()
      return
    tl, th = c0 + c2 * V_LO ** 2, c0 + c2 * V_HI ** 2
    eps = 1e-9  # a stored clamp edge must survive the (c0, c2) round trip
    if not (math.isfinite(tl) and math.isfinite(th)) or not (T_FIT_MIN - eps <= tl <= T_FIT_MAX + eps) \
       or not (T_FIT_MIN - eps <= th <= T_FIT_MAX + eps):
      self.reset()
      return
    self.reset()
    if samples == 0:
      return
    self._tl, self._th, self.samples = _clamp_t(tl), _clamp_t(th), samples
    if samples >= TRUST_SAMPLES:
      self._p = [[_P_LOADED, 0.0], [0.0, _P_LOADED]]

  @property
  def trusted(self) -> bool:
    """Enough accepted samples. This is what is persisted, so a restored trusted state is still trusted."""
    return self.samples >= TRUST_SAMPLES

  @property
  def active(self) -> bool:
    """Coast may be applied: trusted AND at least one speed bin covered in this drive (coverage is not persisted)."""
    return self.trusted and self.covered_range() is not None

  def model_decel(self, v_ego: float) -> float:
    w = _weight(v_ego)
    return self._tl * (1.0 - w) + self._th * w

  def covered_range(self):
    """(lo, hi) speed range of the bins covered in this drive, or None."""
    idx = [i for i, n in enumerate(self._bins) if n >= COVER_SAMPLES]
    if not idx:
      return None
    return (MIN_V + BIN_W * idx[0], MIN_V + BIN_W * (idx[-1] + 1))

  def coast_decel(self, v_ego: float):
    """Model decel for use: None until trusted (TRUST_SAMPLES) and a speed bin is covered this drive (coast stays off), else the
    model with v held to the covered range."""
    rng = self.covered_range()
    if rng is None or not self.trusted:
      return None
    return self.model_decel(min(max(v_ego, rng[0]), rng[1]))

  @property
  def c2(self) -> float:
    return (self._th - self._tl) / _DV2

  @property
  def c0(self) -> float:
    return self._tl - self.c2 * V_LO ** 2

  def state(self):
    return (self.c0, self.c2, self.samples)

  def update(self, v_ego, a_ego, pitch, pitch_valid, steer_deg, no_pedals, zero_cmd) -> bool:
    """One control tick. no_pedals: neither driver pedal. zero_cmd: openpilot is commanding zero gas and no brake, or it is
    not engaged at all (driver coast). Returns True when a sample was accepted this tick."""
    if not (no_pedals and zero_cmd):
      self._zero_pedal_s = 0.0
      self._since_sample = 0.0
      return False
    self._zero_pedal_s += self.dt
    if self._zero_pedal_s < SETTLE_S:
      return False
    self._since_sample += self.dt
    if self._since_sample < SAMPLE_PERIOD - 1e-9:
      return False
    self._since_sample = 0.0
    if not (pitch_valid and v_ego >= MIN_V and abs(steer_deg) < MAX_STEER_DEG
            and math.isfinite(v_ego) and math.isfinite(a_ego) and math.isfinite(pitch)):
      return False
    measured = -(a_ego + G * math.sin(pitch))
    if abs(measured - self.model_decel(v_ego)) >= OUTLIER:
      return False
    self._rls(v_ego, measured)
    return True

  def _rls(self, v_ego, measured):
    w = _weight(v_ego)
    x0, x1 = 1.0 - w, w
    p = self._p
    px0 = p[0][0] * x0 + p[0][1] * x1
    px1 = p[1][0] * x0 + p[1][1] * x1
    denom = self.lam + x0 * px0 + x1 * px1
    k0, k1 = px0 / denom, px1 / denom
    err = measured - (self._tl * x0 + self._th * x1)
    theta0 = self._tl + k0 * err
    theta1 = self._th + k1 * err
    # p = (p - k x^T p) / lam, kept symmetric and capped
    n00 = (p[0][0] - k0 * px0) / self.lam
    n01 = (p[0][1] - k0 * px1) / self.lam
    n11 = (p[1][1] - k1 * px1) / self.lam
    n00, n11 = min(max(n00, 0.0), _P_MAX), min(max(n11, 0.0), _P_MAX)
    n01 = min(max(n01, -_P_MAX), _P_MAX)
    self._p = [[n00, n01], [n01, n11]]
    self._tl = _clamp_t(theta0)
    self._th = _clamp_t(theta1)
    self.samples = min(self.samples + 1, SAMPLES_CAP)
    b = int((v_ego - MIN_V) // BIN_W)
    if 0 <= b < N_BINS:
      self._bins[b] += 1
