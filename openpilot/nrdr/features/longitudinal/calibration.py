"""Host-side storage for independent CR-V learners. No disk reads in the control loop."""
import hashlib
import json

from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.crv_adaptive import CrvAdaptive, LIMITS as ADAPTIVE_LIMITS
from opendbc.car.honda.meps.angle_mode import angle_mode
from opendbc.car.honda.mvl_crv import MvlCrv
from opendbc.car.honda.pbm_long import Mode, enabled
from opendbc.car.honda.standard_longitudinal import StandardLongitudinal
from openpilot.nrdr.features.longitudinal.pbm_tuning import ADAPTIVE_KEYS, ADAPTIVE_RESET_KEYS, RESET_KEYS

FACTOR_KEYS = {Mode.MVL: "PbmMvlFactors", Mode.BOSCH_A: "PbmBoschFactors", Mode.STANDARD: "PbmStandardFactors"}
FACTOR_LIMITS = {Mode.MVL: ((.01, 3.), (.1, 3.), (0., .4)), Mode.BOSCH_A: ((.1, 3.), (.1, 3.))}
LEARNER_VERSION = 1


def identity(cp, mode):
  vin = str(getattr(cp, "carVin", "")).strip().upper()
  vehicle = hashlib.sha256(vin.encode()).hexdigest() if len(vin) == 17 and vin != "0" * 17 else None
  return {"fingerprint": str(cp.carFingerprint), "vehicle": vehicle, "mode": int(mode), "version": LEARNER_VERSION}


def record(vehicle, factors):
  data = dict(vehicle, factors=[float(v) for v in factors])
  raw = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
  return dict(data, digest=hashlib.sha256(raw.encode()).hexdigest())


def valid_factors(values, mode, adaptive=False):
  limits = ADAPTIVE_LIMITS if adaptive else FACTOR_LIMITS[mode]
  return (isinstance(values, list) and len(values) == len(limits) and
          all(type(v) in (int, float) and lo <= v <= hi for v, (lo, hi) in zip(values, limits, strict=True)))


def load_steering_stats(params, vehicle):
  try:
    state = params.get("PbmMvlSteeringStats")
  except (ValueError, RuntimeError, TypeError, OverflowError, RecursionError):
    state = None
  angles = state.get("factors") if isinstance(state, dict) else None
  if (isinstance(angles, list) and len(angles) == 12 and all(type(a) in (int, float) and .01 <= a <= 540. for a in angles)
      and state == record(vehicle, angles)):
    return angles
  return [1.] * 12


def setup_pbm_learning(ctrl, params):
  mode = {StandardLongitudinal: Mode.STANDARD, MvlCrv: Mode.MVL, BoschLongitudinal: Mode.BOSCH_A}[type(ctrl)]
  adaptive = mode in ADAPTIVE_KEYS and enabled(ctrl.CP) and params.get_bool(ADAPTIVE_KEYS[mode])
  key = ADAPTIVE_KEYS[mode] + "Factors" if adaptive else FACTOR_KEYS[mode]
  reset = ADAPTIVE_RESET_KEYS[mode] if adaptive else RESET_KEYS[mode]
  if mode == Mode.MVL:
    ctrl.fork = enabled(ctrl.CP) and params.get_bool("PbmMvlFork")
    if ctrl.fork and not adaptive:
      key, reset = "PbmMvlForkFactors", "PbmResetMvlFork"
  if params.get_bool(reset):
    # Consume only on the selected controller's next startup, after any writes from the old drive.
    params.remove(key)
    params.put_bool(reset, False, block=True)
    state = None
  else:
    try:
      state = params.get(key)
    except (ValueError, RuntimeError, TypeError, OverflowError, RecursionError):
      state = None

  if mode == Mode.STANDARD:
    ctrl.load_calibration(state)
    ctrl.learning = params.get_bool("PbmStandardLearn")
    return (lambda: params.put(key, ctrl.calibration())) if ctrl.learning else None

  vehicle = identity(ctrl.CP, mode)
  ctrl.adaptive = CrvAdaptive() if adaptive else None
  steering_vehicle = None
  if mode == Mode.MVL and ctrl.fork:
    if not angle_mode(ctrl.CP) and vehicle["vehicle"] is not None:
      steering_vehicle = dict(vehicle, learner="mvl-torque")
      ctrl.steer_angles = load_steering_stats(params, steering_vehicle)
    if not adaptive:
      vehicle["learner"] = "mvl-boston"
  if adaptive:
    vehicle["learner"] = "pbm-adaptive"
    # Without a VIN, use session-only calibration to avoid transferring factors between vehicles.
    if vehicle["vehicle"] is None:
      return None
  values = state.get("factors") if isinstance(state, dict) else None
  if valid_factors(values, mode, adaptive) and state == record(vehicle, values):
    if adaptive:
      ctrl.adaptive.factors = values
    else:
      ctrl.set_factors(*values)

  def save():
    if steering_vehicle is not None:
      params.put("PbmMvlSteeringStats", record(steering_vehicle, ctrl.steer_angles))
    if adaptive:
      factors = ctrl.adaptive.factors
    elif mode == Mode.MVL:
      factors = [ctrl.gasfactor, ctrl.windfactor, ctrl.gasalpha]
    else:
      factors = [ctrl.bosch_gas_factor, ctrl.bosch_wind_factor]
    values = [float(v) for v in factors]
    if valid_factors(values, mode, adaptive):
      params.put(key, record(vehicle, values))

  return save
