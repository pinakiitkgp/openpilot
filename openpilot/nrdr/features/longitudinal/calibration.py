"""Host-side storage for independent CR-V learners. No disk reads in the control loop."""
import hashlib
import json

from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.mvl_crv import MvlCrv
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.standard_longitudinal import StandardLongitudinal
from openpilot.nrdr.features.longitudinal.pbm_tuning import RESET_KEYS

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


def valid_factors(values, mode):
  limits = FACTOR_LIMITS[mode]
  return (isinstance(values, list) and len(values) == len(limits) and
          all(type(v) in (int, float) and lo <= v <= hi for v, (lo, hi) in zip(values, limits, strict=True)))


def setup_pbm_learning(ctrl, params):
  mode = {StandardLongitudinal: Mode.STANDARD, MvlCrv: Mode.MVL, BoschLongitudinal: Mode.BOSCH_A}[type(ctrl)]
  key = FACTOR_KEYS[mode]
  reset = RESET_KEYS[mode]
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
  values = state.get("factors") if isinstance(state, dict) else None
  if valid_factors(values, mode) and state == record(vehicle, values):
    ctrl.set_factors(*values)

  def save():
    factors = ([ctrl.gasfactor, ctrl.windfactor, ctrl.gasalpha] if mode == Mode.MVL
               else [ctrl.bosch_gas_factor, ctrl.bosch_wind_factor])
    values = [float(v) for v in factors]
    if valid_factors(values, mode):
      params.put(key, record(vehicle, values))

  return save
