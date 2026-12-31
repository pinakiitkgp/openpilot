"""PBM startup policy. No controller selection can turn on Alpha Long."""
from enum import IntEnum

from opendbc.car.honda.values import CAR, HondaFlags


class Mode(IntEnum):
  STAGING = 0
  STANDARD = 1
  MVL = 2
  BOSCH_A = 3


def supported(cp):
  return (cp is not None and cp.brand == "honda" and cp.carFingerprint == CAR.HONDA_CRV_5G
          and bool(cp.flags & HondaFlags.BOSCH)
          and not cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_ALT_RADAR))


def configure(cp, params):
  if not supported(cp):
    return
  cp.flags &= ~int(HondaFlags.PBM_LONG | HondaFlags.MVL_LONGITUDINAL | HondaFlags.PBM_ECON | HondaFlags.PBM_CURVE | HondaFlags.PBM_ACC_ONLY)
  mode = params.get("PbmLongMode", 0)
  if type(mode) is not int or mode not in tuple(Mode):
    mode = Mode.STAGING
  # Radar reception is independent of ACC ownership. Standard uses vision only.
  cp.radarUnavailable = not (params.get("PbmRadar") is True or
                             (cp.openpilotLongitudinalControl and mode == Mode.BOSCH_A))
  if not cp.openpilotLongitudinalControl or mode == Mode.STAGING:
    return
  cp.longitudinalActuatorDelay = 0.25
  cp.flags |= HondaFlags.PBM_LONG.value
  if mode == Mode.MVL:
    cp.flags |= HondaFlags.MVL_LONGITUDINAL.value
  elif mode == Mode.STANDARD:
    cp.radarUnavailable = True
  if params.get("PbmEcon") is True:
    cp.flags |= HondaFlags.PBM_ECON.value
  if params.get("PbmAccOnly") is True:
    cp.flags |= HondaFlags.PBM_ACC_ONLY.value
  if params.get("PbmCurve") is True:
    cp.flags |= HondaFlags.PBM_CURVE.value


def eligible(cp):
  return supported(cp) and cp.openpilotLongitudinalControl and not (cp.passive or cp.dashcamOnly or cp.notCar)


def enabled(cp):
  return eligible(cp) and bool(cp.flags & HondaFlags.PBM_LONG)


def standard_enabled(cp):
  return enabled(cp) and cp.radarUnavailable and not cp.flags & HondaFlags.MVL_LONGITUDINAL


def controller(cp, params):
  if not enabled(cp):
    return None
  if cp.flags & HondaFlags.MVL_LONGITUDINAL:
    from opendbc.car.honda.mvl_crv import MvlCrv
    return MvlCrv(cp, params)
  if not cp.radarUnavailable:
    from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal, star7_params
    return BoschLongitudinal(cp, star7_params(cp, params))
  from opendbc.car.honda.standard_longitudinal import StandardLongitudinal
  return StandardLongitudinal(cp, params)
