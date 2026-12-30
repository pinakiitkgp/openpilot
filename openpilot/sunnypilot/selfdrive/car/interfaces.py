"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import Any

from opendbc.car import structs
from opendbc.car.honda.meps.angle_mode import angle_mode
from opendbc.car.honda.meps.modified_eps import ModifiedEpsSettings
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers import get_nn_model_path
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import set_speed_limit_assist_availability

from openpilot.sunnypilot.sunnylink.statsd import STATSLOGSP


def _enforce_torque_lateral_control(CP: structs.CarParams, params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  if CP.steerControlType == structs.CarParams.SteerControlType.torque:
    enabled = params.get_bool("EnforceTorqueControl")

  return enabled


def _initialize_neural_network_lateral_control(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                                               params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  nnlc_model_path, nnlc_model_name, exact_match = get_nn_model_path(CP)

  if nnlc_model_name == "MOCK":
    cloudlog.error({"nnlc event": "car doesn't match any Neural Network model"})

  if nnlc_model_name != "MOCK" and CP.steerControlType == structs.CarParams.SteerControlType.torque:
    enabled = params.get_bool("NeuralNetworkLateralControl")

  CP_SP.neuralNetworkLateralControl.model.path = nnlc_model_path
  CP_SP.neuralNetworkLateralControl.model.name = nnlc_model_name
  CP_SP.neuralNetworkLateralControl.fuzzyFingerprint = not exact_match

  return enabled


def _initialize_intelligent_cruise_button_management(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  icbm_enabled = params.get_bool("IntelligentCruiseButtonManagement")
  if icbm_enabled and CP_SP.intelligentCruiseButtonManagementAvailable and not CP.openpilotLongitudinalControl:
    CP_SP.pcmCruiseSpeed = False


def _initialize_torque_lateral_control(CI: CarInterfaceBase, CP: structs.CarParams, enforce_torque: bool, nnlc_enabled: bool) -> None:
  if nnlc_enabled or enforce_torque:
    CI.configure_torque_tune(CP.carFingerprint, CP.lateralTuning)


def _cleanup_unsupported_params(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  if params.get_bool("LateralJerkTorqueController") and params.get_bool("NeuralNetworkLateralControl"):
    cloudlog.warning("LateralJerkTorqueController and NeuralNetworkLateralControl both enabled, disabling both")
    params.put_bool("LateralJerkTorqueController", False, block=True)
    params.put_bool("NeuralNetworkLateralControl", False, block=True)

  if CP.steerControlType != structs.CarParams.SteerControlType.torque:
    cloudlog.warning("SteerControlType is not torque, cleaning up params")
    params.remove("NeuralNetworkLateralControl")
    params.remove("EnforceTorqueControl")
    params.remove("LateralJerkTorqueController")

  if not CP_SP.intelligentCruiseButtonManagementAvailable or CP.openpilotLongitudinalControl:
    cloudlog.warning("ICBM not available or openpilot Longitudinal Control enabled, cleaning up params")
    params.remove("IntelligentCruiseButtonManagement")

  if not CP.openpilotLongitudinalControl and CP_SP.pcmCruiseSpeed:
    cloudlog.warning("openpilot Longitudinal Control and ICBM not available, cleaning up params")
    params.remove("CustomAccIncrementsEnabled")
    params.remove("SmartCruiseControlVision")
    params.remove("SmartCruiseControlMap")

  set_speed_limit_assist_availability(CP, CP_SP, params)


def honda_setting(params, key: str, default: int, maximum: int) -> int:
  try:
    value = params.get(key, return_default=True)
  except (ValueError, RuntimeError, TypeError, OverflowError):
    return default
  return min(value, maximum) if type(value) is int and value >= 0 else default


def setup_pbm_learning(ctrl, params):
  from opendbc.car.honda.standard_longitudinal import StandardLongitudinal

  if isinstance(ctrl, StandardLongitudinal):
    # Keep the complete versioned record in one atomic parameter. Standard reuses
    # the last calibration and only updates it if learning was explicitly enabled.
    key = "PbmStandardFactors"
    try:
      ctrl.load_calibration(params.get(key))
    except (ValueError, RuntimeError, TypeError, OverflowError):
      pass
    ctrl.learning = params.get_bool("PbmStandardLearn")
    return (lambda: params.put(key, ctrl.calibration())) if ctrl.learning else None

  # Separate records prevent one controller's calibration leaking into the other.
  mvl = hasattr(ctrl, "gasalpha")
  key = "PbmMvlFactors" if mvl else "PbmBoschFactors"
  try:
    state = params.get(key)
  except (ValueError, RuntimeError, TypeError):
    state = None
  limits = [(0.01 if mvl else 0.1, 3.), (0.1, 3.)] + ([(0., 0.4)] if mvl else [])
  if isinstance(state, list) and len(state) == len(limits) and all(
      type(x) in (int, float) and lo <= x <= hi for x, (lo, hi) in zip(state, limits, strict=True)):
    ctrl.set_factors(*state)

  def save():
    values = [ctrl.gasfactor, ctrl.windfactor, ctrl.gasalpha] if mvl else [ctrl.bosch_gas_factor, ctrl.bosch_wind_factor]
    params.put(key, [float(v) for v in values])

  return save


def setup_interfaces(CI: CarInterfaceBase, params: Params | None = None) -> None:
  if getattr(CI.CC, "pbm_controller", None) is not None:
    params = params if params is not None else Params()
    CI.CC.save_pbm_factors = setup_pbm_learning(CI.CC.pbm_controller, params)
  if angle_mode(CI.CP) and CI.CC is not None:
    params = params if params is not None else Params()
    CI.CC.angle_settings = ModifiedEpsSettings(
      min_steer_speed_mph=honda_setting(params, "HondaMinSteerSpeed", 1, 45),
      angle_rate_limit_deg_s=honda_setting(params, "HondaEpsAngleRateLimit", 170, 170),
    )
  enforce_torque = _enforce_torque_lateral_control(CI.CP, params)
  nnlc_enabled = _initialize_neural_network_lateral_control(CI.CP, CI.CP_SP, params)
  _initialize_intelligent_cruise_button_management(CI.CP, CI.CP_SP, params)
  _initialize_torque_lateral_control(CI, CI.CP, enforce_torque, nnlc_enabled)
  _cleanup_unsupported_params(CI.CP, CI.CP_SP)

  try:
    STATSLOGSP.raw('sunnypilot.car_params', CI.CP.to_dict())
  except RuntimeError:
    pass  # to_dict fails on macOS due to library issues.
  # STATSLOGSP.raw('sunnypilot_params.car_params_sp', CP_SP.to_dict()) # https://github.com/sunnypilot/opendbc/pull/361


def initialize_params(params) -> list[dict[str, Any]]:
  keys: list = ["HondaMepsAngleMode", "PbmLongMode", "PbmRadar", "PbmEcon", "PbmCurve", "PbmAccOnly"]

  # hyundai
  keys.extend([
    "HyundaiLongitudinalTuning",
  ])

  # subaru
  keys.extend([
    "SubaruStopAndGo",
    "SubaruStopAndGoManualParkingBrake",
  ])

  # tesla
  keys.extend([
    "TeslaCoopSteering",
    "TeslaMadsScreenButton",
  ])

  # toyota
  keys.extend([
    "ToyotaEnforceStockLongitudinal",
    "ToyotaStopAndGoHack",
    "ToyotaEnhancedBsm",
    "ToyotaTSS2Smooth",
  ])

  return [{k: params.get(k, return_default=True)} for k in keys]
