"""AnglePTM timing. Only timed action models can override the lateral horizon."""
from opendbc.car.honda.meps.angle_mode import angle_mode


def lateral_smooth_seconds(CP, default: float) -> float:
  return 0.1 if angle_mode(CP) else default


KEY = "HondaAngleLookaheadMs"
VALID_MS = range(5, 401, 5)


def angle_manual_lookahead(params, CP) -> float | None:
  """Final lateral action horizon in seconds, or None to retain the runner's timing."""
  if not angle_mode(CP):
    return None
  try:
    ms = params.get(KEY, return_default=True)
  except Exception:   # a params library built before this key: the setting does not exist, so it is off
    return None
  return ms / 1000 if type(ms) is int and ms in VALID_MS else None


def timed_action_head(model) -> bool:
  """The model outputs an action and takes an action_t input (bundled, catalog and Jetlink runners alike)."""
  inputs = getattr(model, "numpy_inputs", None)
  if inputs is None:
    inputs = getattr(model, "npy", {})
  return "action_t" in inputs and any("action" in (getattr(model, key, None) or {})
                                      for key in ("output_slices", "vision_output_slices", "policy_output_slices"))


def lateral_model_times(manual: float | None, timed_head: bool, lat_delay: float,
                        frame_delay: float, action_delay: float) -> tuple[float, float]:
  """(lateral delay for lateral_control_params and model.lat_delay, action_t lateral horizon) for this frame."""
  if manual is not None and timed_head:
    return manual, manual
  return lat_delay, lat_delay + frame_delay + action_delay
