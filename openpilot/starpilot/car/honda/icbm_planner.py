"""ICBM planner seam: on Honda Bosch stock ACC, plannerd plans as if openpilot owned longitudinal control, so the
car's speed controllers (curve, stops, SLC, leads) all shape the plan; ICBM then walks the dash set speed to it.
Only plannerd's own view changes; card, controlsd and the car interface keep the real CP (olc False)."""

from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.starpilot.car.honda.icbm_caller import eligible, requested


def icbm_active(CP, is_requested) -> bool:
  """The one ICBM predicate (card, plannerd, planner selection, UI): requested, eligible, and a car that actually drives."""
  try:
    return bool(is_requested and eligible(CP) and not CP.passive and not CP.dashcamOnly and not CP.notCar)
  except (AttributeError, TypeError):
    return False


def icbm_planner_active(CP, params) -> bool:
  return icbm_active(CP, requested(params))


def planner_cp(CP):
  """Copy for plannerd only; never written back to Params. CP may be a reader (plannerd) or a builder (card's CI.CP
  after a fresh fingerprint); builders have no as_builder(), and that AttributeError crashed card at startup."""
  if hasattr(CP, 'as_reader'):  # capnp builder
    cp = CP.as_reader().as_builder()
  elif hasattr(CP, 'as_builder'):  # capnp reader
    cp = CP.as_builder()
  else:  # opendbc structs dataclass
    import copy
    cp = copy.deepcopy(CP)
  cp.openpilotLongitudinalControl = True
  return cp


def _long_active(sm) -> bool:
  # mirrors controlsd's CC.longActive with olc -> ICBM (driver gas/brake or no engagement = off)
  cs = sm['carState']
  return bool(sm['selfdriveState'].enabled and cs.cruiseState.enabled and not cs.gasPressed and not cs.brakePressed)


class IcbmSubMaster:
  """Passes everything through except carControl.longActive and controlsState.longControlState."""
  def __init__(self, sm):
    self._sm = sm
    self._cache = {}  # key -> (source objects, copy); rebuilt when the source message object changes

  def __getattr__(self, name):
    return getattr(self._sm, name)

  def __getitem__(self, key):
    if key not in ('carControl', 'controlsState'):
      return self._sm[key]
    src = (self._sm[key], self._sm['selfdriveState'], self._sm['carState'])
    hit = self._cache.get(key)
    if hit is not None and all(a is b for a, b in zip(hit[0], src, strict=True)):
      return hit[1]
    msg = src[0].as_builder()
    active = _long_active(self._sm)
    if key == 'carControl':
      msg.longActive = active
    else:
      msg.longControlState = LongCtrlState.pid if active else LongCtrlState.off
    self._cache[key] = (src, msg)
    return msg

