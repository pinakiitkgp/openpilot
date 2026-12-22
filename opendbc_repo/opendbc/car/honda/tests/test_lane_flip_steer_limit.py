"""Cluster lanes go hollow while the learned wire bound holds the steer torque (ported from mvl-boston/opendbc c950f161).

Stock-torque Honda with the steer learner attached only; learner off keeps today's lanes (solid while steering).
"""
from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.lateral_model import HondaLateralModel
from opendbc.car.honda.values import CAR, DBC, HondaFlags

IDENTITY = CAR.HONDA_CIVIC_BOSCH   # Bosch camera path: the one that takes lanes_active


def _ci(learner, identity=IDENTITY):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False)
  cp.lateralTuning.init("torque")   # Civic Bosch is PID-tuned; the lanes_active path needs a Bosch camera car
  cp.lateralTuning.torque.latAccelFactor = 2.0
  ci = CarInterface(cp)
  ci.update([])
  if learner:
    ci.CC.lat_model = HondaLateralModel(cp.lateralTuning.torque.latAccelFactor, lambda key: None)
  return ci


def _run(ci, torque, ticks=200, identity=IDENTITY):
  """Drive ``ticks`` frames at the requested torque; return (solid lanes, apply_torque) at the last HUD frame."""
  state = structs.CarState(vEgo=30.0)
  state.cruiseState.available = True
  ci.CS.out = state
  ci.CS.steer_control_active = True   # the EPS reports it is reacting (a real car's STEER_CONTROL_ACTIVE once torque flows)
  solid = apply_torque = None
  for tick in range(ticks):
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = torque
    cc.actuators.curvature = 0.0
    actuators, frames = ci.apply(cc.as_reader(), 10_000_000_000 + tick * 10_000_000)
    if tick % 10 == 0:
      name = "LKAS_HUD_A" if ci.CP.flags & HondaFlags.BOSCH_EXT_HUD and not ci.CP.openpilotLongitudinalControl else "LKAS_HUD"
      decoder = CANParser(DBC[identity][Bus.pt], [(name, 10)], ci.CC.CAN.lkas)
      assert decoder.update([(10_000_000_000, frames)])
      solid = bool(decoder.vl[name]["SOLID_LANES"])
      apply_torque = actuators.torqueOutputCan
  return solid, apply_torque


def test_lanes_solid_below_the_learned_limit():
  ci = _ci(learner=True)
  solid, apply_torque = _run(ci, 0.1)
  limit = int(ci.CC.steer_limit * ci.CC.params.STEER_MAX)
  assert 0 < abs(apply_torque) < limit
  assert solid


def test_lanes_hollow_at_the_learned_limit():
  ci = _ci(learner=True)
  solid, apply_torque = _run(ci, 1.0)
  limit = int(ci.CC.steer_limit * ci.CC.params.STEER_MAX)
  assert abs(apply_torque) >= limit > 0
  assert not solid


def test_learner_off_lanes_stay_solid_at_the_same_torque():
  ci = _ci(learner=False)
  assert ci.CC.lat_model is None
  solid, _ = _run(ci, 1.0)
  assert solid


def test_alt_radar_odyssey_lanes_hollow_at_the_limit():
  """A real learner car (ALT_RADAR HUD branch): solid below the limit, hollow at it, solid with the learner off."""
  car = CAR.HONDA_ODYSSEY_5G_MMR
  ci = _ci(True, car)
  solid, apply_torque = _run(ci, 0.1, identity=car)
  assert 0 < abs(apply_torque) < int(ci.CC.steer_limit * ci.CC.params.STEER_MAX)
  assert solid
  ci = _ci(True, car)
  solid, apply_torque = _run(ci, 1.0, identity=car)
  assert abs(apply_torque) >= int(ci.CC.steer_limit * ci.CC.params.STEER_MAX) > 0
  assert not solid
  ci = _ci(False, car)
  assert _run(ci, 1.0, identity=car)[0]
