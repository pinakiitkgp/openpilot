"""The controller and Panda require raw motion even while the speed estimator is interpolating."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_gas_alpha
from opendbc.car.honda.carstate import CarState
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC


@pytest.mark.parametrize("active,accel", [(True, -1.5), (True, 0.0), (True, 0.0005), (True, 0.001), (False, -1.5)])
def test_raw_motion_is_independent_of_zero_speed_prediction(active, accel, tmp_path, monkeypatch):
  monkeypatch.setenv(bosch_gas_alpha.PATH_ENV, str(tmp_path / "alpha.json"))
  cp = CarInterface.get_params(CAR.HONDA_INSIGHT, gen_empty_fingerprint(), [], True, False, False)
  ci = CarInterface(cp)
  assert isinstance(ci.CS, CarState)
  packer = CANPacker(DBC[CAR.HONDA_INSIGHT][Bus.pt])
  bus = CanBus(cp).pt

  def measure(tick, speed_kph, wheel_kph):
    frames = [
      packer.make_can_msg("ENGINE_DATA", bus, {"XMISSION_SPEED": speed_kph}),
      packer.make_can_msg("WHEEL_SPEEDS", bus, {f"WHEEL_SPEED_{w}": wheel_kph for w in ("FL", "FR", "RL", "RR")}),
    ]
    return ci.update([(tick * 10_000_000, frames)])

  assert ci.CS.lowspeed_source == 0.0
  assert measure(1, 0.0, 0.0).standstill
  before_snap = measure(2, 1.8, 1.8)
  assert ci.CS.lowspeed_source == pytest.approx(1.8)
  assert not before_snap.standstill
  previous = before_snap.vEgoRaw
  assert previous > 0.4
  command = structs.CarControl(enabled=active, longActive=active)
  command.actuators.accel = accel
  ci.apply(command.as_reader(), 20_000_000)

  for tick in range(3, 43):
    state = measure(tick, 0.0, 0.0)
    assert ci.CS.lowspeed_source == state.vEgoRaw == 0.0
    previous = max(previous + accel * DT_CTRL, 0.0) if active and accel < 1e-3 else 0.0
    assert ci.CS.v_ego_prev == pytest.approx(previous)
    assert state.standstill == (previous < 1e-5)
    ci.apply(command.as_reader(), tick * 10_000_000)

  # At road speed the blend trusts the wheels. They cannot substitute for transmission motion.
  assert measure(43, 0.0, 36.0).vEgoRaw > 9.0
  assert ci.CS.lowspeed_source == 0.0
