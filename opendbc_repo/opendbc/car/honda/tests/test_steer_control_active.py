"""STEER_STATUS.STEER_CONTROL_ACTIVE (the EPS is reacting to steering messages): parsed where the DBC has it, request fallback
where it does not (the d_ext DBCs), and what the steering learner does with it (ported from mvl-boston/opendbc carstate/carcontroller)."""
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.lateral_model import DEFAULT_LAT_ACCEL_FACTOR, HondaLateralModel
from opendbc.car.honda.values import CAR, DBC

NO_EPS_BIT = (CAR.HONDA_ACCORD_9G, CAR.ACURA_MDX_3G, CAR.ACURA_TLX_1G)   # the *_ext DBCs (_steering_control_d_ext)


def dbc_has_bit(car):
  parser = CANParser(DBC[car][Bus.pt], [("STEER_STATUS", 50)], 0)
  return "STEER_CONTROL_ACTIVE" in parser.vl["STEER_STATUS"]


def test_only_the_ext_dbcs_lack_the_eps_bit():
  lacking = {car for car in DBC if Bus.pt in DBC[car] and not dbc_has_bit(car)}
  assert lacking == set(NO_EPS_BIT)
  assert CAR.HONDA_ODYSSEY_5G_MMR not in lacking and CAR.ACURA_RDX_3G not in lacking and CAR.HONDA_CIVIC_BOSCH not in lacking


@pytest.mark.parametrize("car", [CAR.HONDA_ODYSSEY_5G_MMR, CAR.ACURA_RDX_3G, CAR.HONDA_CIVIC_BOSCH])
def test_bit_round_trips_through_the_dbc(car):
  packer = CANPacker(DBC[car][Bus.pt])
  parser = CANParser(DBC[car][Bus.pt], [("STEER_STATUS", 50)], 0)
  for value in (1, 0):
    msg = packer.make_can_msg("STEER_STATUS", 0, {"STEER_CONTROL_ACTIVE": value})
    assert parser.update([(10_000_000_000 + value, [msg])])
    assert parser.vl["STEER_STATUS"]["STEER_CONTROL_ACTIVE"] == value


def learner_interface(car=CAR.HONDA_CITY_7G):
  cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  ci.update([])
  assert ci.CS.steer_control_from_eps == (car not in NO_EPS_BIT)   # even an empty parse sees whether the DBC has the signal
  ci.CS.out = structs.CarState(vEgo=20.0)
  ci.CC.lat_model = HondaLateralModel(DEFAULT_LAT_ACCEL_FACTOR, {}.get)
  return ci


def drive(ci, frames=30):
  cc = structs.CarControl(enabled=True, latActive=True)
  cc.actuators.torque = 0.3
  cc.actuators.curvature = 0.01
  t = 10_000_000_000
  for _ in range(frames):
    ci.apply(cc.as_reader(), t)
    t += 10_000_000


def test_eps_bit_off_keeps_ramping_the_wire():
  ci = learner_interface()
  ci.CS.steer_control_from_eps, ci.CS.steer_control_active = True, False
  drive(ci)
  on = learner_interface()
  on.CS.steer_control_from_eps, on.CS.steer_control_active = True, True
  drive(on)
  assert ci.CC.last_torque != 0.0 and ci.CC.steer_torque != 0.0
  assert abs(ci.CC.last_torque) == pytest.approx(abs(on.CC.last_torque), rel=0.5)   # not stuck re-ramping from 0
  assert ci.CS.steer_control_active is False   # the EPS's word, not overwritten by the request


def test_eps_bit_on_keeps_last_torque_and_is_not_overwritten():
  ci = learner_interface()
  ci.CS.steer_control_from_eps, ci.CS.steer_control_active = True, True
  drive(ci)
  assert ci.CC.last_torque != 0.0
  assert ci.CS.steer_control_active is True


@pytest.mark.parametrize("car", NO_EPS_BIT)
def test_no_eps_bit_falls_back_to_faults_and_the_request(car):
  ci = learner_interface(car)
  assert ci.CS.steer_control_from_eps is False
  drive(ci)
  assert ci.CC.last_torque != 0.0 and ci.CS.steer_control_active is True   # request stands in
  ci.CS.out.steerFaultTemporary = True
  drive(ci, 5)
  assert ci.CC.last_torque == 0.0   # a steering fault still zeroes the wire


def test_learner_not_attached_ignores_the_bit():
  cp = CarInterface.get_params(CAR.HONDA_CITY_7G, gen_empty_fingerprint(), [], False, False, False)
  ref, bit_off = CarInterface(cp), CarInterface(cp)
  out = []
  for ci, from_eps in ((ref, False), (bit_off, True)):
    ci.update([])
    ci.CS.out = structs.CarState(vEgo=20.0)
    ci.CS.steer_control_from_eps, ci.CS.steer_control_active = from_eps, False
    drive(ci)
    out.append(ci.CC.last_torque)
  assert out[0] == out[1] != 0.0


def test_torqued_factor_source_is_polled_about_once_a_second():
  from opendbc.car.honda.lateral_model import GAIN_BINS_MPH, GAIN_TORQUED_ANCHOR_MPH, TORQUED_ANCHOR_STEP
  idx = GAIN_BINS_MPH.index(GAIN_TORQUED_ANCHOR_MPH)
  ci = learner_interface()
  calls = []
  ci.CC.torqued_factor_source = lambda: calls.append(1) or DEFAULT_LAT_ACCEL_FACTOR + 1.0
  drive(ci, 250)
  assert len(calls) == 2   # frames 50 and 150 of the 100 Hz loop (250 calls are frames 0..249)
  assert abs(ci.CC.lat_model.gains[idx] - (DEFAULT_LAT_ACCEL_FACTOR + 2 * TORQUED_ANCHOR_STEP)) < 1e-9
