import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.carstate import CarState
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC


def vehicle_speed(identity, wheel_kph, transmission_kph, cluster_mph):
  cp = CarInterface.get_non_essential_params(identity)
  cs = CarState(cp)
  parsers = cs.get_can_parsers(cp)
  cs.update(parsers)  # Register the signals before feeding CAN, as CarInterface does at startup.
  pt = parsers[Bus.pt]
  packer = CANPacker(DBC[identity][Bus.pt])
  frames = [
    packer.make_can_msg("WHEEL_SPEEDS", pt.bus, {f"WHEEL_SPEED_{wheel}": wheel_kph for wheel in ("FL", "FR", "RL", "RR")}),
    packer.make_can_msg("ENGINE_DATA", pt.bus, {"XMISSION_SPEED": transmission_kph}),
    packer.make_can_msg("CAR_SPEED", pt.bus, {"IMPERIAL_UNIT": 1, "ROUGH_CAR_SPEED_2": cluster_mph}),
  ]
  pt.update([(1_000_000_000, frames)])
  return cs.update(parsers)


def test_crv_highway_wheel_speed_uses_the_existing_calibration():
  # Approximate CAN readings from route 000000ad, where GPS and the cluster read 75 mph.
  cs = vehicle_speed(CAR.HONDA_CRV_5G, wheel_kph=117.70, transmission_kph=0., cluster_mph=75)
  assert cs.vEgoRaw * CV.MS_TO_MPH == pytest.approx(75., abs=0.1)
  assert cs.vEgo == pytest.approx(cs.vEgoRaw)
  assert cs.vEgoCluster * CV.MS_TO_MPH == pytest.approx(75.)


@pytest.mark.parametrize("speed_kph", (0., 3., 14.4))
def test_crv_transmission_and_blended_speeds_are_scaled_once(speed_kph):
  cs = vehicle_speed(CAR.HONDA_CRV_5G, speed_kph, speed_kph, 0)
  assert cs.vEgoRaw == pytest.approx(speed_kph * CV.KPH_TO_MS * 1.025)
  assert cs.standstill == (speed_kph == 0.)


def test_civic_wheel_speed_is_unchanged():
  cs = vehicle_speed(CAR.HONDA_CIVIC_BOSCH, wheel_kph=117.70, transmission_kph=0., cluster_mph=75)
  assert cs.vEgoRaw == pytest.approx(117.70 * CV.KPH_TO_MS)
