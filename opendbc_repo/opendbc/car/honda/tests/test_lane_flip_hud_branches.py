"""hondacan.create_lkas_hud: SOLID_LANES drops at steer_maxed=True while steering, on every HUD branch
(ported from mvl-boston/opendbc c950f161). steer_maxed=False leaves every branch as it was."""
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda import hondacan
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC

BRANCHES = {
  "alt_radar": CAR.HONDA_ODYSSEY_5G_MMR,
  "radarless": CAR.HONDA_CITY_7G,
  "canfd": CAR.HONDA_CRV_6G,
  "nidec": CAR.HONDA_ACCORD_9G,
}
LKAS_PROBLEM = {"LKAS_PROBLEM": 0}


def _msgs(car, lat_active, lanes_visible=True, **kw):
  cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  hud = structs.CarControl.HUDControl(lanesVisible=lanes_visible)
  return hondacan.create_lkas_hud(CANPacker(DBC[car][Bus.pt]), 0, cp, hud, lat_active, True, False, LKAS_PROBLEM, **kw)


def _solid(car, msgs):
  for name in ("LKAS_HUD", "LKAS_HUD_A"):
    try:
      parser = CANParser(DBC[car][Bus.pt], [(name, 10)], 0)
    except Exception:
      continue
    if parser.update([(1, msgs)]) and parser.vl[name]["SOLID_LANES"] is not None and parser.vl[name]:
      return bool(parser.vl[name]["SOLID_LANES"])
  raise AssertionError("no LKAS HUD decoded")


@pytest.mark.parametrize("name", list(BRANCHES))
def test_solid_drops_at_the_limit_while_steering(name):
  car = BRANCHES[name]
  assert _solid(car, _msgs(car, True, steer_maxed=False))
  assert not _solid(car, _msgs(car, True, steer_maxed=True))


@pytest.mark.parametrize("name", list(BRANCHES))
def test_not_steering_is_unchanged_by_steer_maxed(name):
  car = BRANCHES[name]
  assert _msgs(car, False, steer_maxed=True) == _msgs(car, False, steer_maxed=False)


def test_plain_bosch_takes_the_flip_through_lanes_active():
  car = CAR.HONDA_CIVIC_BOSCH
  assert _solid(car, _msgs(car, True, lanes_active=True))
  assert not _solid(car, _msgs(car, True, lanes_active=False))
  # steer_maxed is not applied a second time here: carcontroller already folds it into lanes_active
  assert _msgs(car, True, lanes_active=True, steer_maxed=True) == _msgs(car, True, lanes_active=True)


@pytest.mark.parametrize("car", [*BRANCHES.values(), CAR.HONDA_CIVIC_BOSCH])
@pytest.mark.parametrize("lat_active", [False, True])
@pytest.mark.parametrize("lanes_visible", [False, True])
def test_steer_maxed_false_is_bit_identical(car, lat_active, lanes_visible):
  assert _msgs(car, lat_active, lanes_visible) == _msgs(car, lat_active, lanes_visible, steer_maxed=False)
