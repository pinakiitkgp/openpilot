"""Civic gas cap 1600 with ECON off, 1200 otherwise. Evidence: unit tests only (static)."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_gas_learner as gl
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams

TICKS_PER_S = 50  # update() runs every other control frame
BP, V = [-0.2, 2.0], [0, 1200]
SLOPE = 1200 / 2.2


def _owner(car=CAR.HONDA_CIVIC_BOSCH):
  cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
  return BoschLongitudinal(cp, CarControllerParams(cp))


def _cs(v=20.0, **extra):
  return SimpleNamespace(out=SimpleNamespace(vEgo=v, aEgo=0.7, gasPressed=False, brakePressed=False), **extra)


FRESH_OFF = dict(econ_on=False, econ_fresh=True)
FRESH_ON = dict(econ_on=True, econ_fresh=True)
STALE = dict(econ_on=False, econ_fresh=False)


def _settle(c, cs, ticks=2 * TICKS_PER_S):
  for _ in range(ticks):
    c._civic_gas(3.0, cs)


def test_cap_per_econ_state():
  for extra, cap in ((FRESH_OFF, 1600), (FRESH_ON, 1200), (STALE, 1200), ({}, 1200)):
    c = _owner()
    cs = _cs(**extra)
    _settle(c, cs)
    assert c._civic_gas(3.0, cs) == pytest.approx(cap), extra


def test_table_is_unchanged_and_mapping_below_1200_is_identical():
  c = _owner()
  assert c.params.BOSCH_GAS_LOOKUP_BP == BP and c.params.BOSCH_GAS_LOOKUP_V == V
  cs = _cs(**FRESH_OFF)
  _settle(c, cs)
  for x in np.linspace(-1.0, 2.0, 301):  # every request that mapped to <= 1200 before
    assert c._civic_gas(float(x), cs) == pytest.approx(float(np.interp(x, BP, V)))
  # above the old saturation point the same slope continues: 1600 is reached at 2.0 + 400 / (1200 / 2.2)
  x1600 = 2.0 + 400 / SLOPE
  assert x1600 == pytest.approx(2.7333, abs=1e-4)
  assert c._civic_gas(2.3, cs) == pytest.approx(1200 + SLOPE * 0.3)
  assert c._civic_gas(x1600, cs) == pytest.approx(1600)
  assert c._civic_gas(9.0, cs) == pytest.approx(1600)


def test_ramp_between_caps_takes_one_second_without_a_step():
  c = _owner()
  seen = [c._civic_gas(3.0, _cs(**FRESH_OFF)) for _ in range(TICKS_PER_S + 5)]
  assert seen[0] == pytest.approx(1208) and seen[TICKS_PER_S - 1] == pytest.approx(1600) and seen[-1] == pytest.approx(1600)
  assert max(b - a for a, b in zip(seen, seen[1:])) <= 8.0 + 1e-9 and all(b >= a for a, b in zip(seen, seen[1:]))
  down = [c._civic_gas(3.0, _cs(**FRESH_ON)) for _ in range(TICKS_PER_S + 5)]
  assert down[0] == pytest.approx(1200) and down[-1] == pytest.approx(1200)  # drops at once


def test_stale_econ_drops_back_to_1200():
  c = _owner()
  _settle(c, _cs(**FRESH_OFF))
  assert c._civic_gas(3.0, _cs(**FRESH_OFF)) == pytest.approx(1600)
  _settle(c, _cs(**STALE))
  assert c._civic_gas(3.0, _cs(**STALE)) == pytest.approx(1200)


def test_other_cars_keep_their_table_cap():
  c = _owner(CAR.HONDA_CRV_5G)
  cs = _cs(**FRESH_OFF)
  _settle(c, cs)
  assert c.gas_cap == c.gas_cap_hi == c.params.BOSCH_GAS_LOOKUP_V[-1]


def test_update_end_to_end_peaks_at_cap_and_learner_still_runs():
  flat = gl.CIVIC_PITCH_BIAS
  for extra, cap in ((FRESH_OFF, 1600), (FRESH_ON, 1200)):
    c = _owner()
    cc = structs.CarControl(longActive=True)
    cc.actuators.longControlState = "pid"
    peak = 0.0
    f0 = c.civic_learner.gasfactor
    for _ in range(4 * TICKS_PER_S):
      c.pitch = flat
      _, gas, _, _ = c.update(cc, _cs(**extra), 3.0)  # a request far above the old table top
      peak = max(peak, gas)
    assert peak == pytest.approx(cap, abs=1.0), extra
    assert c.civic_learner.gasfactor <= f0 + 1e-9  # the table is saturated at accel 3.0: the factor may not rise (freeze at BOSCH_ACCEL_MAX)


def _gas(c, v, extra=FRESH_OFF, ticks=2 * TICKS_PER_S):
  cs = _cs(v, **extra)
  for _ in range(ticks):
    g = c._civic_gas(3.0, cs)
  return g


def test_standstill_and_launch_stay_at_1200_with_econ_off():
  c = _owner()
  for v in (0.0, 1.64, 3.0, 4.5):  # 4.5 is not "above" 4.5
    assert _gas(c, v) == pytest.approx(1200), v


def test_above_4_5_ramps_to_1600_in_one_second():
  c = _owner()
  seen = [c._civic_gas(3.0, _cs(4.6, **FRESH_OFF)) for _ in range(TICKS_PER_S + 5)]
  assert seen[0] == pytest.approx(1208) and seen[-1] == pytest.approx(1600)
  assert max(b - a for a, b in zip(seen, seen[1:])) <= 8.0 + 1e-9


def test_hysteresis_band_holds_state():
  c = _owner()
  assert _gas(c, 3.0) == pytest.approx(1200)   # slow, entering the band from below: stays 1200
  assert _gas(c, 4.0) == pytest.approx(1200)
  assert _gas(c, 5.0) == pytest.approx(1600)
  assert _gas(c, 4.0) == pytest.approx(1600)   # inside the band, coming from fast: stays 1600
  assert _gas(c, 3.5) == pytest.approx(1600)   # 3.5 is not "below" 3.5


def test_dropping_below_3_5_ramps_back_to_1200():
  c = _owner()
  _gas(c, 8.0)
  cs = _cs(3.4, **FRESH_OFF)
  down = [c._civic_gas(3.0, cs) for _ in range(TICKS_PER_S + 5)]
  assert down[0] == pytest.approx(1200) and down[-1] == pytest.approx(1200)  # drops at once


def test_econ_on_or_stale_stay_1200_at_any_speed():
  for extra in (FRESH_ON, STALE, {}):
    for v in (0.0, 10.0, 30.0):
      assert _gas(_owner(), v, extra) == pytest.approx(1200), (extra, v)


def test_cap_steps_down_at_once_when_econ_flips_on_or_speed_falls():
  c = _owner()
  _gas(c, 20.0)
  assert c.gas_cap == pytest.approx(1600)
  assert c._civic_gas(3.0, _cs(20.0, **FRESH_ON)) <= 1200 + 1e-9  # first tick after ECON on
  c = _owner()
  _gas(c, 20.0)
  assert c._civic_gas(3.0, _cs(3.4, **FRESH_OFF)) <= 1200 + 1e-9  # first tick below 3.5 m/s


def test_econ_flip_on_above_4_5_ms_drops_at_once_and_stays():
  c = _owner()
  _gas(c, 5.0)
  assert c.gas_cap == pytest.approx(1600)
  cs = _cs(5.0, **FRESH_ON)
  for _ in range(20):
    assert c._civic_gas(3.0, cs) <= 1200 + 1e-9


def test_nan_v_ego_leaves_state_and_does_not_raise():
  c = _owner()
  _gas(c, 20.0)
  fast, cap = c.gas_cap_fast, c.gas_cap
  out = c._civic_gas(3.0, _cs(float("nan"), **FRESH_OFF))
  assert c.gas_cap_fast == fast and c.gas_cap == pytest.approx(cap) and out <= 2000


def test_output_never_above_2000_for_huge_lookup():
  c = _owner()
  _gas(c, 20.0)
  for x in (3.0, 50.0, 1e9, float("inf")):
    assert c._civic_gas(x, _cs(20.0, **FRESH_OFF)) <= 2000
