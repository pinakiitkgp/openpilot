import math
from types import SimpleNamespace

import pytest

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_gas_learner as gl
from opendbc.car.honda import crv_gas_learner as crv_gl
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams

FLAT = gl.CIVIC_PITCH_BIAS


def owner(identity=CAR.HONDA_CIVIC_BOSCH):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  return BoschLongitudinal(cp, CarControllerParams(cp))


def inputs(speed=20.0, measured=0.0, active=True, state="pid", gas=False, brake=False, steer=0.0):
  cc = structs.CarControl(longActive=active)
  cc.actuators.longControlState = state
  cs = SimpleNamespace(out=SimpleNamespace(vEgo=speed, aEgo=measured, gasPressed=gas, brakePressed=brake, steeringAngleDeg=steer))
  return cc, cs


def drive(controller, accels, measured, pitch=FLAT, speed=20.0, steer=0.0):
  controller.pitch = pitch
  for a in accels:
    cc, cs = inputs(speed=speed, measured=measured, steer=steer)
    controller.update(cc, cs, a)


def test_only_civic_bosch_and_crv_get_the_lagged_learner():
  civic = owner(CAR.HONDA_CIVIC_BOSCH)
  assert civic.civic_learner is not None and civic.crv_learner is None
  assert civic.learner_version == gl.LEARN_VERSION

  crv = owner(CAR.HONDA_CRV_5G)
  assert crv.crv_learner is not None and crv.civic_learner is None
  assert crv.learner_version == crv_gl.CRV_LEARN_VERSION
  assert crv.crv_learner.pitch_bias == crv_gl.CRV_PITCH_BIAS

  for car in (CAR.HONDA_ACCORD, CAR.HONDA_INSIGHT):
    other = owner(car)
    assert other.civic_learner is None and other.crv_learner is None and other.learner_version is None
    other.set_factors(0.01, 5.0)  # the shared learner keeps its own range
    assert (other.bosch_gas_factor, other.bosch_wind_factor) == (0.01, 5.0)


def test_civic_saved_factors_use_the_ns_range():
  c = owner()
  c.set_factors(3.0, 0.1)
  assert (c.bosch_gas_factor, c.bosch_wind_factor) == (gl.HARD_HI, gl.HARD_LO)
  assert c.civic_learner.gasfactor == gl.HARD_HI  # applied factor starts at the saved value, no transient
  c.set_factors(float("nan"), float("inf"))
  assert (c.bosch_gas_factor, c.bosch_wind_factor) == (1.0, 1.0)


def test_steady_under_delivery_raises_the_gas_factor():
  c = owner()
  drive(c, [0.5] * 100, measured=0.3)
  assert c.civic_learner.learning
  assert c.civic_learner.last_gas_error == pytest.approx(0.2)
  assert 1.0 < c.civic_learner.gasfactor < c.bosch_gas_factor  # applied trails learned through the filter


def test_learner_uses_the_command_from_half_a_second_ago():
  learner = gl.CivicGasLearner()
  args = dict(a_ego=0.5, gas_pedal_force=0.5, wind_brake_ms2=0.0, engaged=True, gas_pressed=False,
              brake_pressed=False, v_ego=20.0, pitch=FLAT, at_accel_max=False)
  learner.update(accel_cmd=0.3, **args)  # engagement edge fills the window with 0.3
  for _ in range(gl.LAG_TICKS - 1):
    learner.update(accel_cmd=0.3, **args)
  learner.update(accel_cmd=0.35, **args)  # newest differs, oldest is still 0.3
  assert learner.last_gas_error == pytest.approx(0.3 - 0.5)


@pytest.mark.parametrize("pitch", [FLAT + 0.03, FLAT - 0.03])
def test_no_learning_on_grades(pitch):
  c = owner()
  drive(c, [0.5] * 100, measured=0.3, pitch=pitch)
  assert not c.civic_learner.learning and c.bosch_gas_factor == 1.0


def test_no_learning_while_the_command_ramps():
  c = owner()
  drive(c, [i / 100 for i in range(100)], measured=0.0)  # 1 m/s^2 over 2 s = 0.5 m/s^3, above the 0.3 gate
  assert c.bosch_gas_factor == 1.0


def test_no_learning_with_driver_gas_or_brake_or_standstill():
  for kw in (dict(gas=True), dict(brake=True), dict(speed=0.0)):
    c = owner()
    c.pitch = FLAT
    for _ in range(100):
      cc, cs = inputs(measured=0.3, **kw)
      c.update(cc, cs, 0.5)
    assert c.bosch_gas_factor == 1.0, kw


def test_factor_decays_back_inside_the_soft_band():
  learner = gl.CivicGasLearner(1.5, 1.0)
  learner.update(0.0, 0.0, 0.0, 0.0, engaged=False, gas_pressed=False, brake_pressed=False, v_ego=0.0, pitch=FLAT,
                 at_accel_max=False)
  assert learner.raw_gasfactor == pytest.approx(1.5 - gl.DECAY_PER_TICK)
  inside = gl.CivicGasLearner(1.2, 1.0)
  inside.update(0.0, 0.0, 0.0, 0.0, engaged=False, gas_pressed=False, brake_pressed=False, v_ego=0.0, pitch=FLAT,
                at_accel_max=False)
  assert inside.raw_gasfactor == 1.2


def test_gas_lookup_is_unchanged_on_flat_road_and_gains_on_climbs():
  hill_flat = math.sin(FLAT) * ACCELERATION_DUE_TO_GRAVITY
  assert gl.gas_lookup_accel(0.5 + hill_flat, hill_flat, 1.0, -0.2) == pytest.approx(0.5 + hill_flat)
  # factor scales the offset from the gas-on threshold, not the hill term
  assert gl.gas_lookup_accel(0.5 + hill_flat, hill_flat, 1.2, -0.2) == pytest.approx((0.5 + 0.2) * 1.2 - 0.2 + hill_flat)
  hill = 0.8
  assert gl.gas_lookup_accel(hill, hill, 1.0, -0.2) == pytest.approx(hill + 0.1 * (hill - hill_flat))


def test_civic_keeps_star7_gas_table():
  c = owner()
  assert c.params.BOSCH_GAS_LOOKUP_BP == [-0.2, 2.0] and c.params.BOSCH_GAS_LOOKUP_V == [0, 750]


class FakeParams:
  def __init__(self, gas, wind):
    self.values = {"HondaGasFactorParams": gas, "HondaWindFactorParams": wind}

  def get(self, key, return_default=False):
    return self.values[key]

  def put(self, key, value):
    self.values[key] = value


def test_old_saved_factors_are_reset_once(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  meta = str(tmp_path / "meta.json")
  saved = FakeParams(1.4, 0.7)
  first = BoschLearningParams(saved, owner(), meta_path=meta)
  assert (first.owner.bosch_gas_factor, first.owner.bosch_wind_factor) == (1.0, 1.0)
  assert saved.values == {"HondaGasFactorParams": 1.0, "HondaWindFactorParams": 1.0}
  saved.values = {"HondaGasFactorParams": 1.3, "HondaWindFactorParams": 0.9}  # learned on the new math
  second = BoschLearningParams(saved, owner(), meta_path=meta)
  assert (second.owner.bosch_gas_factor, second.owner.bosch_wind_factor) == (1.3, 0.9)


def test_other_cars_never_reset_saved_factors(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  meta = tmp_path / "meta.json"
  saved = FakeParams(1.4, 0.7)
  learning = BoschLearningParams(saved, owner(CAR.HONDA_ACCORD), meta_path=str(meta))
  assert (learning.owner.bosch_gas_factor, learning.owner.bosch_wind_factor) == (1.4, 0.7)
  assert not meta.exists()


def test_crv_5g_gas_table_and_pitch_bias_compensation():
  c = owner(CAR.HONDA_CRV_5G)
  assert c.params.BOSCH_GAS_LOOKUP_BP == [-0.20, -0.07, 0.05, 0.25, 0.75, 1.05, 2.00]
  assert c.params.BOSCH_GAS_LOOKUP_V == [0, 0, 128, 178, 480, 600, 1250]

  c.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc, cs = inputs(speed=15.0, measured=0.0)

  # Light coast (-0.15) on flat road at mount pitch bias emits 0 gas and no brake request
  _, gas_coast, _, braking_coast = c.update(cc, cs, -0.15)
  assert gas_coast == 0.0 and not braking_coast

  # Moderate decel (-0.45) crosses the -0.20 brake threshold immediately instead of sending phantom gas
  _, _, _, braking_decel = c.update(cc, cs, -0.45)
  assert braking_decel

  # Steady cruise (0.0) at 15.6 m/s (35 mph) matches empirical 7-point CR-V steady gas (~115..150)
  c_cruise = owner(CAR.HONDA_CRV_5G)
  c_cruise.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc_c, cs_c = inputs(speed=15.6, measured=0.0)
  for _ in range(5):
    _, gas_cruise, _, braking_cruise = c_cruise.update(cc_c, cs_c, 0.0)
  assert not braking_cruise and 115.0 <= gas_cruise <= 150.0

  # Mid-accel (+1.05 m/s^2) on flat road at 10 m/s stays near ~600..645 rather than over-fueling (>770)
  c_mid = owner(CAR.HONDA_CRV_5G)
  c_mid.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc_m, cs_m = inputs(speed=10.0, measured=1.05)
  for _ in range(40):
    _, gas_mid, _, braking_mid = c_mid.update(cc_m, cs_m, 1.05)
  assert not braking_mid and 595.0 <= gas_mid <= 645.0

  # gas_on_accel still anchors at -0.07 so gas <= 0 when gas_pedal_force <= -0.07 even at max gasfactor
  c_hi = owner(CAR.HONDA_CRV_5G)
  c_hi.set_factors(crv_gl.CRV_GAS_HARD_HI, 1.0)
  c_hi.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc_h, cs_h = inputs(speed=15.0, measured=-0.10)
  _, gas_edge, _, _ = c_hi.update(cc_h, cs_h, -0.15)
  assert gas_edge == 0.0


def test_crv_5g_gas_monotonic_on_uphill_decel_and_zero_on_downhill_brake():
  def eval_point(accel, pitch, gf):
    c = owner(CAR.HONDA_CRV_5G)
    c.set_factors(gf, 1.0)
    c.observe_orientation((0.0, pitch, 0.0))
    cc, cs = inputs(speed=15.0, measured=0.0)
    for _ in range(40):
      _, gas, _, braking = c.update(cc, cs, accel)
    return gas, braking

  uphill = crv_gl.CRV_PITCH_BIAS + math.radians(5.0)
  g_lo, b_lo = eval_point(-0.6, uphill, crv_gl.CRV_GAS_HARD_LO)
  g_mid, b_mid = eval_point(-0.6, uphill, 1.0)
  g_hi, b_hi = eval_point(-0.6, uphill, crv_gl.CRV_GAS_HARD_HI)
  assert not b_lo and not b_mid and not b_hi
  assert g_lo < g_mid < g_hi

  downhill = crv_gl.CRV_PITCH_BIAS - math.radians(5.0)
  g_dn, b_dn = eval_point(0.5, downhill, crv_gl.CRV_GAS_HARD_HI)
  assert b_dn and g_dn == 0.0


def test_crv_5g_learner_skips_bosch_brake_hold():
  c = owner(CAR.HONDA_CRV_5G)
  c.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc, cs = inputs(speed=15.0, measured=-0.3)
  assert c.update(cc, cs, -0.4)[3]
  for _ in range(30):
    _, _, _, braking = c.update(cc, cs, 0.10)
    assert braking
    assert not c.crv_learner.learning
  assert c.bosch_gas_factor == 1.0


def test_crv_5g_standstill_launch_delivers_full_table_and_fast_ramp():
  def run_launch(speed, pitch):
    c = owner(CAR.HONDA_CRV_5G)
    c.observe_orientation((0.0, pitch, 0.0))
    cc, cs = inputs(speed=speed, measured=0.0)
    for _ in range(40):
      _, gas, _, braking = c.update(cc, cs, 1.5)
    return gas, braking

  gas_flat, brk_flat = run_launch(0.0, crv_gl.CRV_PITCH_BIAS)
  assert not brk_flat and gas_flat > 900.0

  gas_hill, brk_hill = run_launch(0.0, crv_gl.CRV_PITCH_BIAS + math.radians(6.0))
  assert not brk_hill and gas_hill > gas_flat

  gas_moving, brk_moving = run_launch(2.0, crv_gl.CRV_PITCH_BIAS)
  assert not brk_moving and gas_moving > 900.0

  assert owner(CAR.HONDA_CRV_5G).brake_edge.launch_gas_ramp_s == pytest.approx(0.15)
  assert owner(CAR.HONDA_CIVIC_BOSCH).brake_edge.launch_gas_ramp_s == pytest.approx(0.5)

  # Standstill breakaway preload lifts initial low accel to ~545 flat (higher uphill), fading out by 0.6 m/s
  c_pre = owner(CAR.HONDA_CRV_5G)
  c_pre.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc_p, cs_p = inputs(speed=0.0, measured=0.0)
  for _ in range(20):
    _, gas_pre, _, brk_pre = c_pre.update(cc_p, cs_p, 0.10)
  assert not brk_pre and gas_pre == pytest.approx(545.0)
  c_up = owner(CAR.HONDA_CRV_5G)
  c_up.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS + math.radians(3.0), 0.0))
  cc_u, cs_u = inputs(speed=0.0, measured=0.0)
  for _ in range(20):
    _, gas_up, _, brk_up = c_up.update(cc_u, cs_u, 0.10)
  assert not brk_up and gas_up > 545.0
  c_roll = owner(CAR.HONDA_CRV_5G)
  c_roll.observe_orientation((0.0, crv_gl.CRV_PITCH_BIAS, 0.0))
  cc_r, cs_r = inputs(speed=0.6, measured=0.0)
  for _ in range(20):
    _, gas_roll, _, brk_roll = c_roll.update(cc_r, cs_r, 0.10)
  assert not brk_roll and gas_roll < 200.0

  # from_stopping preserves fast 0.15 s ramp even when stopping clears >= 1 frame before brake release
  edge = owner(CAR.HONDA_CRV_5G).brake_edge
  assert edge.update(-0.1, stopping=True, long_active=True) is True
  for _ in range(5):
    assert edge.update(-0.05, stopping=False, long_active=True) is True
  assert edge.update(0.30, stopping=False, long_active=True) is False
  assert edge.ramp_s == pytest.approx(0.15)


def test_crv_learner_decouples_steady_cruise_from_gasfactor():
  c = owner(CAR.HONDA_CRV_5G)
  drive(c, [0.05] * 200, measured=0.0, pitch=crv_gl.CRV_PITCH_BIAS, speed=20.0)
  assert c.crv_learner.learning
  assert c.bosch_gas_factor == 1.0
  assert c.bosch_wind_factor > 1.0

  low_speed = owner(CAR.HONDA_CRV_5G)
  drive(low_speed, [0.05] * 200, measured=0.0, pitch=crv_gl.CRV_PITCH_BIAS, speed=5.0)
  assert low_speed.bosch_gas_factor == 1.0
  assert low_speed.bosch_wind_factor == 1.0


def test_crv_learner_learns_gasfactor_slowly_on_accel_and_clamps_tightly():
  c = owner(CAR.HONDA_CRV_5G)
  drive(c, [0.60] * 120, measured=0.35, pitch=crv_gl.CRV_PITCH_BIAS, speed=15.0)
  assert c.crv_learner.learning
  assert 1.0 < c.crv_learner.gasfactor < c.bosch_gas_factor <= crv_gl.CRV_GAS_HARD_HI

  c.set_factors(3.0, 0.1)
  assert (c.bosch_gas_factor, c.bosch_wind_factor) == (crv_gl.CRV_GAS_HARD_HI, crv_gl.CRV_WIND_HARD_LO)
  assert c.crv_learner.gasfactor == crv_gl.CRV_GAS_HARD_HI
  c.set_factors(float("nan"), float("inf"))
  assert (c.bosch_gas_factor, c.bosch_wind_factor) == (1.0, 1.0)


def test_crv_learner_version_4_resets_v3_saved_factors(tmp_path):
  import json
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams

  meta = tmp_path / "meta.json"
  meta.write_text(json.dumps({"version": 3}))
  saved = FakeParams(1.15, 1.23)
  first = BoschLearningParams(saved, owner(CAR.HONDA_CRV_5G), meta_path=str(meta))
  assert (first.owner.bosch_gas_factor, first.owner.bosch_wind_factor) == (1.0, 1.0)
  assert saved.values == {"HondaGasFactorParams": 1.0, "HondaWindFactorParams": 1.0}
  assert json.loads(meta.read_text()) == {"version": crv_gl.CRV_LEARN_VERSION}

  saved.values = {"HondaGasFactorParams": 1.04, "HondaWindFactorParams": 1.15}
  second = BoschLearningParams(saved, owner(CAR.HONDA_CRV_5G), meta_path=str(meta))
  assert (second.owner.bosch_gas_factor, second.owner.bosch_wind_factor) == (1.04, 1.15)


def test_crv_5g_wheel_speed_scaling_above_6ms():
  from opendbc.car import Bus
  from opendbc.car.common.conversions import Conversions as CV

  def sample_v_ego_raw(identity, wheel_kph):
    cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
    ci = CarInterface(cp)
    parsers = ci.CS.get_can_parsers(cp)
    pt = parsers[Bus.pt]
    for corner in ("FL", "FR", "RL", "RR"):
      pt.vl["WHEEL_SPEEDS"][f"WHEEL_SPEED_{corner}"] = wheel_kph
    pt.vl["ENGINE_DATA"]["XMISSION_SPEED"] = wheel_kph
    return ci.CS.update(parsers).vEgoRaw

  raw_mps = 72.0 * CV.KPH_TO_MS
  assert sample_v_ego_raw(CAR.HONDA_CRV_5G, 72.0) == pytest.approx(raw_mps * 1.025, rel=1e-6)
  assert sample_v_ego_raw(CAR.HONDA_CIVIC_BOSCH, 72.0) == pytest.approx(raw_mps, rel=1e-6)


def test_crv_learner_deadband_prevents_noise_drift_and_windfactor_is_proportional():
  # Sub-deadband noise (+/-0.02 m/s^2 <= 0.03) moves neither factor
  c_noise = owner(CAR.HONDA_CRV_5G)
  c_noise.pitch = crv_gl.CRV_PITCH_BIAS
  for i in range(120):
    cc, cs = inputs(speed=30.0, measured=(0.03 if i % 2 == 0 else 0.07))
    c_noise.update(cc, cs, 0.05)
  assert c_noise.crv_learner.learning
  assert c_noise.bosch_gas_factor == pytest.approx(1.0)
  assert c_noise.bosch_wind_factor == pytest.approx(1.0)

  # Larger positive error (+0.25) moves windfactor proportionally further than small error (+0.06)
  c_small = owner(CAR.HONDA_CRV_5G)
  c_large = owner(CAR.HONDA_CRV_5G)
  drive(c_small, [0.06] * 120, measured=0.0, pitch=crv_gl.CRV_PITCH_BIAS, speed=30.0)
  drive(c_large, [0.25] * 120, measured=0.0, pitch=crv_gl.CRV_PITCH_BIAS, speed=30.0)
  assert c_small.bosch_wind_factor > 1.0
  assert c_large.bosch_wind_factor > c_small.bosch_wind_factor


def test_crv_learner_pauses_in_corners():
  # High steering angle at 20 m/s (> 0.8 m/s^2 lateral accel) pauses learning completely
  c = owner(CAR.HONDA_CRV_5G)
  drive(c, [0.10] * 120, measured=0.0, pitch=crv_gl.CRV_PITCH_BIAS, speed=20.0, steer=25.0)
  assert not c.crv_learner.learning
  assert c.bosch_gas_factor == 1.0 and c.bosch_wind_factor == 1.0
