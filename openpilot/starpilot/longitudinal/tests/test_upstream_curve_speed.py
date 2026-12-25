"""Curve Speed Controller port on the OP ("upstream") planner."""

import math
import tempfile
import unittest

from openpilot.cereal import log, messaging
from opendbc.car import structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.curve_speed.status import observation as curve_observation
from openpilot.starpilot.longitudinal.cruise_ceiling import CurveCeiling
from openpilot.starpilot.longitudinal.set_speed_assist.controller import SetSpeedAssistController
from openpilot.starpilot.longitudinal.set_speed_assist.tests.helpers import FakeParams
from openpilot.starpilot.longitudinal.upstream import curve_speed_port
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner


def _crv_cp():
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  return cp.as_reader()


def _make_sm(*, now_ns: int, v_ego: float = 30.0, v_cruise_kph: float = 120.0,
             yaw_rate: float = 0.0, e2e_accel: float = 0.0, experimental: bool = True,
             lead_present: bool = False, lead_drel: float = 40.0, lead_v: float = 20.0):
  svcs = ['carControl', 'carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2', 'vehicleParameters']
  sm = messaging.SubMaster(svcs)
  for s in svcs:
    sm.updated[s] = True
    sm.valid[s] = True
    sm.alive[s] = True
    sm.logMonoTime[s] = now_ns

  cc = structs.CarControl.new_message()
  cc.longActive = True
  cc.orientationNED = [0.0, 0.0, 0.0]
  sm.data['carControl'] = cc.as_reader()

  cs = structs.CarState.new_message()
  cs.vEgo = v_ego
  cs.aEgo = 0.0
  cs.canValid = True
  cs.canTimeout = False
  cs.vCruise = v_cruise_kph
  cs.cruiseState.enabled = True
  cs.cruiseState.speed = v_cruise_kph / 3.6
  sm.data['carState'] = cs.as_reader()

  ctrl = log.ControlsState.new_message()
  ctrl.longControlState = LongCtrlState.pid
  sm.data['controlsState'] = ctrl.as_reader()

  sd = log.SelfdriveState.new_message()
  sd.enabled = True
  sd.experimentalMode = experimental
  sd.personality = log.LongitudinalPersonality.standard
  sm.data['selfdriveState'] = sd.as_reader()

  rs = log.RadarState.new_message()
  if lead_present:
    rs.leadOne.status = True
    rs.leadOne.dRel = lead_drel
    rs.leadOne.vLead = lead_v
    rs.leadOne.vLeadK = lead_v
    rs.leadOne.vRel = lead_v - v_ego
  sm.data['radarState'] = rs.as_reader()

  t_idxs = list(ModelConstants.T_IDXS)
  md = log.ModelDataV2.new_message()
  md.position.t = t_idxs
  md.position.x = [v_ego * t for t in t_idxs]
  md.position.y = [0.0] * len(t_idxs)
  md.position.z = [0.0] * len(t_idxs)
  md.velocity.t = t_idxs
  md.velocity.x = [v_ego] * len(t_idxs)
  md.velocity.y = [0.0] * len(t_idxs)
  md.velocity.z = [0.0] * len(t_idxs)
  md.acceleration.t = t_idxs
  md.acceleration.x = [e2e_accel] * len(t_idxs)
  md.acceleration.y = [0.0] * len(t_idxs)
  md.acceleration.z = [0.0] * len(t_idxs)
  md.orientationRate.t = t_idxs
  md.orientationRate.z = [yaw_rate if t >= 2.0 else 0.0 for t in t_idxs]
  md.action.desiredAcceleration = e2e_accel
  sm.data['modelV2'] = md.as_reader()
  return sm


class TestUpstreamCurveSpeedPort(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.params = Params(self.tmp.name)
    self.cp = _crv_cp()

  def test_disabled_by_default_creates_nothing(self):
    self.assertIsNone(curve_speed_port.create(self.params, self.cp, {}, replay=True))

  def test_native_slowdown_until_confirmed_then_csc_even_when_model_brakes_harder(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.addCleanup(port.close)
    planner = LongitudinalPlanner(self.cp, init_v=30.)
    planner.set_speed_assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
    for tick in range(25):
      now = 10_000_000_000 + tick * 50_000_000
      sm = _make_sm(now_ns=now, yaw_rate=.22, e2e_accel=-2.5)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=1)
      planner.update(sm, curve_provider=provider, now_ns=now, drive_id=1)
      port.finish(planner, sm, None, results, now_ns=now)
      if tick < 2:
        self.assertIsNone(results[0].ceiling_mps)
        self.assertAlmostEqual(planner.curve_speed.accel_offset, -.025 * (tick + 1))
      else:
        self.assertEqual(planner.last_curve_ceiling_status, 'selected')
        self.assertEqual(planner.curve_speed.accel_offset, 0.)
        self.assertFalse(planner.last_curve_ceiling_applied)
        self.assertEqual(planner.set_speed_assist.inhibit.name, 'curve')
    self.assertAlmostEqual(planner.output_a_target, -2.5)

  def test_native_slowdown_restarts_when_csc_target_disappears_or_is_rejected(self):
    planner = LongitudinalPlanner(self.cp, init_v=30.)
    now = 20_000_000_000
    for status, target, offset in (
      ('absent', None, -.025),
      ('selected', CurveCeiling(23., now + 50_000_000), 0.),
      ('wrong_model_frame', CurveCeiling(23., now + 50_000_000), -.025),
      ('invalid', CurveCeiling(math.nan, now + 150_000_000), -.05),
      ('not_binding', CurveCeiling(35., now + 200_000_000), -.075),
      ('selected', CurveCeiling(23., now + 250_000_000), 0.),
      ('absent', None, -.025),
    ):
      sm = _make_sm(now_ns=now, yaw_rate=.22)
      planner.update(sm, curve_ceiling=target, now_ns=now, drive_id=1)
      self.assertEqual(planner.last_curve_ceiling_status, status)
      self.assertAlmostEqual(planner.curve_speed.accel_offset, offset)
      now += 50_000_000

  def test_selected_curve_clears_boost_and_allows_assist_again_on_exit(self):
    planner = LongitudinalPlanner(self.cp, init_v=30.)
    now = 30_000_000_000
    planner.accel_boost.bias_filter.x = .2
    planner.update(_make_sm(now_ns=now, yaw_rate=.22), curve_ceiling=CurveCeiling(25., now), now_ns=now)
    self.assertEqual(planner.accel_boost_added, 0.)
    self.assertEqual(planner.accel_boost.bias_filter.x, 0.)
    planner.set_speed_assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
    for tick, (yaw, cap, blocked) in enumerate(((0., 25., True), (.22, 32., True), (0., 32., False)), start=1):
      stamp = now + tick * 50_000_000
      planner.update(_make_sm(now_ns=stamp, yaw_rate=yaw), curve_ceiling=CurveCeiling(cap, stamp), now_ns=stamp)
      self.assertEqual(planner.last_curve_ceiling_status, 'selected')
      self.assertEqual(planner.curve_speed.accel_offset, 0.)
      self.assertEqual(planner.set_speed_assist.inhibit.name == 'curve', blocked)

  def test_crv_signaled_lane_opening_needs_a_confirmed_curve(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    cp = self.cp.as_builder()
    cp.pcmCruise = False
    port = curve_speed_port.create(self.params, cp.as_reader(), {}, replay=True)
    self.addCleanup(port.close)
    # Forecast slowdown and a diverging right edge, but only a broad bend.
    for n in range(1, 13):
      now = 10_000_000_000 + n * 50_000_000
      sm = _make_sm(now_ns=now, v_ego=33., v_cruise_kph=123.)
      car = sm['carState'].as_builder()
      car.rightBlinker = True
      sm.data['carState'] = car.as_reader()
      model = sm['modelV2'].as_builder()
      model.frameId = n
      model.timestampEof = now - 50_000_000
      model.position.x = [10. * i for i in range(33)]
      model.position.y = [.05 * i for i in range(33)]
      model.velocity.x = [33.] * 30 + [26.] * 3
      model.orientationRate.z = [0.] * 25 + [.03] * 8
      model.orientation.z = [0.] * 25 + [.05] * 8
      model.laneLineProbs = [.8, .95, .98, .02]
      model.roadEdgeStds = [.5, .5]
      for field, offsets in (('laneLines', (-5., -1.8, 1.8, 5.)), ('roadEdges', (-8., 5.))):
        for line, y in zip(model.init(field, len(offsets)), offsets, strict=True):
          line.x = [6. * i for i in range(33)]
          line.y = [y] * 33
      model.roadEdges[1].y[32] = 6.
      sm.data['modelV2'] = model.as_reader()
      port.refresh(now)
      result = port.host.sample(sm, cp, now, drive_id=1, follow_time_s=1.5)
      port.host.runtime.confirm_applied(now, applied=False)
      self.assertEqual(result.reason, 'not_binding')
      self.assertIsNone(result.ceiling_mps)

  def test_crv_sharp_bend_uses_normal_target_rate(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    cp = self.cp.as_builder()
    cp.pcmCruise = False
    cp.longitudinalActuatorDelay = .5
    port = curve_speed_port.create(self.params, cp.as_reader(), {}, replay=True)
    self.addCleanup(port.close)
    # A sustained 70 m radius arc starting 80 m ahead, without an exit signal.
    distances = [26. * t for t in ModelConstants.T_IDXS]
    angles = [max(0., d - 80.) / 70. for d in distances]
    previous = None
    for n in range(1, 25):
      now = 10_000_000_000 + n * 50_000_000
      sm = _make_sm(now_ns=now, v_ego=26.)
      model = sm['modelV2'].as_builder()
      model.frameId = n
      model.timestampEof = now - 50_000_000
      model.position.x = [float(min(d, 80.) + 70. * math.sin(a)) for d, a in zip(distances, angles, strict=True)]
      model.position.y = [70. * (1. - math.cos(a)) for a in angles]
      model.orientationRate.z = [26. / 70. if a > 0 else 0. for a in angles]
      sm.data['modelV2'] = model.as_reader()
      port.refresh(now)
      result = port.host.sample(sm, cp, now, drive_id=1, follow_time_s=1.5)
      port.host.runtime.confirm_applied(now, applied=False)
      if n >= 3:
        self.assertEqual(result.reason, 'available')
        if previous is not None:
          self.assertAlmostEqual(previous - result.ceiling_mps, 2.5 * .05)
        previous = result.ceiling_mps
    self.assertLess(previous, 26.)

  def test_enabled_slows_upstream_planner_for_curve_and_publishes_slc_state(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.assertIsNotNone(port)
    self.addCleanup(port.close)

    stock = LongitudinalPlanner(self.cp)
    with_csc = LongitudinalPlanner(self.cp)

    now = 10_000_000_000
    applied_frames = 0
    last_status = None
    for _ in range(50):
      now += 50_000_000
      # Curve ahead: 30 m/s with yaw_rate 0.08 rad/s -> ~2.4 m/s^2 lateral accel (below stock CurveSpeed's 2.8 trigger!)
      sm = _make_sm(now_ns=now, v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.08, e2e_accel=0.0)
      stock.update(sm, now_ns=now, drive_id=1)

      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=1)
      with_csc.update(sm, curve_provider=provider, now_ns=now, drive_id=1)
      last_status = port.finish(with_csc, sm, None, results, now_ns=now)
      if with_csc.last_curve_ceiling_applied:
        applied_frames += 1

    # Stock planner does not brake (2.4 m/s^2 < 2.8 m/s^2 stock CurveSpeed threshold), while CSC brakes smoothly.
    self.assertGreater(applied_frames, 10)
    self.assertLess(with_csc.output_a_target, -0.5)
    self.assertGreater(stock.output_a_target, with_csc.output_a_target + 0.4)

    # slcState.curve diagnostics validate cleanly (curveOnly=True when SLC is off).
    self.assertIsNotNone(last_status)
    obs = curve_observation(last_status.slcState, now)
    self.assertIsNotNone(obs)
    self.assertTrue(obs.configured and obs.applied and obs.controlling and obs.curve_only)
    self.assertTrue(port.wheel_override_blocked())

  def test_moderate_freeway_bend_matches_stock_without_masking_model_braking(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.addCleanup(port.close)
    stock, with_csc = LongitudinalPlanner(self.cp), LongitudinalPlanner(self.cp)
    for tick in range(60):
      now = 10_000_000_000 + tick * 50_000_000
      sm = _make_sm(now_ns=now, v_ego=33.5, v_cruise_kph=120.6, yaw_rate=0.075,
                    e2e_accel=-1.0 if tick >= 35 else 0.0)
      stock.update(sm, now_ns=now, drive_id=1)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=1)
      with_csc.update(sm, curve_provider=provider, now_ns=now, drive_id=1)
      status = port.finish(with_csc, sm, None, results, now_ns=now)
      self.assertIsNone(results[0].ceiling_mps)
      self.assertFalse(status.slcState.curve.applied)
      self.assertAlmostEqual(stock.output_a_target, with_csc.output_a_target)
    self.assertLess(with_csc.output_a_target, -0.5)

  def test_stronger_e2e_braking_wins_over_curve_ceiling(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.addCleanup(port.close)
    planner = LongitudinalPlanner(self.cp)

    now = 20_000_000_000
    for _ in range(15):
      now += 50_000_000
      sm = _make_sm(now_ns=now, v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.08, e2e_accel=-2.5)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=2)
      planner.update(sm, curve_provider=provider, now_ns=now, drive_id=2)
      port.finish(planner, sm, None, results, now_ns=now)

    # E2E -2.5 m/s^2 is stronger than curve A_CURVE_MIN (-1.8), so E2E wins and curve is not attributed as winner.
    self.assertFalse(planner.last_curve_ceiling_applied)
    self.assertLess(planner.output_a_target, -1.8)

  def test_curve_handoff_seeds_from_active_decel_and_allows_curve_floor(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.addCleanup(port.close)
    planner = LongitudinalPlanner(self.cp)

    now = 25_000_000_000
    # Phase 1: E2E mildly slowing on straight exit so v_ego < v_cruise and a_cruise winds positive.
    for _ in range(30):
      now += 50_000_000
      sm = _make_sm(now_ns=now, v_ego=32.0, v_cruise_kph=120.0, yaw_rate=0.0, e2e_accel=-0.4)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=4)
      planner.update(sm, curve_provider=provider, now_ns=now, drive_id=4)
      port.finish(planner, sm, None, results, now_ns=now)
    self.assertGreater(planner.a_cruise, 0.5)
    self.assertLess(planner.output_a_target, -0.2)

    # Phase 2: Sharp cloverleaf curvature appears (R ~ 65 m -> yaw_rate ~ 0.45 rad/s at 30 m/s).
    # While TargetFilter ramps from ego+headroom down across v_ego, E2E keeps output_a_target negative
    # while a_cruise sits positive; on the first frame ceiling < v_ego, handoff seeds braking directly
    # from output_a_target (no multi-second ramp from positive a_cruise) and reaches A_CURVE_MIN (-1.8).
    first_overspeed_a_cruise = None
    for _ in range(60):
      now += 50_000_000
      sm = _make_sm(now_ns=now, v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.45, e2e_accel=-0.4)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=4)
      planner.update(sm, curve_provider=provider, now_ns=now, drive_id=4)
      port.finish(planner, sm, None, results, now_ns=now)
      if results and results[0].ceiling_mps is not None and results[0].ceiling_mps < 30.0 and first_overspeed_a_cruise is None:
        first_overspeed_a_cruise = planner.a_cruise

    self.assertIsNotNone(first_overspeed_a_cruise)
    self.assertLess(first_overspeed_a_cruise, 0.0)
    self.assertTrue(planner.last_curve_ceiling_applied)
    self.assertLess(planner.a_cruise, -1.5)
    self.assertGreaterEqual(planner.a_cruise, -1.8001)

  def test_set_speed_assist_never_lifts_over_curve_slowdown(self):
    self.params.put_bool('CurveSpeedController', True, block=True)
    self.params.put_bool('SetSpeedAssist', True, block=True)
    port = curve_speed_port.create(self.params, self.cp, {}, replay=True)
    self.addCleanup(port.close)
    planner = LongitudinalPlanner(self.cp)

    now = 30_000_000_000
    for _ in range(50):
      now += 50_000_000
      sm = _make_sm(now_ns=now, v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.08, e2e_accel=0.0)
      port.refresh(now)
      provider, results = port.prepare(sm, self.cp, now, drive_id=3)
      planner.update(sm, curve_provider=provider, now_ns=now, drive_id=3)
      port.finish(planner, sm, None, results, now_ns=now)

    self.assertTrue(planner.last_curve_ceiling_applied)
    self.assertLess(planner.output_a_target, -0.5)


if __name__ == '__main__':
  unittest.main()
