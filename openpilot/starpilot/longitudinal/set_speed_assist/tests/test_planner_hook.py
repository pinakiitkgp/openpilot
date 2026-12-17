"""
Set Speed Assist at the Accel Boost site of both longitudinal planners: StarPilot's
(selfdrive/controls/lib/longitudinal_planner.py) and the stock one (starpilot/longitudinal/upstream/planner.py).

These are scripted unit tests of the planner hook (static / unit test), not road evidence.
"""
import functools
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib import longitudinal_planner as starpilot_planner
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.starpilot.longitudinal.encouragement import NudgePreferences
from openpilot.starpilot.longitudinal.set_speed_assist.controller import SetSpeedAssistController
from openpilot.starpilot.longitudinal.set_speed_assist.export import rows
from openpilot.starpilot.longitudinal.set_speed_assist.tests.helpers import T_IDXS, FakeParams
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame
from openpilot.starpilot.longitudinal.upstream import planner as upstream_planner

V_EGO = 20.
FRAMES = 160
AGGRESSIVE = log.LongitudinalPersonality.aggressive
STANDARD = log.LongitudinalPersonality.standard
EPS = 1e-9


def car_params(factory, car):
  cp = factory.get_non_essential_params(car)
  cp.openpilotLongitudinalControl = True
  return cp


CARS = {'ioniq6': (HyundaiInterface, HYUNDAI.HYUNDAI_IONIQ_6),
        'civic': (HondaInterface, HONDA.HONDA_CIVIC),
        'crv': (HondaInterface, HONDA.HONDA_CRV_5G)}


def make_frame(tick, *, a_desired=0., gas=False, personality=STANDARD, lead=None, v_ego=V_EGO, model_should_stop=False,
               plan_ahead=2., v_cruise=100., plan_v=None, launch_inputs_ok=True, yaw_rate=0., radar=True, a_ego=0.):
  sm, now = frame(tick)
  sm.all_checks = lambda services=None: services is None or launch_inputs_ok
  sm['carState'].vEgo = v_ego
  sm['carState'].vCruise = v_cruise
  sm['carState'].standstill = v_ego == 0.
  sm['carState'].aEgo = a_ego
  sm['carState'].gasPressed = gas
  sm['controlsState'].curvature = 0.
  sm['selfdriveState'].enabled = True
  sm['selfdriveState'].personality = personality
  sm['carControl'].longActive = True
  sm['modelV2'].velocity.x = [v_ego] * len(T_IDXS) if plan_v is None else plan_v
  sm['modelV2'].orientationRate.z = [yaw_rate] * len(T_IDXS)
  sm['modelV2'].position.t = [10. * i / 32 for i in range(33)]
  sm['modelV2'].position.x = [(v_ego + plan_ahead) * t for t in sm['modelV2'].position.t]
  sm['modelV2'].action.desiredAcceleration = a_desired
  sm['modelV2'].action.shouldStop = model_should_stop
  if lead is not None:
    d_rel, v_rel = lead
    sm['radarState'].leadOne.present = True
    sm['radarState'].leadOne.radar = radar
    sm['radarState'].leadOne.dRel = d_rel
    sm['radarState'].leadOne.vRel = v_rel
    sm['radarState'].leadOne.vLead = v_ego + v_rel
    sm['radarState'].leadOne.vLeadK = v_ego + v_rel
    sm['radarState'].leadOne.aLeadK = 0.
    sm['radarState'].leadOne.aLeadTau = 1.5
    sm['radarState'].leadOne.modelProb = 1.
  return sm, now


def over_cars(*cars):
  """Run a test body once per car, each as its own subTest."""
  def decorate(test):
    @functools.wraps(test)
    def run(self):
      for car in cars:
        with self.subTest(planner=self.kind, car=car):
          test(self, car_params(*CARS[car]))
    return run
  return decorate


BOTH_CARS = ('ioniq6', 'civic')


def boost_state(accel_boost):
  """AccelBoost's state as comparable numbers (its filters are objects, so vars() would compare identities)."""
  return (accel_boost.bias_filter.x, accel_boost.plan_ahead_filter.x, accel_boost.plan_ahead_filter.initialized)


def before_this_change(assist, accel_boost, sm, *, a_model, curve_offset=0.0, **_):
  """The Accel Boost call each planner made before Set Speed Assist."""
  return accel_boost.update(sm, a_model, curve_offset), False


# the hook as the planners import it, and the run each controller instance belongs to
REAL_HOOK = {'starpilot': starpilot_planner.set_speed_assist_candidate, 'upstream': upstream_planner.set_speed_assist_candidate}
RUNS = {}


def route(kind):
  """The module-level hook for a planner: records every call for the PlannerRun that owns the
  controller, and runs the real hook or, for a baseline run, the pre-change Accel Boost call."""
  def hook(assist, *args, **kwargs):
    run = RUNS[id(assist)]
    result = (before_this_change if run.baseline else REAL_HOOK[kind])(assist, *args, **kwargs)
    run.calls.append((kwargs, result))
    return result
  return hook


class PlannerRun:
  """One planner instance with its hook calls recorded. enabled: the SetSpeedAssist param;
  None runs the hook as it was before this change (a baseline to compare against)."""

  def __init__(self, module, cp, enabled, *, kind, init_v=V_EGO):
    self.kind, self.baseline = kind, enabled is None
    self.planner = module.LongitudinalPlanner(cp, init_v=init_v)
    self.params = FakeParams(SetSpeedAssist=bool(enabled))
    self.planner.set_speed_assist = SetSpeedAssistController(params=self.params, dt=.05)
    self.calls = []

  def __enter__(self):
    RUNS[id(self.planner.set_speed_assist)] = self
    return self

  def __exit__(self, *exc):
    RUNS.pop(id(self.planner.set_speed_assist), None)

  def step(self, tick, **frame_args):
    sm, now = make_frame(tick, **frame_args)
    with patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns', return_value=now):
      if self.kind == 'starpilot':
        self.planner.update(sm, now_ns=now)
      else:
        self.planner.update(sm)
    pm = Mock()
    self.planner.publish(sm, pm)
    plan = next(call.args[1] for call in pm.send.call_args_list if call.args[0] == 'longitudinalPlan')
    self.message = plan
    published = plan.longitudinalPlan.accelBoost
    kwargs, (candidate, owned) = self.calls[-1]
    return {'candidate': candidate, 'owned': owned, 'args': kwargs, 'output': self.planner.output_a_target,
            'boost': self.planner.accel_boost_added, 'published': published}


PLANNERS = {'starpilot': starpilot_planner, 'upstream': upstream_planner}


class HookTests:
  """The planner-hook assertions, run on both planners."""
  kind: str

  def setUp(self):
    module = PLANNERS[self.kind]
    patcher = patch.object(module, 'set_speed_assist_candidate', route(self.kind))
    patcher.start()
    self.addCleanup(patcher.stop)

  def new(self, cp, enabled, *, init_v=V_EGO):
    return PlannerRun(PLANNERS[self.kind], cp, enabled, kind=self.kind, init_v=init_v)

  @over_cars('crv')
  def test_ssa_telemetry_round_trip(self, cp):
    with self.new(cp, True) as run:
      for tick in range(40):
        out = run.step(tick)
      with log.Event.from_bytes(run.message.to_bytes()) as event:
        plan = event.longitudinalPlan
        self.assertTrue(plan._has('setSpeedAssist'))
        data = plan.setSpeedAssist
        self.assertTrue(data.enabled)
        self.assertEqual(str(data.inhibit), 'none')
        self.assertEqual(plan.accelBoost, 0.)
        exported, = rows([event])
        self.assertEqual(exported['modelMonoTime'], plan.modelMonoTime)
        self.assertEqual(exported['candidate'], data.candidate)
        self.assertEqual(exported['inhibit'], 'none')
        self.assertAlmostEqual(plan.aTarget, out['output'], places=5)
        self.assertAlmostEqual(data.candidate, out['candidate'], places=5)
        self.assertAlmostEqual(data.previousTarget, out['args']['previous_target'], places=5)
        self.assertAlmostEqual(data.lift, data.candidate - data.model, places=5)
        self.assertGreater(data.lift, 0.)
        self.assertEqual((data.nearFade, data.previewFade, data.planFade), (1., 1., 1.))
      run.step(40, model_should_stop=True)
      data = run.message.longitudinalPlan.setSpeedAssist
      self.assertEqual(str(data.inhibit), 'stopping')
      self.assertEqual((data.lift, data.openingLift, data.rollingIncrease, data.recoverySeconds), (0., 0., 0., 0.))
    with self.new(cp, False) as run:
      run.step(0)
      self.assertFalse(run.message.longitudinalPlan._has('setSpeedAssist'))
      self.assertEqual(list(rows([run.message])), [])

  @over_cars('crv')
  def test_saved_extra_boost_does_not_disable_set_speed_assist(self, cp):
    speed = 31. * CV.MPH_TO_MS
    with self.new(cp, True, init_v=speed) as regular, self.new(cp, True, init_v=speed) as both_saved:
      both_saved.params.values['ConvergeToSetSpeed'] = True
      for tick in range(60):
        args = {'v_ego': speed, 'v_cruise': 40. * CV.MPH_TO_KPH, 'a_desired': .09}
        expected = regular.step(tick, **args)
        result = both_saved.step(tick, **args)
        self.assertTrue(result['owned'])
        self.assertEqual(result['published'], 0.)
        self.assertAlmostEqual(result['output'], expected['output'])
      self.assertGreater(result['output'], .4)

  @over_cars('crv')
  def test_departure_and_next_stop_with_vision_or_fused_lead(self, cp):
    for radar in (False, True):
      with self.subTest(radar=radar), self.new(cp, True, init_v=0.) as run:
        args = {'v_ego': 0., 'radar': radar, 'plan_ahead': .5, 'plan_v': np.minimum(.5 * T_IDXS, .5).tolist()}
        for tick in range(10):
          held = run.step(tick, lead=(6., 0.), model_should_stop=True, **args)
          self.assertLessEqual(held['output'], 0.)
        previous = 0.
        for tick in range(10, 16):
          out = run.step(tick, lead=(7., 1.), a_desired=.04 * (tick - 10), **args)
          self.assertFalse(run.planner.output_should_stop)
          if tick == 10:
            self.assertAlmostEqual(out['output'], min(.35, out['args']['a_mpc'], out['args']['a_cruise']))
          # A tightening MPC or cruise ceiling takes precedence over a monotonic launch.
          ceiling = min(out['args']['a_mpc'], out['args']['a_cruise'])
          self.assertGreaterEqual(out['output'] + EPS, min(previous, ceiling))
          self.assertLessEqual(out['output'], ceiling + EPS)
          previous = out['output']
        stop = run.step(16, lead=(6., 0.), model_should_stop=True, **args)
        self.assertTrue(run.planner.output_should_stop)
        self.assertEqual(stop['candidate'], 0.)
        self.assertLessEqual(stop['output'], 0.)

  @over_cars('crv')
  def test_clear_road_launch_and_taper_to_40_mph(self, cp):
    # Scripted modest model request with a 0.5 s actuator lag.
    target = 40. * CV.MPH_TO_MS
    speed = accel = 0.
    outputs = []
    with self.new(cp, True, init_v=0.) as run:
      for tick in range(711):
        request = max(0., min(.25, (tick - 10) * .02, (target - speed) * .2))
        out = run.step(tick, v_ego=speed, a_ego=accel, v_cruise=40. * CV.MPH_TO_KPH, a_desired=request,
                       plan_v=(speed + np.minimum(.5 * T_IDXS, 2.)).tolist(), model_should_stop=tick < 10)
        if tick < 10:
          self.assertTrue(run.planner.output_should_stop)
          continue
        output = float(out['output'])
        self.assertFalse(run.planner.output_should_stop)
        self.assertGreaterEqual(output, -EPS)
        self.assertLessEqual(output, min(out['args']['a_cruise'], out['args']['a_mpc']) + EPS)
        accel += .1 * (output - accel)
        speed += .05 * accel
        self.assertLessEqual(speed, target + 1e-4)
        outputs.append(output)
    self.assertAlmostEqual(outputs[0], .35)
    self.assertLess(max(np.abs(np.diff(outputs))), .105)
    self.assertGreater(max(outputs), .8)
    self.assertLess(outputs[-1], .05)
    self.assertGreater(speed, 39.9 * CV.MPH_TO_MS)

  @over_cars('crv')
  def test_gently_closing_lead_uses_active_mpc_follow_time(self, cp):
    outputs = []
    for follow in (1.25, 1.45, 1.75):
      with self.new(cp, True) as run, patch.object(run.planner.crv_follow_distance, 'follow_seconds', return_value=follow), patch(
          'openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        for tick in range(40):
          clock.return_value = frame(tick)[1]
          out = run.step(tick, lead=(53.5, -1.))
        self.assertEqual(out['args']['follow_seconds'], follow)
        self.assertLessEqual(out['candidate'], min(out['args']['a_cruise'], out['args']['a_mpc']) + EPS)
        outputs.append(out['candidate'])
    self.assertGreater(outputs[0], outputs[1])
    self.assertGreater(outputs[1], outputs[2])
    self.assertAlmostEqual(outputs[2], 0.)

  @over_cars('crv')
  def test_pulling_away_lead_restores_lift_when_mpc_and_previous_target_permit(self, cp):
    with self.new(cp, True) as run, patch.object(run.planner.crv_follow_distance, 'follow_seconds', return_value=1.25), patch(
        'openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
      for tick in range(40):
        clock.return_value = frame(tick)[1]
        run.step(tick, lead=(38., -2.))
      self.assertEqual(run.planner.set_speed_assist.lead_scale, 0.)

      for tick in range(40, 52):
        clock.return_value = frame(tick)[1]
        out = run.step(tick, lead=(58., 1.3), a_desired=.15)
      assist = run.planner.set_speed_assist
      self.assertEqual(assist.lead_scale, 1.)
      # The first open MPC frame still has a low previous target. Let the model through,
      # then restore the opening allowance on the very next frame.
      self.assertTrue(assist.rise_limited)
      self.assertEqual(out['candidate'], out['args']['a_model'])
      out = run.step(52, lead=(58., 1.3), a_desired=.15)
      self.assertAlmostEqual(out['candidate'], .17)
      self.assertGreater(assist.opening_lift, 0.)
      self.assertGreater(out['output'], out['args']['a_model'])
      self.assertLessEqual(out['output'], min(out['args']['a_mpc'], out['args']['a_cruise']) + EPS)

  @over_cars(*BOTH_CARS)
  def test_param_off_is_what_the_planner_did_before(self, cp):
    # (a) a scripted sequence with boosts: aggressive personality (initial boost), gas while eligible
    with self.new(cp, False) as now, self.new(cp, None) as before:
      boosted = False
      for tick in range(FRAMES):
        args = {'a_desired': 0.1 * ((tick // 20) % 3), 'gas': 60 <= tick < 100, 'personality': AGGRESSIVE if tick < 120 else STANDARD,
                'lead': (45., 0.) if tick >= 130 else None}
        a, b = now.step(tick, **args), before.step(tick, **args)
        self.assertFalse(a['owned'])
        for key in ('candidate', 'output', 'boost', 'published'):
          self.assertEqual(a[key], b[key], (tick, key))
        boosted |= a['published'] > 0.
      self.assertTrue(boosted)  # the sequence did exercise Accel Boost
      self.assertEqual(boost_state(now.planner.accel_boost), boost_state(before.planner.accel_boost))

  @over_cars(*BOTH_CARS)
  def test_accel_boost_toggle_resets_boost_and_leaves_set_speed_assist_available(self, cp):
    with self.new(cp, False) as run:
      enabled = True
      params = Mock()
      params.get.side_effect = lambda key, return_default: enabled
      run.planner.accel_boost.params = params
      args = {'personality': AGGRESSIVE, 'a_desired': .15}
      first = run.step(0, **args)
      self.assertGreater(first['published'], 0.)

      enabled = False
      for tick in range(1, 41):
        off = run.step(tick, **args)
      self.assertEqual(off['published'], 0.)
      self.assertEqual(off['candidate'], off['args']['a_model'])
      self.assertEqual(run.planner.accel_boost.bias_filter.x, 0.)
      self.assertFalse(run.planner.accel_boost.plan_ahead_filter.initialized)
      if self.kind == 'starpilot':
        self.assertEqual(run.planner.personality_accel_boost.bias_filter.x, 0.)
        self.assertFalse(run.planner.personality_accel_boost.plan_ahead_filter.initialized)

      enabled = True
      for tick in range(41, 81):
        restored = run.step(tick, **args)
      self.assertGreater(restored['published'], 0.)

      enabled = False
      run.params.values['SetSpeedAssist'] = True
      for tick in range(81, 141):
        assist = run.step(tick, **args)
      self.assertEqual(assist['published'], 0.)
      self.assertTrue(assist['owned'])
      self.assertGreater(assist['candidate'], assist['args']['a_model'])
      params.get.assert_called_with('AccelBoost', return_default=True)

  @over_cars(*BOTH_CARS)
  def test_param_on_publishes_zero_and_leaves_accel_boost_alone(self, cp):
    # (b) Accel Boost is never called: its state stays at the initial one even where it would have boosted
    with self.new(cp, True) as run, self.new(cp, None) as before:
      initial = boost_state(AccelBoost())
      for tick in range(FRAMES):
        args = {'gas': 60 <= tick < 100, 'personality': AGGRESSIVE}
        out, ref = run.step(tick, **args), before.step(tick, **args)
        self.assertTrue(out['owned'])
        self.assertEqual(out['published'], 0.)
        self.assertEqual(boost_state(run.planner.accel_boost), initial)
      self.assertGreater(ref['boost'], 0.)  # the same run with Accel Boost does boost

  @over_cars(*BOTH_CARS)
  def test_param_on_after_a_boost_publishes_zero_and_keeps_the_state(self, cp):
    # Accel Boost has boosted with the param off; switching on stops publishing it and does not advance or clear it
    with self.new(cp, False) as run:
      for tick in range(40):
        self.assertAlmostEqual(run.step(tick, personality=AGGRESSIVE)['published'], run.planner.accel_boost_added, places=6)  # float32 on the wire
      boosted = boost_state(run.planner.accel_boost)
      self.assertGreater(boosted[0], 0.)
      run.params.values['SetSpeedAssist'] = True
      for tick in range(40, 140):
        out = run.step(tick, personality=AGGRESSIVE, gas=tick >= 100)
        self.assertEqual(out['published'], 0.)
        self.assertEqual(boost_state(run.planner.accel_boost), boosted)
      self.assertTrue(out['owned'])

  @over_cars(*BOTH_CARS)
  def test_param_on_raises_e2e_toward_the_chill_floor_on_an_open_road(self, cp):
    # (b) the e2e candidate rises from the model's 0 toward the floor, and the planner's output
    # never goes over the MPC or cruise candidate
    with self.new(cp, True) as run:
      for tick in range(FRAMES):
        out = run.step(tick)
        args = out['args']
        floor = min(float(args['a_mpc']), float(args['a_cruise_prev']))
        self.assertEqual(args['a_model'], 0.)
        self.assertTrue(args['is_e2e'])
        self.assertGreaterEqual(out['candidate'], args['a_model'])
        self.assertLessEqual(out['candidate'], max(args['a_model'], floor) + EPS)
        self.assertLessEqual(out['output'], min(float(args['a_mpc']), args['a_cruise']) + EPS)
      self.assertGreater(out['candidate'], 0.5)  # lifted toward the approach pace
      self.assertEqual(out['output'], out['candidate'])
      self.assertGreater(args['v_target'], V_EGO)  # the cruise target after every ceiling, above today's speed here

  @over_cars('crv')
  def test_clear_road_recovery_after_slowdown(self, cp):
    speed = 30. * CV.MPH_TO_MS
    with self.new(cp, True, init_v=speed) as run, patch(
        'openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
      for tick in range(100):
        clock.return_value = frame(tick)[1]
        out = run.step(tick, v_ego=speed, v_cruise=45. * CV.MPH_TO_KPH, a_desired=-.4 if tick < 50 else 0.)
        if tick >= 50:
          self.assertLessEqual(out['output'], min(out['args']['a_mpc'], out['args']['a_cruise']) + EPS)
          self.assertLessEqual(out['candidate'], run.planner.set_speed_assist.floor + EPS)
        if tick == 64:
          self.assertAlmostEqual(out['output'], .18)
          self.assertAlmostEqual(run.planner.set_speed_assist.rise_jerk, .4)
        if tick == 72:
          self.assertAlmostEqual(out['output'], .42)
          self.assertAlmostEqual(run.planner.set_speed_assist.rise_jerk, .6)
      self.assertAlmostEqual(out['candidate'], run.planner.set_speed_assist.floor)

  @over_cars(*BOTH_CARS)
  def test_param_on_uses_the_previous_frames_cruise_candidate(self, cp):
    with self.new(cp, True) as run:
      last = 0.
      for tick in range(30):
        out = run.step(tick)
        self.assertEqual(out['args']['a_cruise_prev'], last)
        last = out['args']['a_cruise']

  @over_cars(*BOTH_CARS)
  def test_param_on_behind_a_lead_is_chill(self, cp):
    # (c) the lead's MPC candidate binds: nothing is lifted over it and the output is what it is with the param off
    with self.new(cp, True) as on, self.new(cp, False) as off:
      for tick in range(FRAMES):
        args = {'lead': (22., -3.)}
        a, b = on.step(tick, **args), off.step(tick, **args)
        self.assertLessEqual(a['candidate'], max(a['args']['a_model'], float(a['args']['a_mpc'])) + EPS)
        self.assertLessEqual(a['output'], float(a['args']['a_mpc']) + EPS)
        self.assertAlmostEqual(a['output'], b['output'], places=9, msg=tick)
      self.assertLess(a['output'], 0.)  # it is braking for the lead

  @over_cars('ioniq6')
  def test_switch_off_hands_accel_boost_back_after_the_lift_is_out(self, cp):
    with self.new(cp, True) as run:
      for tick in range(60):
        self.assertTrue(run.step(tick, personality=AGGRESSIVE)['owned'])
      self.assertGreater(run.planner.set_speed_assist.lift, 0.)
      run.params.values['SetSpeedAssist'] = False
      owned = [run.step(60 + i, personality=AGGRESSIVE)['owned'] for i in range(80)]
      self.assertTrue(owned[0])  # the lift is still easing out: Accel Boost stays off
      self.assertFalse(owned[-1])
      self.assertEqual(owned, sorted(owned, reverse=True))  # handed back once, not flapping
      self.assertGreater(run.step(140, personality=AGGRESSIVE)['published'], 0.)


class TestStarPilotPlannerHook(HookTests, unittest.TestCase):
  kind = 'starpilot'

  @over_cars('crv')
  def test_assist_blocks_both_starpilot_boost_paths(self, cp):
    for traffic_mode in (False, True):
      planner = starpilot_planner.LongitudinalPlanner(cp, init_v=V_EGO)
      planner.set_speed_assist = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=.05)
      planner.accel_boost.poll_enabled = Mock(return_value=True)
      sm, now = make_frame(0, a_desired=.15, personality=AGGRESSIVE)
      with (patch.object(starpilot_planner, 'set_speed_assist_candidate', REAL_HOOK['starpilot']),
            patch.object(planner.personality_accel_boost, 'update', wraps=planner.personality_accel_boost.update) as personality,
            patch.object(planner.encouragement, 'update', wraps=planner.encouragement.update) as extra):
        planner.update(sm, now_ns=now, experimental_speed_nudge=True, traffic_mode=traffic_mode)
      self.assertTrue(planner.set_speed_assist_active)
      personality.assert_not_called()
      self.assertTrue(extra.call_args.kwargs['blocked'])
      self.assertFalse(extra.call_args.kwargs['converge'])
      self.assertEqual(planner.accel_boost_added, 0.)
      self.assertEqual(planner.extra_boost_mps2, 0.)


class TestUpstreamPlannerHook(HookTests, unittest.TestCase):
  kind = 'upstream'

  @over_cars('crv')
  def test_saved_extra_boost_does_not_change_stock_accel_boost(self, cp):
    with self.new(cp, False) as regular, self.new(cp, False) as extra_saved:
      extra_saved.params.values['ConvergeToSetSpeed'] = True
      for tick in range(FRAMES):
        regular_result = regular.step(tick, personality=AGGRESSIVE)
        extra_saved_result = extra_saved.step(tick, personality=AGGRESSIVE)
        self.assertEqual(regular_result['output'], extra_saved_result['output'])
        self.assertEqual(regular_result['published'], extra_saved_result['published'])
      self.assertGreater(regular_result['published'], 0.)

  @over_cars('crv')
  def test_mild_bend_and_distant_closing_lead_leave_room_for_assist(self, cp):
    v_ego = 30. * CV.MPH_TO_MS
    args = {'v_ego': v_ego, 'v_cruise': 45. * CV.MPH_TO_KPH, 'yaw_rate': 1.4 / v_ego}
    with self.new(cp, True, init_v=v_ego) as run:
      for tick in range(100):
        far = run.step(tick, **args, lead=(75., -3.75))
      assist = run.planner.set_speed_assist
      self.assertEqual((assist.fade, assist.plan_fade, assist.lead_scale), (1., 1., 1.))
      self.assertGreater(far['output'], 0.)
      self.assertLessEqual(far['output'], min(far['args']['a_mpc'], far['args']['a_cruise']) + EPS)

      for tick in range(100, 120):
        close = run.step(tick, **args, lead=(18., -3.75))
      self.assertEqual((assist.plan_fade, assist.lead_scale, assist.lift), (0., 0., 0.))
      self.assertLess(close['output'], 0.)

  @over_cars('crv')
  def test_comfort_ceiling_limits_assist_and_preserves_the_model_request(self, cp):
    cases = ((0., 1.30), (5., 1.30 + (5. * CV.MPH_TO_MS) * 0.0375),
             (43., 2. * CV.MPH_TO_MS * 0.30), (44., CV.MPH_TO_MS * 0.30), (45., 0.))
    for mph, expected in cases:
      with self.subTest(mph=mph), self.new(cp, True, init_v=mph * CV.MPH_TO_MS) as run:
        args = {'v_ego': mph * CV.MPH_TO_MS, 'v_cruise': 45. * CV.MPH_TO_KPH}
        for tick in range(80):
          out = run.step(tick, **args, a_desired=0.2 if mph < 10. else 0.)
          self.assertLessEqual(out['candidate'], expected + 1e-6)
          self.assertLessEqual(out['output'], expected + 1e-6)
        self.assertAlmostEqual(out['candidate'], expected, places=6)
        strong = run.step(80, **args, a_desired=1.6)
        self.assertEqual(strong['candidate'], strong['args']['a_model'])
        self.assertLessEqual(strong['output'], min(strong['candidate'], strong['args']['a_mpc'], strong['args']['a_cruise']))
        braking = run.step(81, **args, a_desired=-0.5)
        self.assertEqual(braking['candidate'], braking['args']['a_model'])

  @over_cars('crv')
  def test_sustained_distant_stop_withdraws_lift_and_clear_road_restores_it(self, cp):
    v_ego = 30. * CV.MPH_TO_MS
    distant_stop = np.interp(T_IDXS, [0., 6., 10.], [v_ego, v_ego, 0.]).tolist()
    nearer_stop = np.interp(T_IDXS, [0., 2., 6.], [v_ego, v_ego, 0.]).tolist()
    args = {'v_ego': v_ego, 'v_cruise': 45. * CV.MPH_TO_KPH}
    with self.new(cp, True, init_v=v_ego) as run:
      for tick in range(80):
        distant = run.step(tick, **args, plan_v=distant_stop)
      self.assertEqual(distant["candidate"], distant["args"]["a_model"])
      self.assertEqual(run.planner.set_speed_assist.preview_fade, 0.)
      nearer = run.step(80, **args, plan_v=nearer_stop)
      self.assertEqual(nearer['candidate'], nearer['args']['a_model'])
      self.assertEqual(run.planner.set_speed_assist.plan_fade, 0.)
      braking = run.step(81, **args, plan_v=distant_stop, a_desired=-0.5)
      self.assertEqual(braking['candidate'], braking['args']['a_model'])
      self.assertLess(braking['output'], 0.)
      for tick in range(82, 162):
        run.step(tick, **args)
      self.assertGreater(run.planner.set_speed_assist.lift, 0.)
      stopping = run.step(162, **args, plan_v=distant_stop, model_should_stop=True)
      self.assertEqual(stopping['candidate'], stopping['args']['a_model'])
      self.assertTrue(run.planner.output_should_stop)

  @over_cars('crv')
  def test_prompt_launch_uses_near_term_intent_on_first_released_frame(self, cp):
    short_move = np.minimum(0.5 * T_IDXS, 0.5).tolist()
    args = {'v_ego': 0., 'plan_ahead': 0.5, 'plan_v': short_move}
    with self.new(cp, True, init_v=0.) as run:
      for tick in range(10):
        held = run.step(tick, **args, model_should_stop=True)
        self.assertTrue(run.planner.output_should_stop)
        self.assertEqual(held['output'], 0.)
      launch = run.step(10, **args)
      self.assertFalse(run.planner.output_should_stop)
      self.assertAlmostEqual(launch['output'], 0.35)
      held_again = run.step(11, **args, model_should_stop=True)
      self.assertEqual(held_again['output'], 0.)
      self.assertTrue(run.planner.output_should_stop)
      with_lead = run.step(12, **args, lead=(3., 0.))
      self.assertEqual(with_lead['candidate'], 0.)
      self.assertTrue(run.planner.output_should_stop)
      stale = run.step(13, **args, launch_inputs_ok=False)
      self.assertEqual(stale['candidate'], 0.)

  @over_cars('crv')
  def test_zero_request_launch_bias_uses_plan_and_personality(self, cp):
    for personality, bias in ((log.LongitudinalPersonality.relaxed, 0.), (STANDARD, 0.15), (AGGRESSIVE, 0.30)):
      with self.subTest(personality=personality), self.new(cp, True, init_v=0.) as run:
        args = {'v_ego': 0., 'a_desired': 0., 'personality': personality}
        for tick in range(10):
          self.assertEqual(run.step(tick, **args, model_should_stop=True)['candidate'], 0.)
        self.assertEqual(run.step(10, **args, plan_ahead=0.)['output'], 0.)
        for tick in range(11, 91):
          out = run.step(tick, **args)
          self.assertLessEqual(out['output'], bias + EPS)
        self.assertAlmostEqual(out['output'], bias)
        self.assertEqual(run.step(91, **args, plan_ahead=0.)['candidate'], 0.)
        self.assertEqual(run.step(92, **args, lead=(3., 0.))['candidate'], 0.)
        self.assertTrue(run.planner.output_should_stop)
        braking = run.step(93, v_ego=0., a_desired=-0.05, personality=personality)
        self.assertEqual(braking['candidate'], braking['args']['a_model'])

  @over_cars('crv')
  def test_crv_launch_assist_from_standstill_respects_stop_requests(self, cp):
    with self.new(cp, True) as run:
      for tick in range(10):
        held = run.step(tick, v_ego=0., a_desired=0.2, model_should_stop=True)
        self.assertEqual(held['candidate'], held['args']['a_model'])
        self.assertTrue(run.planner.output_should_stop)
      launch = run.step(10, v_ego=0., a_desired=0.2)
      self.assertFalse(run.planner.output_should_stop)
      self.assertGreater(launch['candidate'], launch['args']['a_model'])
      self.assertGreater(launch['output'], launch['args']['a_model'])
      self.assertLessEqual(launch['output'], min(launch['args']['a_mpc'], launch['args']['a_cruise']))
      lead_stop = run.step(11, v_ego=0., a_desired=0.2, lead=(3., 0.))
      self.assertEqual(lead_stop['candidate'], lead_stop['args']['a_model'])
      self.assertTrue(run.planner.output_should_stop)


class TestSavedSettings(unittest.TestCase):
  def test_reopen_both_saved_enabled(self):
    with tempfile.TemporaryDirectory() as directory:
      params = Params(directory)
      for key in ('SetSpeedAssist', 'ConvergeToSetSpeed'):
        params.put_bool(key, True, block=True)
      saved = Params(directory)
      self.assertTrue(saved.get_bool('ConvergeToSetSpeed'))
      self.assertTrue(SetSpeedAssistController(saved).poll())
      self.assertFalse(NudgePreferences(saved).sample(100_000_000_000))


class TestLaunchInputs(unittest.TestCase):
  def setUp(self):
    self.assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
    self.hook = functools.partial(REAL_HOOK['upstream'], self.assist, None, a_cruise_prev=.6,
                                  v_target=18., is_e2e=True, reset_state=False, should_stop=False, lead_gate=True)
    patcher = patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns')
    self.clock = patcher.start()
    self.addCleanup(patcher.stop)

  def launch(self, sm, **limits):
    return self.hook(sm, **{'a_model': 0., 'a_mpc': .6, 'a_cruise': .6, 'follow_seconds': 1.45, **limits})[0]

  def test_rise_after_a_one_frame_restriction(self):
    for tick in range(60):
      sm, self.clock.return_value = make_frame(tick, v_ego=15.)
      out = self.launch(sm)
    self.assertGreater(out, .4)
    self.assertAlmostEqual(self.launch(sm, a_mpc=.05), .05)
    self.assertAlmostEqual(self.launch(sm), .07)
    self.assertTrue(self.assist.rise_limited)
    self.assertAlmostEqual(self.launch(sm, previous_target=.01), .03)
    self.assertLessEqual(self.assist.lift, .03 + EPS)
    self.assertEqual(self.launch(sm, a_model=.8), .8)
    self.assertEqual(self.launch(sm, a_model=-.4), -.4)

  def test_preview_requires_two_adjacent_points_and_leaves_near_fade_intact(self):
    for drop, samples, expected in ((4., 1, 1.), (1., 2, 1.), (2.25, 2, .5), (3., 2, 0.)):
      with self.subTest(drop=drop, samples=samples):
        vel = np.full_like(T_IDXS, 15.)
        vel[-samples:] -= drop
        sm, self.clock.return_value = make_frame(0, v_ego=15., plan_v=vel.tolist())
        self.launch(sm)
        self.assertEqual(self.assist.near_fade, 1.)
        self.assertEqual(self.assist.preview_fade, expected)
        self.assertEqual(self.assist.plan_fade, expected)
    vel = np.full_like(T_IDXS, 15.)
    vel[8] -= 2.
    sm, self.clock.return_value = make_frame(1, v_ego=15., plan_v=vel.tolist())
    self.assertEqual(self.launch(sm), 0.)
    self.assertEqual((self.assist.near_fade, self.assist.preview_fade), (0., 1.))

  def test_turn_stale_radar_and_downstream_curve_clear_lift(self):
    for reason in ('turn', 'inputs', 'curve'):
      with self.subTest(reason=reason):
        speed = 4. if reason == 'turn' else 15.
        for i in range(40):
          sm, self.clock.return_value = make_frame(i, v_ego=speed, a_desired=.2)
          value = self.launch(sm, a_model=.2)
        self.assertGreater(value, .2)
        if reason == 'turn':
          sm['carState'].leftBlinker = True
        if reason == 'inputs':
          sm.logMonoTime['radarState'] -= 300_000_000
        self.assertEqual(self.launch(sm, a_model=.2, curve_active=reason == 'curve'), .2)
        self.assertEqual(self.assist.inhibit.name, reason)
        self.assertEqual(self.assist.lift, 0.)
        sm, self.clock.return_value = make_frame(41, v_ego=speed, a_desired=.2)
        recovered = self.launch(sm, a_model=.2, previous_target=.2)
        self.assertGreater(recovered, .2)
        self.assertLessEqual(recovered, .2 + self.assist.rise_jerk * .05 + EPS)

  def test_blocked_launch_clears_both_short_and_long_plan_assistance(self):
    for event in ('hold', 'gas', 'brake', 'force_decel', 'inactive', 'can', 'errors', 'invalid', 'old_model', 'old_radar',
                  'stationary', 'second_stopped', 'weak', 'close', 'offset', 'braking', 'missing_mpc', 'invalid_cruise'):
      with self.subTest(event=event):
        sm, self.clock.return_value = make_frame(0, v_ego=0., plan_v=T_IDXS.tolist(), lead=(7., 1.))
        self.assertGreater(self.launch(sm), 0.)
        car, radar = sm['carState'], sm['radarState']
        lead = radar.leadOne
        limits = {}
        if event == 'hold':
          car.cruiseState.standstill = True
        elif event == 'gas':
          car.gasPressed = True
        elif event == 'brake':
          car.brakePressed = True
        elif event == 'force_decel':
          sm['controlsState'].forceDecel = True
        elif event == 'inactive':
          sm['carControl'].longActive = False
        elif event == 'can':
          car.canValid = False
        elif event == 'errors':
          radar.radarErrors.canError = True
        elif event == 'invalid':
          sm.all_checks = lambda services: False
        elif event in ('old_model', 'old_radar'):
          sm.logMonoTime['modelV2' if event == 'old_model' else 'radarState'] -= 300_000_000
        elif event == 'stationary':
          lead.vLead = lead.vRel = 0.
        elif event == 'second_stopped':
          radar.leadTwo.present = True
          radar.leadTwo.dRel = 6.
        elif event == 'weak':
          lead.modelProb = .6
        elif event == 'close':
          lead.dRel = 3.2
        elif event == 'offset':
          lead.yRel = 2.
        elif event == 'braking':
          lead.aLeadK = -.5
        elif event == 'missing_mpc':
          limits['follow_seconds'] = None
        elif event == 'invalid_cruise':
          limits['a_cruise'] = float('nan')
        self.assertEqual(self.launch(sm, **limits), 0.)
        self.assertEqual(self.assist.lift, 0.)

  def test_adjacent_lead_two_and_departing_radar_lead_allow_launch(self):
    # Out-of-lane stopped leadTwo does not veto a valid in-lane leadOne departure, whereas an in-path leadTwo does.
    sm, self.clock.return_value = make_frame(0, v_ego=0., plan_v=T_IDXS.tolist(), lead=(4.0, 0.8))
    radar = sm['radarState']
    radar.leadOne.modelProb = .72
    radar.leadTwo.present = True
    radar.leadTwo.dRel = 5.0
    radar.leadTwo.yRel = 2.5
    self.assertAlmostEqual(self.launch(sm), .35)
    radar.leadTwo.yRel = .5
    self.assertEqual(self.launch(sm), 0.)

  def test_green_light_launch_reaches_full_city_pace_within_one_second(self):
    # First at a green light across all personalities: crisp prompt launch, reaches >= 1.0 m/s^2 in Standard within 1 s,
    # and still yields zero lift whenever a stop or decel is requested.
    for personality, min_target in ((log.LongitudinalPersonality.relaxed, .85), (STANDARD, 1.0), (AGGRESSIVE, 1.15)):
      with self.subTest(personality=personality):
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        hook = functools.partial(REAL_HOOK['upstream'], assist, None, a_cruise_prev=1.5, a_cruise=1.5,
                                 v_target=18., is_e2e=True, reset_state=False, should_stop=False, lead_gate=True)
        out = 0.
        for tick in range(20):
          sm, self.clock.return_value = make_frame(tick, v_ego=min(4., tick * .2), personality=personality,
                                                   a_desired=.05, plan_v=(min(4., tick * .2) + .5 * T_IDXS).tolist())
          out = hook(sm, a_model=.05, a_mpc=2.0)[0]
          if tick == 0:
            self.assertAlmostEqual(out, .35)
        self.assertGreaterEqual(out, min_target)
        sm_stop, self.clock.return_value = make_frame(20, v_ego=0., personality=personality, a_desired=-.2, model_should_stop=True)
        self.assertEqual(hook(sm_stop, a_model=-.2, a_mpc=2.0, should_stop=True)[0], -.2)

  def test_low_speed_lead_scale_recovers_quickly_when_lead_pulls_away(self):
    assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
    for tick in range(12):
      sm, self.clock.return_value = make_frame(tick, v_ego=2., lead=(6., -2.))
      assist.update(sm, 0., 1.2, True, False, lead_gate=True, a_cruise=1.2, follow_seconds=1.45)
    self.assertEqual(assist.lead_scale, 0.)
    for tick in range(12, 18):
      sm, self.clock.return_value = make_frame(tick, v_ego=2., lead=(8., 1.2))
      sm['radarState'].leadOne.vLead = 3.2
      assist.update(sm, .12, 1.2, True, False, lead_gate=True, a_cruise=1.2, follow_seconds=1.45)
    self.assertAlmostEqual(assist.lead_scale, 6 * .05 / .5, places=6)

  def test_freeway_fast_recovery_on_cleared_or_radar_opening_lead_only(self):
    # At freeway speed (25 m/s): cleared lead or fresh radar-verified opening lead recovers in 0.5 s;
    # vision-only or stale radar stays on the slower 2.0 s recovery.
    for mode, expected_scale in (('cleared', .6), ('radar_opening', .6), ('vision_opening', .15), ('stale_cleared', .15)):
      with self.subTest(mode=mode):
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(12):
          sm, self.clock.return_value = make_frame(tick, v_ego=25., lead=(40., -2.))
          assist.update(sm, 0., .8, True, False, lead_gate=True, a_cruise=.8, follow_seconds=1.45)
        self.assertEqual(assist.lead_scale, 0.)
        for tick in range(12, 18):
          lead = None if 'cleared' in mode else (30., 1.2)
          sm, self.clock.return_value = make_frame(tick, v_ego=25., lead=lead, radar=(mode != 'vision_opening'))
          if mode == 'stale_cleared':
            sm.logMonoTime['radarState'] -= 300_000_000
          assist.update(sm, 0., .8, True, False, lead_gate=True, a_cruise=.8, follow_seconds=1.45)
        self.assertAlmostEqual(assist.lead_scale, expected_scale, places=6)

  def test_model_handover_at_standstill(self):
    # Route b3, frames 3544-3547. The initial speed jumped as the large model dropped out.
    sm, self.clock.return_value = make_frame(0, v_ego=0., plan_v=T_IDXS.tolist(), lead=(5., .8))
    self.assertAlmostEqual(self.launch(sm), .35)
    for speed in (8.8, 8.49, 8.38, 7.82):
      sm['modelV2'].velocity.x = [speed] * len(T_IDXS)
      # Even without the recorded stop flag, an inconsistent prediction adds nothing.
      self.assertEqual(self.launch(sm), 0.)
      self.assertEqual(self.launch(sm, a_model=.2), .2)
    sm['modelV2'].velocity.x = T_IDXS.tolist()
    self.assertAlmostEqual(self.launch(sm), .35)

  def test_no_departure_on_distant_motion_alone(self):
    sm, self.clock.return_value = make_frame(0, v_ego=0.)
    pos = sm['modelV2'].position
    pos.x = [max(0., t - 3.) * 4. for t in pos.t]
    for _ in range(20):
      self.assertEqual(self.launch(sm), 0.)

  def test_residual_lift_yields_to_falling_limits(self):
    sm, self.clock.return_value = make_frame(0, v_ego=0., plan_v=T_IDXS.tolist())
    for limit in ('a_mpc', 'a_cruise'):
      for _ in range(30):
        self.launch(sm, a_model=.2)
      self.assertLessEqual(self.launch(sm, **{limit: .12}), .12)
      self.assertEqual(self.launch(sm, a_model=.7, **{limit: .12}), .7)


class TestRadarLift(unittest.TestCase):
  def test_fast_recovery_requires_fresh_radar_and_mpc_headway(self):
    for situation in ('clear', 'stale', 'vision', 'near', 'second_braking'):
      with self.subTest(situation=situation), patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(16):
          sm, clock.return_value = make_frame(tick, lead=(60., -2.))
          assist.update(sm, 0., .6, True, False, lead_gate=True, a_cruise=.6, follow_seconds=1.45)
        self.assertEqual(assist.lead_scale, 0.)
        self.assertEqual(assist.lift, 0.)

        for tick in range(16, 26):
          distance = 39. if situation == 'near' else 60.
          sm, clock.return_value = make_frame(tick, lead=(distance, 0.))
          radar = sm['radarState']
          if situation == 'stale':
            sm.logMonoTime['radarState'] -= 300_000_000
          elif situation == 'vision':
            radar.leadOne.radar = False
          elif situation == 'second_braking':
            radar.leadTwo.present = radar.leadTwo.radar = True
            radar.leadTwo.dRel, radar.leadTwo.aLeadK = 50., -1.
          candidate = assist.update(sm, 0., .6, True, False, lead_gate=True, a_cruise=.6, follow_seconds=1.45)
        expected_gate, expected_request = {'clear': (1., .375), 'second_braking': (0., 0.)}.get(situation, (.25, .15))
        self.assertAlmostEqual(assist.lead_scale, expected_gate)
        self.assertAlmostEqual(candidate, expected_request)

  def test_allowance_tapers_to_the_following_margin_and_planner_limits(self):
    # At 20 m/s, the 1.45 s MPC target for a lead closing at 1 m/s is 42.8 m.
    cases = ((47.8, .6, .6, 0.), (52.8, .6, .6, .15), (57.8, .6, .6, .30),
             (57.8, .08, .6, .08), (57.8, .6, .08, .08))
    for distance, floor, cruise, expected in cases:
      with self.subTest(distance=distance, floor=floor, cruise=cruise), patch(
          'openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(30):
          sm, clock.return_value = make_frame(tick, lead=(distance, -1.))
          candidate = assist.update(sm, 0., floor, True, False, lead_gate=True, a_cruise=cruise, follow_seconds=1.45)
        self.assertAlmostEqual(candidate, expected)

  def test_allowance_drops_on_conflict_or_deceleration(self):
    for event in ('braking', 'second', 'stale', 'vision', 'closing', 'coast', 'near', 'stop', 'invalid', 'legacy', 'mpc', 'cruise'):
      with self.subTest(event=event), patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(31):
          sm, clock.return_value = make_frame(tick, lead=(58., -1.))
          radar = sm['radarState']
          if tick == 30:
            if event == 'braking':
              radar.leadOne.aLeadK = -.6
            elif event == 'second':
              radar.leadTwo.present = radar.leadTwo.radar = True
              radar.leadTwo.dRel = 30.
            elif event == 'stale':
              sm.logMonoTime['radarState'] -= 300_000_000
            elif event == 'vision':
              radar.leadOne.radar = False
            elif event == 'closing':
              radar.leadOne.vRel = -2.
            elif event == 'near':
              radar.leadOne.dRel = 47.
            elif event == 'invalid':
              radar.leadOne.aLeadK = float('nan')
          model = -.05 if tick == 30 and event == 'coast' else 0.
          follow = None if tick == 30 and event == 'legacy' else 1.45
          floor = 0. if tick == 30 and event == 'mpc' else .6
          cruise = 0. if tick == 30 and event == 'cruise' else .6
          candidate = assist.update(sm, model, floor, True, False, lead_gate=True, a_cruise=cruise, follow_seconds=follow,
                                    should_stop=tick == 30 and event == 'stop')
          if tick == 29:
            self.assertAlmostEqual(candidate, .30)
        self.assertEqual(candidate, model)

  def test_opening_lift_obeys_curve_speed_and_headway_limits(self):
    for distance, relative_speed, lat_accel, floor, cruise, expected in (
        (40., 1., 0., .6, .6, 0.), (45., 1., 0., .6, .6, .15), (50., .75, 0., .6, .6, .15),
        (50., 1., 0., .6, .6, .30), (50., 1., 1.65, .6, .6, .30), (50., 1., 1.725, .6, .6, .15), (50., 1., 1.8, .6, .6, 0.),
        (50., 1., 0., .08, .6, .08), (50., 1., 0., .6, .08, .08)):
      with self.subTest(distance=distance, relative_speed=relative_speed, lat_accel=lat_accel, floor=floor, cruise=cruise), patch(
          'openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(20):
          sm, clock.return_value = make_frame(tick, lead=(distance, relative_speed))
          assist.update(sm, 0., floor, True, False, steer_lat_accel=lat_accel, lead_gate=True, a_cruise=cruise, follow_seconds=1.45)
        self.assertAlmostEqual(assist.opening_lift, expected)

  def test_opening_lift_releases_when_a_lead_no_longer_qualifies(self):
    for event in ('braking', 'slower', 'second', 'stale', 'vision', 'driver_brake', 'lane_change', 'stop', 'mpc'):
      with self.subTest(event=event), patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(16):
          sm, clock.return_value = make_frame(tick, lead=(50., 1.2))
          floor = .6
          if tick == 15:
            radar = sm['radarState']
            if event == 'braking':
              radar.leadOne.aLeadK = -.6
            elif event == 'slower':
              radar.leadOne.vRel = .4
            elif event == 'second':
              radar.leadTwo.present = radar.leadTwo.radar = True
              radar.leadTwo.dRel, radar.leadTwo.vRel = 20., -1.
            elif event == 'stale':
              sm.logMonoTime['radarState'] -= 300_000_000
            elif event == 'vision':
              radar.leadOne.radar = False
            elif event == 'driver_brake':
              sm['carState'].brakePressed = True
            elif event == 'lane_change':
              sm['modelV2'].meta.laneChangeState = log.LaneChangeState.laneChangeStarting
            elif event == 'mpc':
              floor = -.3
          assist.update(sm, 0., floor, True, False, lead_gate=True, a_cruise=.6, follow_seconds=1.45,
                        should_stop=tick == 15 and event == 'stop')
          if tick == 14:
            self.assertAlmostEqual(assist.opening_lift, .30)
        self.assertEqual(assist.opening_lift, 0.)


class TestStockCurveSpeed(unittest.TestCase):
  def test_curve_offset_clears_existing_lift(self):
    assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
    hook = functools.partial(REAL_HOOK['upstream'], assist, None, a_mpc=.6, a_cruise_prev=.6, a_cruise=.6,
                             v_target=28., is_e2e=True, reset_state=False, should_stop=False, lead_gate=True, follow_seconds=1.45)
    with patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
      for tick in range(60):
        sm, clock.return_value = make_frame(tick, yaw_rate=1.64 / V_EGO, lead=(50., 1.2))
        hook(sm, a_model=0.)
    self.assertGreater(assist.lift, .5)
    self.assertAlmostEqual(assist.opening_lift, .30)
    candidate, owned = hook(sm, a_model=-.025, curve_offset=-.025)
    self.assertTrue(owned)
    self.assertEqual(candidate, -.025)
    self.assertEqual(assist.lift, 0.)
    self.assertEqual(assist.opening_lift, 0.)


class TestRecovery(unittest.TestCase):
  def test_interruption_requires_fresh_hesitation(self):
    for event in ('leadOne', 'leadTwo', 'bend', 'slowdown', 'stop', 'accelerating', 'stale', 'duplicate', 'near', 'gas', 'brake'):
      with self.subTest(event=event), patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns') as clock:
        assist = SetSpeedAssistController(FakeParams(SetSpeedAssist=True))
        for tick in range(19):
          sm, now = make_frame(tick)
          clock.return_value = now
          gap = 5.
          if tick == 17:
            if event in ('leadOne', 'leadTwo'):
              getattr(sm['radarState'], event).present = True
            elif event == 'bend':
              sm['modelV2'].orientationRate.z = [.06] * len(T_IDXS)
            elif event == 'slowdown':
              sm['modelV2'].velocity.x = (V_EGO - T_IDXS).tolist()
            elif event == 'accelerating':
              sm['carState'].aEgo = .5
            elif event == 'stale':
              sm.logMonoTime['radarState'] -= 300_000_000
            elif event == 'duplicate':
              sm.logMonoTime['modelV2'] -= 50_000_000
            elif event == 'near':
              gap = 1.
            elif event in ('gas', 'brake'):
              setattr(sm['carState'], event + 'Pressed', True)
          candidate = assist.update(sm, 0., 1., True, False, speed_gap=gap, a_cruise=1.,
                                    should_stop=tick == 17 and event == 'stop')
          if tick == 16:
            self.assertAlmostEqual(candidate, .54)
          if tick == 17:
            self.assertEqual(assist.clear_seconds, 0.)
            if event in ('stop', 'slowdown'):
              self.assertEqual(candidate, 0.)
            prior = candidate
          if tick == 18:
            self.assertLessEqual(candidate - prior, .030 + EPS)


if __name__ == "__main__":
  unittest.main()
