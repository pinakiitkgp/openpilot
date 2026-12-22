"""Steering-wheel-button coast on the OP ("upstream") planner: the port, its wiring in plannerd, and the plan it feeds."""
import os
import unittest
from collections import defaultdict, deque
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.cereal import messaging
from openpilot.starpilot.controllers.coast import CoastOwner, CoastPlan
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import V_EGO, messages
from openpilot.starpilot.longitudinal.upstream import planner as planner_module
from openpilot.starpilot.longitudinal.upstream import plannerd, wheel_coast_port
from openpilot.starpilot.longitudinal.upstream.planner import A_CRUISE_MIN, LongitudinalPlanner as UpstreamPlanner

SET_SPEED = 100.0 / 3.6


class FakeRuntime:
  """Stands in for CoastRuntime: events toggle a real CoastOwner, sample is the real owner's plan (admission is shared code)."""
  def __init__(self):
    self.owner = CoastOwner()
    self.traffic_toggles = 3
    self.received = []

  def receive(self, event, params, cp, sm, *, now_ns):
    self.received.append(now_ns)
    return self.owner.toggle(2, long_active=True)

  def sample(self, params, cp, sm, *, now_ns, target_mps, lead_relevant, stop_context):
    return self.owner.sample(admitted=True, active=True, gas=False, brake=False, speed_mps=float(sm['carState'].vEgo),
                             target_mps=target_mps, delta_mps=2.0, pitch=0.0, lead_relevant=lead_relevant, stop_context=stop_context)


class PlanRuntime:
  def __init__(self, plan):
    self.plan = plan

  def sample(self, *args, **kwargs):
    return self.plan


def wheel_event(*, car_state_ns=1, car_control_ns=1, valid_until=100):
  event = messaging.new_message('slcCruiseEvent', valid=True)
  event.slcCruiseEvent.kind = 'wheelAction'
  wire = event.slcCruiseEvent.wheelAction
  wire.sourceCarStateMonoTime, wire.sourceCarControlMonoTime, wire.validUntilMonoTime = car_state_ns, car_control_ns, valid_until
  return event


class TestPlannerUsesThePlan(unittest.TestCase):
  def setUp(self):
    self.cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)

  def run_planner(self, wheel_coast, frames=5, **scene):
    planner = UpstreamPlanner(self.cp, init_v=V_EGO)
    sm, _ = messages(**scene)
    seen = []
    real = planner_module.get_cruise_accel

    def spy(*args, **kwargs):
      seen.append((args[1], kwargs.get('a_min', A_CRUISE_MIN)))  # v_cruise, floor
      return real(*args, **kwargs)
    with patch.object(planner_module, 'get_cruise_accel', spy):
      for _ in range(frames):
        planner.update(sm, wheel_coast=wheel_coast)
    return planner, seen

  def test_without_the_port_the_planner_is_unchanged(self):
    default, explicit = UpstreamPlanner(self.cp, init_v=V_EGO), UpstreamPlanner(self.cp, init_v=V_EGO)
    for _ in range(10):
      left, _ = messages()
      right, _ = messages()
      default.update(left)
      explicit.update(right, wheel_coast=None)
      self.assertEqual((default.output_a_target, default.a_cruise), (explicit.output_a_target, explicit.a_cruise))

  def test_an_idle_plan_changes_nothing(self):
    idle, idle_seen = self.run_planner((PlanRuntime(CoastPlan()), None))
    stock, stock_seen = self.run_planner(None)
    self.assertEqual((idle.output_a_target, idle.a_cruise), (stock.output_a_target, stock.a_cruise))
    self.assertEqual(idle_seen, stock_seen)

  def test_force_coast_zeroes_the_cruise_target_and_floors_braking(self):
    planner, seen = self.run_planner((PlanRuntime(CoastPlan(force_decel=True, brake_floor=-0.6)), None))
    self.assertEqual({s[0] for s in seen}, {0.0})
    self.assertEqual({s[1] for s in seen}, {-0.6})
    self.assertLess(planner.a_cruise, 0.)
    self.assertGreaterEqual(planner.a_cruise, -0.6)

  def test_pulse_glide_ceiling_lowers_the_target_and_glides_at_the_gentle_floor(self):
    ceiling = V_EGO - 2.0
    planner, seen = self.run_planner((PlanRuntime(CoastPlan(speed_ceiling_mps=ceiling, brake_floor=-0.03, pulse_coasting=True)), None),
                                     frames=30)
    self.assertAlmostEqual(seen[-1][0], ceiling, places=4)
    self.assertEqual(seen[-1][1], -0.03)
    self.assertGreaterEqual(planner.a_cruise, -0.03 - 1e-6)  # never harder than the glide floor
    self.assertLess(planner.a_cruise, 0.)

  def test_a_ceiling_above_the_set_speed_does_not_raise_it(self):
    _, seen = self.run_planner((PlanRuntime(CoastPlan(speed_ceiling_mps=40.0)), None))
    self.assertAlmostEqual(seen[-1][0], SET_SPEED, places=4)
    self.assertEqual(seen[-1][1], A_CRUISE_MIN)

  def test_force_decel_keeps_the_stock_deep_floor_over_a_shallower_brake_floor(self):
    _, seen = self.run_planner((PlanRuntime(CoastPlan(brake_floor=-0.03)), None), force=True)
    self.assertEqual({s[1] for s in seen}, {A_CRUISE_MIN})  # forceDecel's floor (-1.2) is deeper than the glide floor

  def test_lead_and_stop_context_reach_the_owner(self):
    seen = {}

    class Spy:
      def sample(self, params, cp, sm, **kwargs):
        seen.update(kwargs)
        return CoastPlan()
    planner = UpstreamPlanner(self.cp, init_v=V_EGO)
    sm, _ = messages(lead=True)
    planner.update(sm, wheel_coast=(Spy(), None))
    self.assertTrue(seen['lead_relevant'])  # a lead 36 m ahead, slower than the car
    self.assertFalse(seen['stop_context'])
    self.assertAlmostEqual(seen['target_mps'], SET_SPEED, places=4)


class TestWheelCoastPort(unittest.TestCase):
  def make(self, runtime=None):
    port = wheel_coast_port.WheelCoastPort('params', 'cp')
    if runtime is not None:
      port.runtime = runtime
    return port

  def sm(self, car_state_ns=5, car_control_ns=5):
    return SimpleNamespace(logMonoTime={'carState': car_state_ns, 'carControl': car_control_ns})

  def test_port_opens_no_socket(self):
    with patch.object(messaging, 'sub_sock', side_effect=AssertionError('second subscription')):
      self.make()

  def test_create_is_none_without_openpilot_long_or_on_icbm_or_an_ineligible_car(self):
    cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    self.assertIsNone(wheel_coast_port.create('p', cp, icbm=True))
    self.assertIsInstance(wheel_coast_port.create('p', SimpleNamespace(openpilotLongitudinalControl=True, notCar=False, passive=False,
                                                                     dashcamOnly=False, carFingerprint='X'), icbm=False),
                          wheel_coast_port.WheelCoastPort)
    self.assertIsNone(wheel_coast_port.create('p', SimpleNamespace(openpilotLongitudinalControl=False, notCar=False, passive=False,
                                                                   dashcamOnly=False, carFingerprint='X')))
    self.assertIsNone(wheel_coast_port.create('p', SimpleNamespace(openpilotLongitudinalControl=True, notCar=False, passive=True,
                                                                   dashcamOnly=False, carFingerprint='X')))

  def test_services_are_the_drive_id_source(self):
    self.assertEqual(self.make().services(), ['deviceState'])

  def test_an_offered_wheel_action_reaches_the_runtime_once(self):
    runtime = FakeRuntime()
    port = self.make(runtime)
    port.offer(wheel_event())
    result = port.sample(self.sm(), 50, 7)
    self.assertEqual(runtime.received, [50])
    self.assertEqual(result, (runtime, 'params'))
    self.assertEqual(runtime.traffic_toggles, 0)  # Traffic is not hosted
    port.sample(self.sm(), 60, 7)
    self.assertEqual(runtime.received, [50])  # consumed, not replayed

  def test_a_press_naming_a_newer_car_state_waits_and_then_arrives_or_expires(self):
    runtime = FakeRuntime()
    port = self.make(runtime)
    port.offer(wheel_event(car_state_ns=9, valid_until=100))
    port.sample(self.sm(car_state_ns=5), 50, 7)
    self.assertEqual(runtime.received, [])
    port.sample(self.sm(car_state_ns=9), 60, 7)
    self.assertEqual(runtime.received, [60])
    port.offer(wheel_event(car_state_ns=99, valid_until=70))
    port.sample(self.sm(car_state_ns=9), 80, 7)  # past validUntil: handed on to be rejected by the consumer
    self.assertEqual(runtime.received, [60, 80])

  def test_a_drive_change_drops_queued_presses(self):
    runtime = FakeRuntime()
    port = self.make(runtime)
    port.offer(wheel_event(car_state_ns=9, valid_until=10**9))
    port.sample(self.sm(car_state_ns=5), 50, 7)
    port.sample(self.sm(car_state_ns=9), 60, 8)
    self.assertEqual(runtime.received, [])

  def test_a_force_coast_press_makes_the_planner_coast(self):
    runtime = FakeRuntime()
    port = self.make(runtime)
    cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    planner = UpstreamPlanner(cp, init_v=V_EGO)
    sm, _ = messages()
    seen = []
    real = planner_module.get_cruise_accel
    with patch.object(planner_module, 'get_cruise_accel', lambda *a, **k: seen.append(a[1]) or real(*a, **k)):
      planner.update(sm, wheel_coast=port.sample(self.sm(), 50, 7))
      self.assertAlmostEqual(seen[-1], SET_SPEED, places=4)
      port.offer(wheel_event())
      wheel_coast = port.sample(self.sm(), 60, 7)
      for _ in range(5):
        planner.update(sm, wheel_coast=wheel_coast)
    self.assertTrue(runtime.owner.force_coast)
    self.assertEqual(seen[-1], 0.0)
    self.assertLess(planner.a_cruise, 0.)


class TestPlannerdWheelWiring(unittest.TestCase):
  def run_main(self, *, wheel=None, events=()):
    calls, sockets = [], []
    cp = SimpleNamespace(brand='honda', openpilotLongitudinalControl=True)
    queue = deque(events)

    class SM:
      def __init__(self):
        self.updated = {'modelV2': True}
        self.logMonoTime = defaultdict(int)
        self.valid = defaultdict(bool)
        self.alive = defaultdict(bool)
        self.frame = 0
        self.ticks = 0

      def update(self):
        self.ticks += 1
        if self.ticks > 2:
          raise InterruptedError('bounded end of mocked loop')

      def all_checks(self, *args):
        return True

      def __getitem__(self, name):
        return MagicMock()

    sm = SM()

    def planner(cp, **kw):
      mock = MagicMock()
      mock.update.side_effect = lambda *a, **k: calls.append(('update', k.get('wheel_coast')))
      return mock

    fake_params = MagicMock()
    fake_params.get.return_value = b'CP'
    with patch.dict(os.environ, {}, clear=True), patch.object(plannerd, 'config_realtime_process'), \
         patch.object(plannerd, 'Params', return_value=fake_params), \
         patch.object(plannerd.messaging, 'log_from_bytes', return_value=cp), \
         patch.object(plannerd, 'LongitudinalPlanner', side_effect=planner), \
         patch.object(plannerd, 'LaneDepartureWarning', return_value=SimpleNamespace(update=lambda *a: None, left=False, right=False)), \
         patch.object(plannerd, 'slc_transport_capable', return_value=False), \
         patch.object(plannerd.force_stop_port, 'create', return_value=None), \
         patch.object(plannerd, 'TakeoffPreferences', return_value=None), \
         patch.object(plannerd.wheel_coast_port, 'create', return_value=wheel), \
         patch.object(plannerd.messaging, 'sub_sock', side_effect=lambda name, **kw: sockets.append(name) or name), \
         patch.object(plannerd.messaging, 'recv_one_or_none', side_effect=lambda sock, *a: queue.popleft() if sock == 'slcCruiseEvent' and queue else None), \
         patch.object(plannerd.messaging, 'PubMaster', side_effect=lambda s: calls.append(('publish', list(s))) or MagicMock()), \
         patch.object(plannerd.messaging, 'SubMaster', side_effect=lambda s, **kw: calls.append(('subscribe', list(s))) or sm):
      with self.assertRaises(InterruptedError):
        plannerd.main()
    return calls, sockets

  def test_port_off_passes_no_wheel_coast_and_opens_no_event_socket(self):
    calls, sockets = self.run_main()
    self.assertEqual([c[1] for c in calls if c[0] == 'update'], [None, None])
    self.assertEqual(sockets, [])
    self.assertNotIn('deviceState', next(c[1] for c in calls if c[0] == 'subscribe'))

  def test_port_on_feeds_the_runtime_and_shares_one_cruise_event_socket(self):
    wheel = MagicMock()
    wheel.sample.return_value = ('runtime', 'params')
    other = messaging.new_message('slcCruiseEvent', valid=True)
    other.slcCruiseEvent.kind = 'conditionalMode'
    press = wheel_event()
    calls, sockets = self.run_main(wheel=wheel, events=[other, press])
    self.assertEqual([c[1] for c in calls if c[0] == 'update'], [('runtime', 'params')] * 2)
    self.assertEqual(next(c[1] for c in calls if c[0] == 'subscribe').count('deviceState'), 1)
    self.assertEqual(sockets, ['slcCruiseEvent'])  # no slcAction socket, no second slcCruiseEvent subscription
    self.assertEqual(wheel.offer.call_count, 1)  # exactly once; the conditionalMode event is not the port's
    self.assertEqual(str(wheel.offer.call_args.args[0].slcCruiseEvent.kind), 'wheelAction')
    self.assertEqual(wheel.sample.call_count, 2)


if __name__ == '__main__':
  unittest.main()
