"""Close lane-change gap on the OP ("upstream") planner: port parity with the StarPilot planner, off, ICBM, XCP data flow, default."""
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner as StarPilotPlanner
from openpilot.starpilot.lateral.lane_change_preferences import KEY, LaneChangePolicy, read_saved, to_value
from openpilot.starpilot.longitudinal.lane_change_gap import LaneGapPreferences, project
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import messages, snapshot
from openpilot.starpilot.longitudinal.tests.test_lane_change_gap import BASE_NS, FRAME_NS, POLICY, NativeFrame
from openpilot.starpilot.longitudinal.upstream import lane_change_gap_port
from openpilot.starpilot.longitudinal.upstream.mpc import get_T_FOLLOW
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner as UpstreamPlanner


def live_frame(*, state='preLaneChange', lead_accel=0.0):
  sm = NativeFrame(messages(lead=True)[0])
  sm['carControl'].longActive = True
  sm['carState'].canValid = True
  sm['modelV2'].meta.laneChangeState = state
  sm['modelV2'].meta.laneChangeDirection = 'left'
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.aLeadK = lead_accel
  return sm


def stamp_frame(sm, index):
  stamp = BASE_NS + index * FRAME_NS
  sm.logMonoTime = dict.fromkeys(sm.logMonoTime, stamp)
  return stamp + 10_000_000


class UpstreamLaneGapTests(unittest.TestCase):
  def setUp(self):
    self.cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    self.base = float(get_T_FOLLOW(messages()[0]['selfdriveState'].personality))

  def run_pair(self, policy_a, policy_b, frames=8, **frame_kwargs):
    upstream, starpilot = UpstreamPlanner(self.cp, init_v=20.0), StarPilotPlanner(self.cp, init_v=20.0)
    sm_u, sm_s = live_frame(**frame_kwargs), live_frame(**frame_kwargs)
    follows = []
    for index in range(frames):
      now = stamp_frame(sm_u, index)
      stamp_frame(sm_s, index)
      upstream.update(sm_u, now_ns=now, lane_change_policy=policy_a)
      starpilot.update(sm_s, now_ns=now, lane_change_policy=policy_b)
      follows.append((float(upstream.mpc.params[0, 4]), float(starpilot.mpc.params[0, 4])))
    return upstream, starpilot, follows

  def test_same_frames_give_the_same_follow_gap_on_both_planners(self):
    upstream, starpilot, follows = self.run_pair(POLICY, POLICY)
    for up, sp in follows:
      self.assertAlmostEqual(up, sp)
    self.assertAlmostEqual(follows[0][0], self.base)
    self.assertLess(follows[-1][0], self.base)
    self.assertGreaterEqual(follows[-1][0], 0.75)
    self.assertEqual(upstream.mpc.solution_status, 0)

  def test_lead_braking_aborts_the_reduction_on_the_upstream_planner(self):
    _, _, follows = self.run_pair(POLICY, POLICY, lead_accel=-0.9)
    for up, sp in follows:
      self.assertAlmostEqual(up, self.base)
      self.assertAlmostEqual(sp, self.base)

  def test_off_changes_nothing(self):
    stock, off, none_follows = UpstreamPlanner(self.cp, init_v=20.0), UpstreamPlanner(self.cp, init_v=20.0), []
    sm_a, sm_b = live_frame(), live_frame()
    for index in range(8):
      now = stamp_frame(sm_a, index)
      stamp_frame(sm_b, index)
      stock.update(sm_a, now_ns=now)
      off.update(sm_b, now_ns=now, lane_change_policy=LaneChangePolicy(close_gap=False))
      self.assertEqual(snapshot(stock), snapshot(off))
      self.assertAlmostEqual(float(off.mpc.params[0, 4]), self.base)
      none_follows.append(float(stock.mpc.params[0, 4]))
    self.assertEqual(set(none_follows), {self.base})

  def test_the_follow_time_is_never_longer_and_no_lead_is_removed(self):
    upstream, _, _ = self.run_pair(POLICY, POLICY)
    self.assertLessEqual(float(upstream.mpc.params[0, 4]), self.base)
    self.assertTrue(upstream.mpc.params[0, 2] < 1e5)  # the lead's obstacle is still in the MPC


class LaneGapLogTests(unittest.TestCase):
  def setUp(self):
    self.cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)

  def logged(self, planner, frames):
    with mock.patch('openpilot.starpilot.longitudinal.upstream.planner.cloudlog.event') as event:
      for gap, base in frames:
        planner.log_lane_gap(gap, base, 20.0)
    return event.call_args_list

  def test_start_ramp_end_are_logged_once_each_and_repeats_are_silent(self):
    calls = self.logged(UpstreamPlanner(self.cp, init_v=20.0), [
      (None, 1.5), (None, 1.5),            # inactive: silent
      (1.45, 1.5), (1.45, 1.5),            # start, then identical frame: silent
      (1.42, 1.5),                         # 0.03 s change: silent
      (1.38, 1.5), (1.38, 1.5),            # 0.07 s from the logged 1.45: ramp, then silent
      (None, 1.5), (None, 1.5)])           # end, then silent
    self.assertEqual([c.kwargs['state'] for c in calls], ['start', 'ramp', 'end'])
    self.assertTrue(all(c.args == ('lane_change_gap',) for c in calls))
    self.assertEqual([c.kwargs['follow_s'] for c in calls], [1.45, 1.38, 1.5])
    for call in calls:
      self.assertEqual(call.kwargs['base_follow_s'], 1.5)
      self.assertEqual(call.kwargs['v_ego'], 20.0)

  def test_update_logs_the_follow_time_used_by_the_mpc_and_stays_silent_when_off(self):
    base = float(get_T_FOLLOW(messages()[0]['selfdriveState'].personality))
    for policy, expect_gap in ((POLICY, True), (LaneChangePolicy(close_gap=False), False)):
      planner, sm = UpstreamPlanner(self.cp, init_v=20.0), live_frame()
      with mock.patch('openpilot.starpilot.longitudinal.upstream.planner.cloudlog.event') as event:
        for index in range(8):
          planner.update(sm, now_ns=stamp_frame(sm, index), lane_change_policy=policy)
      states = [c.kwargs['state'] for c in event.call_args_list if c.args == ('lane_change_gap',)]
      if not expect_gap:
        self.assertEqual(states, [])
        continue
      self.assertEqual(states[0], 'start')
      self.assertNotIn('end', states)
      last = [c for c in event.call_args_list if c.args == ('lane_change_gap',)][-1]
      self.assertEqual(last.kwargs['base_follow_s'], base)
      self.assertLess(last.kwargs['follow_s'], base)
      self.assertAlmostEqual(last.kwargs['follow_s'], float(planner.mpc.params[0, 4]), delta=0.05)


class BoschAHumanPathTests(unittest.TestCase):
  """Regression: the Bosch-A HumanFollowing block once REASSIGNED bosch_a_mpc, dropping the gap's follow_seconds on Bosch-A cars."""
  def test_gap_follow_seconds_reaches_mpc_update_together_with_lead_paths(self):
    cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    base = float(get_T_FOLLOW(messages()[0]['selfdriveState'].personality))
    sentinel = object()
    planner = UpstreamPlanner(cp, init_v=20.0)
    planner.bosch_a_model_leads = object()  # ty: ignore[invalid-assignment]  # the Bosch-A human path is active
    planner.bosch_a_human = (  # ty: ignore[invalid-assignment]
      SimpleNamespace(upstream_lead_paths=lambda model, radar, x0: sentinel),
      SimpleNamespace(get_max_accel=lambda v: 1.0, applies=lambda personality: False, cap=lambda *a: 1.0),
      lambda sm, now, history: None,
      lambda: 0)
    calls = []
    planner.mpc.update = lambda *args, **kwargs: calls.append(kwargs)  # record only; the sentinel lead_paths is not solvable
    sm = live_frame()
    for index in range(8):
      now = stamp_frame(sm, index)
      planner.update(sm, now_ns=now, lane_change_policy=POLICY)
    self.assertEqual(len(calls), 8)
    for kwargs in calls:
      self.assertIs(kwargs['lead_paths'], sentinel)
    self.assertNotIn('follow_seconds', calls[0])  # ramp starts at the base gap: nothing to send yet
    self.assertTrue(any('follow_seconds' in kwargs for kwargs in calls))
    self.assertLess(calls[-1]['follow_seconds'], base)
    self.assertGreaterEqual(calls[-1]['follow_seconds'], 0.75)


class PortSwitchTests(unittest.TestCase):
  def test_create_is_none_on_icbm_or_without_openpilot_long(self):
    cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    self.assertIsNotNone(lane_change_gap_port.create('p', cp, icbm=False))
    self.assertIsNone(lane_change_gap_port.create('p', cp, icbm=True))
    self.assertIsNone(lane_change_gap_port.create('p', SimpleNamespace(openpilotLongitudinalControl=False), icbm=False))

  def test_port_returns_the_saved_policy_only_while_on(self):
    cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    with tempfile.TemporaryDirectory() as path:
      params = Params(path)
      port = lane_change_gap_port.create(params, cp)
      self.assertEqual(port.sample(BASE_NS), LaneChangePolicy())  # ty: ignore[missing-union-attribute]  # nothing saved: default On
      params.put(KEY, to_value(LaneChangePolicy(close_gap=False)), block=True)
      self.assertIsNone(port.sample(BASE_NS + 2_000_000_000))  # ty: ignore[missing-union-attribute]
      params.put(KEY, to_value(POLICY), block=True)
      self.assertEqual(port.sample(BASE_NS + 4_000_000_000), POLICY)  # ty: ignore[missing-union-attribute]


class DefaultTests(unittest.TestCase):
  def test_missing_value_reads_on_and_saved_off_reads_off(self):
    with tempfile.TemporaryDirectory() as path:
      params = Params(path)
      saved = read_saved(params)
      self.assertTrue(saved.valid and saved.readable)
      self.assertTrue(saved.policy.close_gap)
      self.assertTrue(LaneGapPreferences(params).sample(BASE_NS).close_gap)  # ty: ignore[missing-union-attribute]
      params.put(KEY, to_value(LaneChangePolicy(close_gap=False)), block=True)
      self.assertFalse(read_saved(params).policy.close_gap)
      self.assertIsNone(LaneGapPreferences(params).sample(BASE_NS))
      params.put(KEY, to_value(LaneChangePolicy(close_gap=True, close_gap_seconds=0.9)), block=True)
      self.assertEqual(read_saved(params).policy.close_gap_seconds, 0.9)
    self.assertTrue(LaneChangePolicy().close_gap)


class XcpDataFlowTests(unittest.TestCase):
  """On this car radarState.leadOne/leadTwo carry the XCP-assisted values (radard.py honda_bosch_a.leads); project() reads only those
  and radarState's own timestamp."""
  def test_an_xcp_paired_lead_reaches_the_gap_frame_unchanged_and_stale_radar_blocks_it(self):
    sm = live_frame()
    lead = sm['radarState'].leadOne
    lead.dRel, lead.vRel, lead.vLead, lead.vLeadK, lead.aLeadK = 14.2, -4.5, 15.5, 15.5, -1.1  # XCP-style closing, braking lead
    lead.radarTrackId = 7
    now = stamp_frame(sm, 0)
    frame = project(sm, now)
    self.assertTrue(frame.lead_present)  # ty: ignore[missing-union-attribute]
    self.assertAlmostEqual(frame.lead_accel_mps2, -1.1, places=5)  # ty: ignore[missing-union-attribute]
    self.assertEqual(frame.radar_ns, sm.logMonoTime['radarState'])  # ty: ignore[missing-union-attribute]
    sm.logMonoTime['radarState'] = now - 400_000_000  # radar older than 250 ms: no frame, so no reduction
    self.assertIsNone(project(sm, now))
    upstream = UpstreamPlanner(CarInterface.get_non_essential_params(CAR.HONDA_CIVIC), init_v=20.0)
    base = float(get_T_FOLLOW(sm['selfdriveState'].personality))
    for index in range(8):
      sm = live_frame()
      sm['radarState'].leadOne.aLeadK = 0.0
      now = stamp_frame(sm, index)
      sm.logMonoTime['radarState'] = now - 400_000_000
      upstream.update(sm, now_ns=now, lane_change_policy=POLICY)
      self.assertAlmostEqual(float(upstream.mpc.params[0, 4]), base)


if __name__ == '__main__':
  unittest.main()
