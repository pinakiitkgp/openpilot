import unittest
from dataclasses import replace
from types import SimpleNamespace as NS

from openpilot.starpilot.curve_speed.runtime import DriverEvent, Frame, Runtime
from openpilot.starpilot.curve_speed.status import StatusPublisher, observation
from openpilot.starpilot.curve_speed.target import CurveProfile, EGO_HEADROOM, TARGET_DOWN_RATE


BASE = 10_000_000_000


def frame(n: int, **kwargs) -> Frame:
  now = BASE + n * 50_000_000
  profile = CurveProfile((0.01,), (0.0,), now)
  return replace(Frame(now, now, True, profile, True, True, True, False, 30.0, 25.0,
                       0.01, False, False, False, False, 1, False), **kwargs)


def arm_selected(rt: Runtime) -> None:
  for n in range(1, 27):
    item = frame(n)
    rt.step(item)
    rt.confirm_applied(item.now_ns, applied=True)
  assert rt.was_controlling


class TestStockCurveEntry(unittest.TestCase):
  def setUp(self):
    self.rt = Runtime(enabled=True)
    self.rt.entry_lateral_accel = 2.8

  def sample(self, n, k, *, speed=33.5, cruise=33.5, model_tick=None, **kwargs):
    stamp = BASE + (n if model_tick is None else model_tick) * 50_000_000
    item = frame(n, profile=CurveProfile((k,), (0.0,), stamp), model_ns=stamp, ego_mps=speed,
                 cruise_mps=cruise, measured_curvature=k, **kwargs)
    result = self.rt.step(item)
    self.rt.confirm_applied(item.now_ns, applied=result.ceiling_mps is not None)
    return result

  def test_broad_bend_and_isolated_spikes_do_not_claim_control(self):
    for n in range(1, 100):
      k = 0.008 if n in (40, 41) else 0.0023
      result = self.sample(n, k, blinker=30 <= n <= 60)
      self.assertLess(result.candidate_mps, 33.5)
      self.assertIsNone(result.ceiling_mps)
      self.assertFalse(self.rt.was_controlling or self.rt.glow)
    self.assertAlmostEqual(self.rt.filter.target, 33.5)

  def test_freeway_entry_threshold_at_75_mph(self):
    # At 75 mph the 2.8 m/s² entry threshold falls between 400 and 405 m.
    speed = 75 * .44704
    for radius in (350., 400., 405., 450., 550., 700., 1000.):
      with self.subTest(radius=radius):
        self.rt.reset()
        capped = False
        for n in range(1, 61):
          result = self.sample(n, 1. / radius, speed=speed, cruise=speed)
          capped |= result.ceiling_mps is not None
        self.assertEqual(capped, radius <= 400.)

  def test_three_of_five_recent_frames_allow_a_sustained_bend(self):
    for n, k in enumerate((0.0027, 0.0022, 0.0027, 0.0022, 0.0027), 1):
      result = self.sample(n, k, speed=30.)
      self.assertEqual(result.ceiling_mps is not None, n == 5)

  def test_repeat_releases_stock_ceiling_on_driver_input_or_loss_of_control(self):
    self.rt.no_lead = True
    for changes in ({'brake_pressed': True}, {'gas_pressed': True}, {'long_active': False},
                    {'force_decel': True}, {'following_lead': True}, {'event': True}):
      with self.subTest(changes=changes):
        self.rt.reset()
        arm_selected(self.rt)
        last = frame(26)
        now = last.now_ns + 50_000_000
        event = DriverEvent('wheel', 1, now, 'curveAccelPress', 'accel', now) if 'event' in changes else None
        repeat = replace(last, now_ns=now, **({} if event else changes))
        self.assertIsNone(self.rt.step(repeat, event=event).ceiling_mps)
        self.assertIsNone(self.rt.filter.target)

  def test_signaled_exit_qualifies_before_turn_in(self):
    # The model sees the ramp while the car is still travelling straight.
    for n in range(1, 7):
      item = frame(n, blinker=True, measured_curvature=0.0)
      result = self.rt.step(item)
      self.rt.confirm_applied(item.now_ns, applied=result.ceiling_mps is not None)
      self.assertEqual(result.ceiling_mps is not None, n >= 3)
    self.assertIsNone(self.rt.step(frame(7, blinker=True, brake_pressed=True)).ceiling_mps)

  def test_signaled_exit_does_not_start_from_distant_freeway_cruise(self):
    # The car slowed to 25 m/s behind a lead while cruise stayed at 33.5 m/s.
    for n in range(1, 21):
      self.assertIsNone(self.sample(n, 0.0, speed=25., blinker=True).ceiling_mps)
    self.assertAlmostEqual(self.rt.filter.target, 33.5)
    for n in range(21, 26):
      result = self.sample(n, 0.01, speed=25., blinker=n != 24)
      if n < 23:
        self.assertIsNone(result.ceiling_mps)
      else:
        self.assertAlmostEqual(result.ceiling_mps, 25. + EGO_HEADROOM - (n - 22) * TARGET_DOWN_RATE * .05)

  def test_signaling_does_not_reseed_an_existing_ceiling(self):
    self.sample(1, 0.0, speed=25.)
    for n in range(2, 11):
      previous = self.sample(n, 0.01, speed=25.).ceiling_mps
    self.assertGreater(previous, 25. + EGO_HEADROOM)
    for n in range(11, 21):
      current = self.sample(n, 0.01, speed=25., blinker=True).ceiling_mps
      self.assertAlmostEqual(current, previous - TARGET_DOWN_RATE * .05)
      previous = current

  def test_unconfirmed_frames_expire_even_with_valid_timing(self):
    # Samples at 0, 150 and 300 ms are individually valid, but too spread out.
    for n in (1, 4, 7):
      self.assertIsNone(self.sample(n, 0.004).ceiling_mps)

  def test_reset_does_not_reuse_entry_evidence(self):
    for exclusion in ({'inputs_fresh': False}, {'brake_pressed': True}, {'gas_pressed': True},
                      {'enabled': False}, {'long_active': False}, {'force_decel': True},
                      {'drive_id': 2}, {'model_tick': 2}, {'speed': float('nan')}):
      with self.subTest(exclusion=exclusion):
        self.rt.reset()
        for n in (1, 2):
          self.assertIsNone(self.sample(n, 0.006).ceiling_mps)
        self.assertIsNone(self.sample(3, 0.006, **exclusion).ceiling_mps)
        self.assertIsNone(self.sample(4, 0.006).ceiling_mps)

  def test_tight_loop_at_lower_speed_and_brake_override(self):
    # 16.7 m/s around 100 m radius stays below 2.8 m/s² but exceeds the learned comfort.
    for n in range(1, 30):
      result = self.sample(n, 0.01, speed=16.7, cruise=16.7)
    self.assertIsNotNone(result.ceiling_mps)
    self.assertLess(result.ceiling_mps, 16.7)
    self.assertIsNone(self.sample(30, 0.01, speed=16.7, cruise=16.7, brake_pressed=True).ceiling_mps)

  def test_active_limit_releases_when_the_curve_becomes_moderate(self):
    for n in range(1, 35):
      previous = self.sample(n, 0.004).ceiling_mps
    self.assertIsNotNone(previous)
    for n in range(35, 110):
      current = self.sample(n, 0.0023).ceiling_mps
      if previous is not None and current is not None:
        self.assertLessEqual(current - previous, 3.0 * 0.05 + 1e-9)
      previous = current
    self.assertIsNone(previous)


class TestCurveRuntime(unittest.TestCase):
  def test_clear_road_cruise_raise_is_not_a_ceiling(self):
    rt = Runtime(enabled=True)
    cruise = 15.0
    for n in range(1, 120):
      if n >= 28 and n % 14 == 0:
        cruise += 5 / 3.6
      straight = CurveProfile((0.0,), (0.0,), BASE + n * 50_000_000)
      self.assertIsNone(rt.step(frame(n, profile=straight, cruise_mps=cruise, ego_mps=14.0, measured_curvature=0.0)).ceiling_mps)

  def test_curve_right_after_cruise_raise_keeps_its_ceiling(self):
    rt = Runtime(enabled=True)
    for n in range(1, 40):
      now = BASE + n * 50_000_000
      profile = CurveProfile((0.0,), (0.0,), now) if n < 22 else CurveProfile((0.008,), (50.0,), now)
      cruise = 20.0 + (5 / 3.6 if n >= 21 else 0.0)
      ceiling = rt.step(frame(n, profile=profile, cruise_mps=cruise, ego_mps=19.0, measured_curvature=0.0)).ceiling_mps
      if n == 21:
        self.assertIsNone(ceiling)
        self.assertTrue(rt.cruise_lag)
      if n >= 22:
        self.assertIsNotNone(ceiling)
        self.assertEqual(ceiling, rt.filter.target)

  def test_cruise_raise_during_curve_release_keeps_its_ceiling(self):
    rt = Runtime(enabled=True)
    for n in range(1, 40):
      now = BASE + n * 50_000_000
      profile = CurveProfile((0.008,), (50.0,), now) if 20 <= n < 25 else CurveProfile((0.0,), (0.0,), now)
      cruise = 20.0 + (5 / 3.6 if n >= 26 else 0.0)
      result = rt.step(frame(n, profile=profile, cruise_mps=cruise, ego_mps=20.0, measured_curvature=0.0))
      self.assertFalse(rt.cruise_lag)
      if n >= 26 and rt.filter.target is not None and rt.filter.target < cruise - 0.5:
        self.assertEqual(result.ceiling_mps, rt.filter.target)

  def test_stale_frames_restart_clear_road_wait(self):
    rt = Runtime(enabled=True)
    for n in range(1, 30):
      rt.step(frame(n, profile=CurveProfile((0.0,), (0.0,), BASE + n * 50_000_000), cruise_mps=15.0, ego_mps=14.0,
                    measured_curvature=0.0))
    rt.step(frame(30, inputs_fresh=False, cruise_mps=15.0, ego_mps=14.0, measured_curvature=0.0))
    self.assertEqual(rt.clear_ns, 0)
    rt.step(frame(31, profile=CurveProfile((0.0,), (0.0,), BASE + 31 * 50_000_000), cruise_mps=15.0 + 5 / 3.6,
                  ego_mps=14.0, measured_curvature=0.0))
    self.assertFalse(rt.cruise_lag)

  def test_disabled_diagnostic_has_no_authority(self):
    result = Runtime(enabled=False).step(frame(1))
    assert result.candidate_mps is not None
    self.assertLess(result.candidate_mps, 30.0)
    self.assertIsNone(result.ceiling_mps)

  def test_qualified_cap_and_axis_exclusions(self):
    rt = Runtime(enabled=True)
    self.assertIsNotNone(rt.step(frame(1)).ceiling_mps)
    self.assertIsNone(rt.step(frame(2, system_longitudinal=False)).ceiling_mps)
    self.assertIsNone(rt.step(frame(3, force_decel=True)).ceiling_mps)
    self.assertIsNotNone(rt.step(frame(4, blinker=True)).ceiling_mps)
    self.assertIsNone(rt.step(frame(5, long_active=False)).ceiling_mps)

  def test_manual_gas_releases_cap_even_when_long_active_stays_true(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    self.assertIsNone(rt.step(frame(27, gas_pressed=True)).ceiling_mps)
    self.assertIsNone(rt.step(frame(28, gas_pressed=False)).ceiling_mps)
    self.assertTrue(rt.override)

  def test_candidate_loses_to_other_cap_and_cannot_claim_feedback(self):
    rt = Runtime(enabled=True)
    for n in range(1, 27):
      item = frame(n)
      self.assertIsNotNone(rt.step(item).ceiling_mps)
      self.assertTrue(rt.confirm_applied(item.now_ns, applied=False))
    self.assertFalse(rt.was_controlling)
    rt.step(frame(27, brake_pressed=True, long_active=False))
    self.assertEqual(rt.curve.revision, 0)
    self.assertFalse(rt.glow)

  def test_glow_starts_with_a_shallow_applied_cap_and_bridges_a_brief_outbid(self):
    rt = Runtime(enabled=True)

    def run(n: int, applied: bool):
      item = frame(n, ego_mps=29.6)
      result = rt.step(item)
      rt.confirm_applied(item.now_ns, applied=applied)
      return result

    for n in range(1, 6):
      result = run(n, True)
    assert result.ceiling_mps is not None
    self.assertGreater(result.ceiling_mps, 29.0)
    self.assertFalse(rt.was_controlling)
    self.assertTrue(rt.glow)
    run(6, False)
    self.assertTrue(rt.glow)
    run(7, True)
    for n in range(8, 18):
      run(n, False)
    self.assertTrue(rt.glow)
    run(18, False)
    self.assertFalse(rt.glow)

  def test_accel_press_latches_override_and_confirmation_does_not(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    press = DriverEvent('card-a', 1, BASE + 26 * 50_000_000, 'curveAccelPress', 'accel', BASE + 26 * 50_000_000)
    self.assertIsNone(rt.step(frame(27), event=press).ceiling_mps)
    self.assertIsNone(rt.step(frame(28)).ceiling_mps)
    self.assertTrue(rt.override)
    # An old producer session cannot reset the high-water mark.
    replay = DriverEvent('card-old', 3, BASE + 26 * 50_000_000, 'curveAccelPress', 'accel', BASE + 26 * 50_000_000)
    rt.step(frame(29), event=replay)
    self.assertEqual(rt.event_session, 'card-a')
    rt.step(frame(30, measured_curvature=0.0, profile=CurveProfile((0.0,), (0.0,), BASE + 30 * 50_000_000)))
    self.assertFalse(rt.override)

  def test_blinker_does_not_reset_curve_target_before_turn_in(self):
    rt = Runtime(enabled=True)
    reference = Runtime(enabled=True)
    for n in range(1, 41):
      item = frame(n, measured_curvature=0.0)
      expected = reference.step(item)
      result = rt.step(replace(item, blinker=10 <= n <= 35))
      self.assertIsNotNone(result.ceiling_mps)
      self.assertEqual(result.ceiling_mps, expected.ceiling_mps)
      for controller in (rt, reference):
        controller.confirm_applied(item.now_ns, applied=True)

  def test_signaled_manual_turn_still_excludes_passive_learning(self):
    rt = Runtime(enabled=True)
    for n in range(1, 81):
      result = rt.step(frame(n, blinker=True, long_active=False))
      self.assertIsNone(result.ceiling_mps)
      self.assertFalse(result.training)
    self.assertEqual(result.learning_reason, 'learning_indicator_active')
    self.assertEqual(rt.curve.revision, 0)

  def test_stale_future_duplicate_and_gap_release(self):
    rt = Runtime(enabled=True)
    self.assertIsNotNone(rt.step(frame(1)).ceiling_mps)
    self.assertIsNone(rt.step(frame(2, model_ns=BASE + 50_000_000)).ceiling_mps)
    self.assertIsNone(rt.step(frame(3, model_ns=BASE + 500_000_000)).ceiling_mps)
    self.assertIsNotNone(rt.step(frame(4)).ceiling_mps)
    self.assertIsNotNone(rt.step(frame(20)).ceiling_mps)  # discontinuity resets filter, then fresh frame can rearm

  def test_repeated_model_frame_holds_ceiling_then_expires(self):
    rt = Runtime(enabled=True)
    for n in range(1, 4):
      last = frame(n)
      first = rt.step(last)
      rt.confirm_applied(last.now_ns, applied=True)
    self.assertIsNotNone(first.ceiling_mps)

    def repeat(n: int) -> Frame:
      return frame(n, model_ns=last.model_ns, profile=CurveProfile((0.01,), (0.0,), last.model_ns))

    # Planner tick with no new model frame: ceiling and reason survive, flicker pattern ON/dup/ON/dup.
    for n in range(4, 10, 2):
      dup = rt.step(repeat(n))
      self.assertIsNotNone(dup.ceiling_mps)
      self.assertEqual(dup.reason, 'available')
      rt.confirm_applied(repeat(n).now_ns, applied=True)
      new = rt.step(frame(n + 1))
      self.assertIsNotNone(new.ceiling_mps)
      rt.confirm_applied(frame(n + 1).now_ns, applied=True)
      last = frame(n + 1)
    # Bound: repeats keep the ceiling only while the step bound holds, then drop it.
    base = frame(20)
    rt.step(base)
    rt.confirm_applied(base.now_ns, applied=True)
    stale_profile = CurveProfile((0.01,), (0.0,), base.model_ns)
    results = [rt.step(frame(20 + k, model_ns=base.model_ns, profile=stale_profile)).ceiling_mps is not None
               for k in range(1, 6)]
    self.assertEqual(results, [True, True, True, False, False])

  def test_repeated_model_frame_with_other_invalid_evidence_still_drops(self):
    for override in ({'inputs_fresh': False}, {'profile': None}):
      with self.subTest(override=override):
        rt = Runtime(enabled=True)
        for n in range(1, 4):
          last = frame(n)
          rt.step(last)
        kwargs = {'model_ns': last.model_ns, 'profile': CurveProfile((0.01,), (0.0,), last.model_ns), **override}
        dup = frame(4, **kwargs)
        self.assertIsNone(rt.step(dup).ceiling_mps)

  def test_isolated_stale_frame_holds_target_without_ceiling(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    held = rt.filter.target
    assert held is not None
    stale = frame(27, inputs_fresh=False)
    self.assertIsNone(rt.step(stale).ceiling_mps)
    rt.confirm_applied(stale.now_ns, applied=False)
    self.assertTrue(rt.was_controlling)
    self.assertTrue(rt.glow)
    self.assertEqual(rt.filter.target, held)
    resumed = rt.step(frame(28)).ceiling_mps
    assert resumed is not None
    self.assertLessEqual(resumed, held)

  def test_stale_hold_publishes_valid_glowing_status(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    stale = frame(27, inputs_fresh=False)
    result = rt.step(stale)
    rt.confirm_applied(stale.now_ns, applied=False)
    planner = NS(last_curve_ceiling_applied=False, last_curve_ceiling_status='absent')
    event = StatusPublisher().attach(None, NS(runtime=rt), result, planner, now_ns=stale.now_ns,
                                     model_ns=frame(26).now_ns, persistence_status='idle')
    status = observation(event.slcState, stale.now_ns)
    assert status is not None
    self.assertTrue(status.glow)
    self.assertFalse(status.controlling)

  def test_stale_hold_expires_after_max_step(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    for n in range(27, 31):
      item = frame(n, inputs_fresh=False)
      rt.step(item)
      rt.confirm_applied(item.now_ns, applied=False)
    self.assertIsNotNone(rt.filter.target)
    item = frame(31, inputs_fresh=False)
    rt.step(item)
    rt.confirm_applied(item.now_ns, applied=False)
    self.assertIsNone(rt.filter.target)
    self.assertFalse(rt.glow)
    self.assertFalse(rt.was_controlling)

  def test_gas_override_during_stale_hold_still_latches(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    stale = frame(27, inputs_fresh=False, gas_pressed=True)
    rt.step(stale)
    rt.confirm_applied(stale.now_ns, applied=False)
    self.assertIsNone(rt.step(frame(28, gas_pressed=True)).ceiling_mps)
    self.assertTrue(rt.override)

  def test_invalid_document_never_learns_or_persists(self):
    rt = Runtime({'version': 1, 'buckets': {'nan': {'average': 2.0, 'count': 1}}}, enabled=True)
    self.assertFalse(rt.document_valid)
    for n in range(1, 70):
      result = rt.step(frame(n, long_active=False))
    self.assertIsNone(result.ceiling_mps)
    self.assertIsNone(result.dirty_revision)
    self.assertEqual(rt.curve.revision, 0)

  def test_stale_settle_resets_and_disabled_feedback_stays_clean(self):
    rt = Runtime(enabled=True)
    for n in range(1, 35):
      rt.step(frame(n, long_active=False))
    self.assertEqual(rt.curve.revision, 0)
    rt.step(frame(35, inputs_fresh=False, long_active=False))
    for n in range(36, 68):
      rt.step(frame(n, long_active=False))
    self.assertEqual(rt.curve.revision, 0)
    rt.enabled = False
    rt.step(frame(68, brake_pressed=True, long_active=False))
    self.assertEqual(rt.curve.revision, 0)

  def test_disable_during_active_curve_does_not_nudge(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    rt.enabled = False
    result = rt.step(frame(27, brake_pressed=True, long_active=False))
    self.assertIsNone(result.ceiling_mps)
    self.assertEqual(rt.curve.revision, 0)
    self.assertFalse(rt.override)

  def test_sLC_confirmation_does_not_nudge(self):
    rt = Runtime(enabled=True)
    rt.step(frame(1))
    event = DriverEvent('card', 1, BASE + 50_000_000, 'confirmationAccept', 'accel', BASE + 50_000_000)
    rt.step(frame(2), event=event)
    self.assertEqual(rt.curve.revision, 0)
    self.assertEqual(rt.watch_until_ns, 0)

  def test_brake_edge_nudges_once_but_transport_loss_does_not(self):
    rt = Runtime(enabled=True)
    arm_selected(rt)
    rt.step(frame(27, brake_pressed=True, long_active=False))
    self.assertEqual(rt.curve.revision, 1)
    rt.step(frame(28, brake_pressed=True, long_active=False))
    self.assertEqual(rt.curve.revision, 1)
    rt2 = Runtime(enabled=True)
    arm_selected(rt2)
    rt2.step(frame(27, inputs_fresh=False, long_active=False, brake_pressed=True))
    self.assertEqual(rt2.curve.revision, 0)

  def test_training_requires_driver_ownership_no_lead_and_quiet(self):
    rt = Runtime(enabled=True)
    for n in range(1, 150):
      rt.step(frame(n, long_active=False))
    self.assertGreater(rt.curve.revision, 0)
    revision = rt.curve.revision
    for n in range(150, 200):
      rt.step(frame(n, long_active=True))
    self.assertEqual(rt.curve.revision, revision)
    rt2 = Runtime(enabled=True, no_lead=True)
    self.assertIsNone(rt2.step(frame(1, following_lead=None)).ceiling_mps)
    self.assertIsNone(rt2.step(frame(2, following_lead=True)).ceiling_mps)
    self.assertIsNotNone(rt2.step(frame(3, following_lead=False)).ceiling_mps)

  def test_saturated_steering_takes_no_training_sample(self):
    free = Runtime(enabled=True)
    for n in range(1, 150):
      free.step(frame(n, long_active=False))
    self.assertGreater(free.curve.revision, 0)
    saturated = Runtime(enabled=True)
    for n in range(1, 150):
      result = saturated.step(frame(n, long_active=False, steer_saturated=True))
      self.assertFalse(result.training)
    self.assertEqual(saturated.curve.revision, 0)
    self.assertEqual(result.learning_reason, 'learning_steer_saturated')

  def test_learning_holds_after_radar_lead_dropout(self):
    rt = Runtime(enabled=True)
    for n in range(1, 130):
      rt.step(frame(n, long_active=False, tracking_lead=True))
    self.assertEqual(rt.curve.revision, 0)
    for n in range(130, 145):
      rt.step(frame(n, long_active=False, tracking_lead=False))
    self.assertEqual(rt.curve.revision, 0)
    for n in range(145, 210):
      rt.step(frame(n, long_active=False, tracking_lead=False))
    self.assertGreater(rt.curve.revision, 0)

  def test_filtered_tracking_and_following_have_separate_authority(self):
    rt = Runtime(enabled=True, no_lead=True)
    # A tracked but distant lead does not block the NoLead control gate;
    # it still blocks manual training.
    for n in range(1, 80):
      rt.step(frame(n, long_active=False, tracking_lead=True, following_lead=False))
    self.assertEqual(rt.curve.revision, 0)
    self.assertIsNotNone(rt.step(frame(80, tracking_lead=True, following_lead=False)).ceiling_mps)
    self.assertIsNone(rt.step(frame(81, tracking_lead=False, following_lead=True)).ceiling_mps)
    self.assertIsNone(rt.step(frame(82, tracking_lead=False, following_lead=None)).ceiling_mps)

  def test_drive_change_resets_event_and_target(self):
    rt = Runtime(enabled=True)
    rt.step(frame(1))
    self.assertIsNotNone(rt.filter.target)
    result = rt.step(frame(2, drive_id=2, inputs_fresh=False))
    self.assertIsNone(result.ceiling_mps)
    self.assertIsNone(rt.filter.target)
    old = DriverEvent('old-card', 1, BASE + 50_000_000, 'curveAccelPress', 'accel', BASE + 50_000_000)
    rt.step(frame(3, drive_id=2), event=old)
    self.assertEqual(rt.event_session, '')


if __name__ == '__main__':
  unittest.main()
