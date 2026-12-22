"""Faster Lead Takeoff at the upstream (OP) planner: the port module and its cap.

The port (starpilot/longitudinal/lead_takeoff_op.py) reuses the StarPilot pieces (lead_takeoff's
LeadTakeoff/project and TakeoffPreferences, imported). These tests run without the acados MPC or the
cereal messaging stack: they drive the port with scripted service frames and compare its outputs
against the StarPilot LeadTakeoff run on the same frames.
"""
import os
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from opendbc.car import ACCEL_MAX_TAKEOFF
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from openpilot.starpilot.longitudinal.lead_takeoff import Frame, Lead, LeadTakeoff, TAKEOFF_RAMP_RATE
from openpilot.starpilot.longitudinal.lead_takeoff_op import (OpLeadTakeoff, TAKEOFF_TOTAL_BP, TAKEOFF_TOTAL_MAX,
                                                              model_y_gate, takeoff_cap)
from openpilot.starpilot.longitudinal.lead_takeoff_preferences import KEY, TakeoffPreferences

NOW = 100_000_000_000
DRIVE = NOW - 10_000_000_000
FOLLOW = 1.45
SERVICES = ('carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')
# The OP planner's stock cruise table (upstream/planner.py: A_CRUISE_MAX_VALS / A_CRUISE_MAX_BP)
BASE_VALS, BASE_BP = [1.6, 1.2, 0.8, 0.6], [0., 10., 25., 40.]


class FakeSm(dict):
  """A submaster lookalike: service messages by name, validity and timestamps by attribute."""


class FakeParams:
  def __init__(self, directory):
    self.directory = directory

  def get_param_path(self, key):
    return os.path.join(self.directory, key)


def save(params, key, value):
  with open(os.path.join(params.directory, key), 'wb') as sink:
    sink.write(value)


def make_lead(*, present=True, distance=4.5, speed=.8, accel=.25, probability=.99, track=7, y=0.):
  return NS(present=present, radarTrackId=track, radar=True, modelProb=probability, dRel=distance,
            vLead=speed, vLeadK=speed, aLeadK=accel, yRel=y)


def make_sm(now, *, v_ego=0., standstill=True, lead=None, model_accel=0., enabled=True, long_active=True,
            force_decel=False, blinker=False):
  sm = FakeSm({
    'carState': NS(vEgo=v_ego, aEgo=0., standstill=standstill, canValid=True, canTimeout=False, gasPressed=False,
                   brakePressed=False, leftBlinker=blinker, rightBlinker=False),
    'carControl': NS(longActive=long_active, orientationNED=[0., 0., 0.]),
    'controlsState': NS(forceDecel=force_decel),
    'selfdriveState': NS(enabled=enabled, experimentalMode=False),
    'radarState': NS(leadOne=lead if lead is not None else make_lead(present=False), leadTwo=make_lead(present=False)),
    'modelV2': NS(leadsV3=(), action=NS(desiredAcceleration=model_accel, shouldStop=False)),
  })
  sm.logMonoTime = dict.fromkeys(SERVICES, now - 5000000)
  sm.recv_time = dict.fromkeys(SERVICES, (now - 5000000) / 1000000000.0)
  sm.valid = dict.fromkeys(SERVICES, True)
  sm.alive = dict.fromkeys(SERVICES, True)
  return sm


def make_cp(fingerprint=None):
  cp = HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC)
  cp.openpilotLongitudinalControl = True
  if fingerprint is not None:
    cp.carFingerprint = fingerprint
  return cp


class PortOwner:
  """The port with a real saved setting behind it, one temp dir per test."""

  def __init__(self, values, fingerprint=None):
    directory = tempfile.TemporaryDirectory()
    self.params = FakeParams(directory.name)
    for key, value in values.items():
      save(self.params, key, value)
    self.port = OpLeadTakeoff(TakeoffPreferences(self.params))
    self.cp = make_cp(fingerprint)
    self._cleanup = directory.cleanup

  def close(self):
    self._cleanup()


class CapTests(unittest.TestCase):
  def test_takeoff_cap_matches_the_starpilot_computation(self):
    # StarPilot planner's get_max_accel(v_ego, faster_takeoffs=True), longitudinal_planner.py:88-90
    for v_ego in (0., 1., 2., 4.99, 5., 7., 10., 15., 25., 40., 60.):
      base = float(np.interp(v_ego, BASE_BP, BASE_VALS))
      expected = float(np.interp(v_ego, [5., 10.], [ACCEL_MAX_TAKEOFF, base]))
      self.assertEqual(takeoff_cap(v_ego, base), expected)

  def test_takeoff_cap_raises_below_ten_mps_and_matches_the_base_above(self):
    for v_ego in (0., 2., 5., 7.99):
      base = float(np.interp(v_ego, BASE_BP, BASE_VALS))
      self.assertGreater(takeoff_cap(v_ego, base), base)
    base = float(np.interp(10., BASE_BP, BASE_VALS))
    self.assertEqual(takeoff_cap(10., base), base)

  def test_total_table_is_the_starpilot_one(self):
    self.assertEqual(TAKEOFF_TOTAL_BP, [0., 5., 10., 20., 40.])
    self.assertEqual(TAKEOFF_TOTAL_MAX, [3.5, 3.5, 3.5, 1.7, 3.2])


class SavedSettingTests(unittest.TestCase):
  def setUp(self):
    # saved_source's O_NONBLOCK open flag has no Windows constant; it is a no-op for the regular files here
    patcher = patch.object(os, 'O_NONBLOCK', 0, create=True)
    patcher.start()
    self.addCleanup(patcher.stop)


class PreferenceTests(SavedSettingTests):
  def prefs(self, values):
    owner = PortOwner(values)
    self.addCleanup(owner.close)
    return owner.port

  def test_off_when_absent_zero_or_safe_mode(self):
    for values in ({}, {KEY: b'0'}, {KEY: b'1', 'SafeMode': b'1'}):
      with self.subTest(values=values):
        self.assertFalse(self.prefs(values).sample(make_cp(), make_sm(NOW), NOW))

  def test_on_with_byte_one(self):
    self.assertTrue(self.prefs({KEY: b'1'}).sample(make_cp(), make_sm(NOW), NOW))
    self.assertTrue(self.prefs({KEY: b'1', 'SafeMode': b'0'}).sample(make_cp(), make_sm(NOW), NOW))


class PortTests(SavedSettingTests):
  def setUp(self):
    super().setUp()
    # The fake model has no path for the standstill light check; these tests take it as clear (False) unless they set it
    self.light = patch('openpilot.starpilot.longitudinal.lead_takeoff_op.standstill_takeoff_light', return_value=False)
    self.light_check = self.light.start()
    self.addCleanup(self.light.stop)

  def owner(self, values, fingerprint=None):
    owner = PortOwner(values, fingerprint)
    self.addCleanup(owner.close)
    return owner

  def test_setting_off_is_inert_and_resets_state(self):
    owner = self.owner({})
    sm = make_sm(NOW, lead=make_lead())
    self.assertFalse(owner.port.sample(owner.cp, sm, NOW))
    self.assertFalse(owner.port.enabled)
    self.assertEqual(vars(owner.port.lead_takeoff), vars(LeadTakeoff()))
    # the stock cap path: the takeoff cap is not applied
    self.assertFalse(owner.port.sample(owner.cp, sm, NOW + 50_000_000))

  def test_sample_applies_the_model_y_gate(self):
    owner = self.owner({KEY: b'1'}, fingerprint='TESLA_MODEL_Y')
    self.assertFalse(owner.port.sample(owner.cp, make_sm(NOW, lead=make_lead(present=False)), NOW))
    self.assertTrue(owner.port.enabled)  # the setting is on; the gate keeps faster_takeoffs off
    self.assertFalse(owner.port.sample(owner.cp, make_sm(NOW, lead=make_lead(), blinker=True), NOW + 50_000_000))
    self.assertTrue(owner.port.sample(owner.cp, make_sm(NOW, lead=make_lead()), NOW + 100_000_000))

  def test_on_lead_departing_from_standstill_matches_starpilot(self):
    owner = self.owner({KEY: b'1'})
    reference = LeadTakeoff()
    outputs = []
    for tick in range(25):
      now = NOW + tick * 50_000_000
      sm = make_sm(now, lead=make_lead())
      self.assertTrue(owner.port.sample(owner.cp, sm, now))
      # The frame the port builds: eligible, standstill, no block, the raised cap (3.5 at 0 m/s)
      frame = Frame(now, now - 5_000_000, DRIVE, True, True, 0., 0., 0., 3.5, FOLLOW, (Lead(0, 7, True, .99, 4.5, .8, .25, 0.),))
      result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=0., should_stop=True,
                               faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                               ceiling=3.5, base_cap=1.6, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                               fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
      self.assertEqual(result, reference.step(True, frame, 0., True), tick)
      outputs.append(result)
    self.assertEqual(outputs[:7], [(0., True)] * 7)  # the 350 ms departure confirmation
    self.assertEqual(outputs[7], (0.25, False))  # the ramp's first .25 m/s^2 frame
    self.assertEqual(outputs[-1], (3.5, False))  # up to the raised cap, not the stock 1.6
    self.assertTrue(any(out[0] > 1.6 for out in outputs))  # above the stock base cap

  def test_light_unknown_or_holding_blocks_the_takeoff(self):
    # StarPilot's no-perception path: unknown (None) is not observed and a held car (True) is a light; both block
    for light in (None, True):
      self.light_check.return_value = light
      owner = self.owner({KEY: b'1'})
      for tick in range(25):
        now = NOW + tick * 50_000_000
        sm = make_sm(now, lead=make_lead())
        self.assertTrue(owner.port.sample(owner.cp, sm, now))
        result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=0., should_stop=True,
                                 faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                                 ceiling=3.5, base_cap=1.6, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                                 fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
        self.assertEqual(result, (0., True), (light, tick))
      self.light_check.assert_called_with(sm['modelV2'], sm['carState'])

  def test_force_stop_plan_forcing_or_stopping_blocks_the_takeoff(self):
    for plan in (NS(forcing=True, should_stop=False), NS(forcing=False, should_stop=True)):
      owner = self.owner({KEY: b'1'})
      for tick in range(25):
        now = NOW + tick * 50_000_000
        sm = make_sm(now, lead=make_lead())
        self.assertTrue(owner.port.sample(owner.cp, sm, now))
        result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=0., should_stop=True,
                                 faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                                 ceiling=3.5, base_cap=1.6, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                                 fcw=False, allow_throttle=True, curve_offset=0., solution_status=0, force_stop_plan=plan)
        self.assertEqual(result, (0., True), (plan, tick))

  def test_on_no_lead_leaves_target_unchanged(self):
    owner = self.owner({KEY: b'1'})
    for tick in range(4):
      now = NOW + tick * 50_000_000
      sm = make_sm(now, lead=make_lead(present=False))
      self.assertTrue(owner.port.sample(owner.cp, sm, now))
      target = 0.123
      result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=target, should_stop=True,
                               faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                               ceiling=3.5, base_cap=1.6, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                               fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
      self.assertIs(result[0], target)
      self.assertIs(result[1], True)

  def test_on_lead_not_moving_leaves_target_unchanged(self):
    owner = self.owner({KEY: b'1'})
    for tick in range(12):
      now = NOW + tick * 50_000_000
      sm = make_sm(now, lead=make_lead(speed=0., accel=0.))
      self.assertTrue(owner.port.sample(owner.cp, sm, now))
      target = 0.
      result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=target, should_stop=True,
                               faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                               ceiling=3.5, base_cap=1.6, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                               fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
      self.assertIs(result[0], target)
      self.assertIs(result[1], True)

  def test_on_above_the_speed_range_leaves_target_unchanged(self):
    owner = self.owner({KEY: b'1'})
    for tick in range(4):
      now = NOW + tick * 50_000_000
      sm = make_sm(now, v_ego=3., standstill=False, lead=make_lead(speed=3.8))
      self.assertTrue(owner.port.sample(owner.cp, sm, now))
      target = -0.2
      result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=target, should_stop=False,
                               faster_takeoffs=True, v_ego=3., v_cruise=27.8, steer_angle=0., experimental=False,
                               ceiling=3.5, base_cap=1.2, mpc_accel=0., follow_seconds=FOLLOW, reset_state=False,
                               fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
      self.assertIs(result[0], target)
      self.assertIs(result[1], False)

  def test_rate_limit_honoured(self):
    owner = self.owner({KEY: b'1'})
    lead = make_lead(distance=5., speed=1., accel=.5)
    outputs = []
    for tick in range(20):
      now = NOW + tick * 50_000_000
      sm = make_sm(now, lead=lead, model_accel=0.2)
      self.assertTrue(owner.port.sample(owner.cp, sm, now))
      result = owner.port.step(sm, owner.cp, now_ns=now, drive_id=DRIVE, target=0.2, should_stop=False,
                               faster_takeoffs=True, v_ego=0., v_cruise=27.8, steer_angle=0., experimental=False,
                               ceiling=3.5, base_cap=1.6, mpc_accel=0.2, follow_seconds=FOLLOW, reset_state=False,
                               fcw=False, allow_throttle=True, curve_offset=0., solution_status=0)
      outputs.append(result[0])
    self.assertEqual(outputs[0], 0.45)  # the breakaway latches at the cap, the slew starts at .2 + .25
    self.assertEqual(outputs[-1], 3.5)
    for delta in (b - a for a, b in zip(outputs, outputs[1:], strict=False)):
      self.assertLessEqual(delta, TAKEOFF_RAMP_RATE * 0.05 + 1e-9)

  def test_model_y_gate(self):
    cp = make_cp('TESLA_MODEL_Y')
    self.assertTrue(model_y_gate(cp, make_sm(NOW, lead=make_lead())))
    self.assertFalse(model_y_gate(cp, make_sm(NOW, lead=make_lead(present=False))))
    self.assertFalse(model_y_gate(cp, make_sm(NOW, lead=make_lead(), blinker=True)))
    self.assertTrue(model_y_gate(make_cp(), make_sm(NOW, lead=make_lead(present=False))))


class PlannerdDriveIdTests(unittest.TestCase):
  def subscriptions(self, *, op_long, slc=False):
    """Run plannerd.main() up to its SubMaster and return the services and the alive-ignore list."""
    from openpilot.starpilot.longitudinal.upstream import plannerd
    captured = {}

    class Stop(Exception):
      pass

    def submaster(services, **kwargs):
      captured.update(services=list(services), ignore_alive=list(kwargs.get('ignore_alive', [])))
      raise Stop
    cp = NS(brand='honda', openpilotLongitudinalControl=op_long)
    mod = 'openpilot.starpilot.longitudinal.upstream.plannerd.'
    with (patch(mod + 'config_realtime_process'), patch(mod + 'Params'),
          patch(mod + 'messaging.log_from_bytes', return_value=cp),
          patch('openpilot.starpilot.car.honda.icbm_planner.icbm_planner_active', return_value=False),
          patch('openpilot.starpilot.longitudinal.developer_tuning.read_tuning', return_value=None),
          patch(mod + 'TakeoffPreferences'), patch(mod + 'OpLeadTakeoff'), patch(mod + 'LongitudinalPlanner'),
          patch(mod + 'LaneDepartureWarning'), patch(mod + 'slc_transport_capable', return_value=slc),
          patch(mod + 'SavedSlcLifecycle'), patch(mod + 'messaging.PubMaster'),
          patch(mod + 'messaging.SubMaster', side_effect=submaster)):
      with self.assertRaises(Stop):
        plannerd.main()
    return captured

  def test_takeoff_port_gets_device_state_with_slc_off(self):
    got = self.subscriptions(op_long=True)
    self.assertIn('deviceState', got['services'])
    self.assertIn('deviceState', got['ignore_alive'])  # optional: never holds the native inputs back
    self.assertEqual(got['services'].count('deviceState'), 1)

  def test_no_device_state_without_the_port(self):
    self.assertNotIn('deviceState', self.subscriptions(op_long=False)['services'])

  def test_slc_on_subscribes_device_state_once(self):
    self.assertEqual(self.subscriptions(op_long=True, slc=True)['services'].count('deviceState'), 1)


if __name__ == "__main__":
  unittest.main()
