"""The OP planner's minimal starpilotLongitudinalPlan while the Force Stop port is active.

No MPC: the builder (force_stop_port.companion), the hold alert, the distance braking and the planner's
publish() are pure Python. The compiled modules (acados solver, casadi, msgq, libparams_c, setproctitle,
fcntl) are stubbed only where this machine lacks them, so the same file runs on the device and on Linux.
"""
import importlib
import sys
import time
import types
from typing import Any, cast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = Path(__file__).parents[4]
for _repo in ('opendbc_repo', 'msgq_repo'):
  sys.path.insert(0, str(ROOT / _repo))


def _stub_if_missing(name, **attrs):
  try:
    return importlib.import_module(name)
  except Exception:
    sys.modules.pop(name, None)
    module = types.ModuleType(name)
    for key, value in attrs.items():
      setattr(module, key, value)
    sys.modules[name] = module
    return module


class _Anything:
  def __init__(self, *args, **kwargs):
    pass

  def __call__(self, *args, **kwargs):
    return self

  def __getattr__(self, name):
    return _Anything()


class _FakeParams:
  def __init__(self, *args, **kwargs):
    pass

  def get(self, key, **kwargs):
    return None


_stub_if_missing('setproctitle', getproctitle=lambda: '', setproctitle=lambda title: None)
_stub_if_missing('fcntl')
_stub_if_missing('casadi', SX=_Anything, vertcat=lambda *args: None)
_stub_if_missing('openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx',
                 AcadosOcpSolverCython=_Anything)
_stub_if_missing('msgq._ipc', Poller=_Anything, SubSocket=_Anything, PubSocket=_Anything, SocketEventHandle=_Anything,
                 toggle_fake_events=_Anything, set_fake_prefix=_Anything, get_fake_prefix=_Anything,
                 delete_fake_prefix=_Anything, wait_for_one_event=_Anything,
                 MultiplePublishersError=type('MultiplePublishersError', (Exception,), {}),
                 IpcError=type('IpcError', (Exception,), {}))
_stub_if_missing('openpilot.common.params', Params=_FakeParams)


def _quiet_swaglog_without_unix_sockets():
  import socket
  if hasattr(socket, 'AF_UNIX'):
    return
  import openpilot.common.swaglog as swaglog
  swaglog.UnixDomainSocketHandler.emit = lambda self, record: None


_quiet_swaglog_without_unix_sockets()

import openpilot.cereal.messaging as messaging
from openpilot.starpilot.longitudinal.enhanced_stop_alert import HoldAlertState
from openpilot.starpilot.longitudinal.enhanced_stop_braking import current_braking
from openpilot.starpilot.longitudinal.upstream import force_stop_port as port
from openpilot.starpilot.longitudinal.upstream import planner as upstream_planner
from openpilot.starpilot.longitudinal.upstream import plannerd as upstream_plannerd

# One drive, one model frame, the companion published 20 ms after the model frame, sampled 10 ms later.
DRIVE = 1_000_000_000
MODEL_NS = DRIVE + 60_000_000
SOURCE_NS = MODEL_NS + 20_000_000
NOW = SOURCE_NS + 10_000_000
EPISODE_NS = DRIVE + 5_000_000


def plan(**changes):
  base = {'model_ns': MODEL_NS, 'speed_ceiling_mps': 0.0, 'obstacle_m': 0.0, 'forcing': True, 'should_stop': True,
              'tracked_distance_m': 0.0, 'approach_distance_m': 0.0, 'jerk_scale': 1.0, 'manual_hold': True,
              'resume_override': False, 'episode_ns': EPISODE_NS}
  base.update(changes)
  return NS(**base)


_ABSENT = object()


def build(instance=_ABSENT, *, distance_braking=True, drive_id=DRIVE):
  plan_send = messaging.new_message('longitudinalPlan')
  plan_send.logMonoTime = SOURCE_NS
  plan_send.valid = True
  plan_send.longitudinalPlan.modelMonoTime = MODEL_NS
  return port.companion(plan_send, plan() if instance is _ABSENT else instance, drive_id=drive_id,
                        distance_braking=distance_braking)


class SM(dict):
  pass


def sm_with(companion):
  plan_msg = messaging.new_message('longitudinalPlan')
  plan_msg.logMonoTime = SOURCE_NS
  plan_msg.valid = True
  plan_msg.longitudinalPlan.modelMonoTime = MODEL_NS
  plan_msg.longitudinalPlan.shouldStop = True
  sm = SM({
    'deviceState': NS(started=True, startedMonoTime=DRIVE),
    'carState': NS(canValid=True, canTimeout=False, brakePressed=False, gasPressed=False, standstill=True,
                   buttonEvents=[]),
    'carControl': NS(longActive=True),
    'modelV2': NS(),
    'longitudinalPlan': plan_msg.longitudinalPlan,
    'starpilotLongitudinalPlan': companion.starpilotLongitudinalPlan,
  })
  sm.logMonoTime = {'carState': MODEL_NS, 'deviceState': DRIVE + 10_000_000, 'modelV2': MODEL_NS,
                    'longitudinalPlan': SOURCE_NS, 'starpilotLongitudinalPlan': SOURCE_NS, 'carControl': SOURCE_NS}
  sm.recv_time = dict.fromkeys(sm.logMonoTime, NOW / 1000000000.0)
  sm.valid = dict.fromkeys(sm.logMonoTime, True)
  sm.alive = dict.fromkeys(sm.logMonoTime, True)
  sm.seen = dict.fromkeys(sm.logMonoTime, True)
  return sm


def test_holding_builds_the_message_and_the_alert_predicate_fires():
  companion = build()
  hold = companion.starpilotLongitudinalPlan
  assert hold.version == 1
  assert hold.forceStopHolding is True
  assert hold.driveStartMonoTime == DRIVE
  assert hold.modelMonoTime == MODEL_NS
  assert hold.sourcePlanMonoTime == companion.logMonoTime == SOURCE_NS
  assert hold.forceStopEpisodeMonoTime == EPISODE_NS
  assert companion.valid is True
  sm = sm_with(companion)
  cp = NS(openpilotLongitudinalControl=True, passive=False, dashcamOnly=False, notCar=False)
  assert HoldAlertState().active(sm, cp, sm['carState'], enabled=True, car_ns=MODEL_NS, car_valid=True, now_ns=NOW) is True


def test_no_hold_the_alert_predicate_stays_off():
  sm = sm_with(build(plan(manual_hold=False)))
  assert sm['starpilotLongitudinalPlan'].forceStopHolding is False
  cp = NS(openpilotLongitudinalControl=True, passive=False, dashcamOnly=False, notCar=False)
  assert HoldAlertState().active(sm, cp, sm['carState'], enabled=True, car_ns=MODEL_NS, car_valid=True, now_ns=NOW) is False


def test_no_plan_at_all_publishes_the_schema_defaults():
  hold = build(instance=None).starpilotLongitudinalPlan
  assert (hold.version, hold.forceStopHolding, hold.forceStopBraking, hold.forceStopEpisodeMonoTime) == (1, False, False, 0)


def test_every_other_field_stays_default():
  hold = build().starpilotLongitudinalPlan
  assert hold.departureAlertKind == 0
  assert hold.departureAlertMonoTime == 0
  assert hold.extraBoostMps2 == 0.0
  assert hold.plannerCruiseSpeed == 0.0
  assert hold.plannerCruiseSpeedValid is False


def test_distance_braking_consumer_accepts_the_message():
  assert current_braking(sm_with(build()), NOW) is True


def test_braking_bit_needs_the_car_gate_and_the_committed_stop():
  assert build(distance_braking=False).starpilotLongitudinalPlan.forceStopBraking is False
  assert build(plan(forcing=False)).starpilotLongitudinalPlan.forceStopBraking is False
  assert build(plan(should_stop=False)).starpilotLongitudinalPlan.forceStopBraking is False
  assert current_braking(sm_with(build(distance_braking=False)), NOW) is False


def test_display_stamp_validation_accepts_the_message():
  # runtime_snapshot.py e2e_slowdown / force-stop display chain, verbatim:
  companion = build()
  sm = sm_with(companion)
  hold = companion.starpilotLongitudinalPlan
  assert (hold.version == 1 and 0 < DRIVE == hold.driveStartMonoTime < hold.forceStopEpisodeMonoTime <=
          hold.modelMonoTime == sm['longitudinalPlan'].modelMonoTime <= hold.sourcePlanMonoTime ==
          sm.logMonoTime['longitudinalPlan'] == sm.logMonoTime['starpilotLongitudinalPlan'])


def bare_planner(force_stop_plan):
  planner = upstream_planner.LongitudinalPlanner.__new__(upstream_planner.LongitudinalPlanner)
  planner.mpc = cast(Any, NS(solve_time=0.0, source=0))
  planner.v_desired_trajectory = np.zeros(13)
  planner.a_desired_trajectory = np.zeros(13)
  planner.j_desired_trajectory = np.zeros(12)
  planner.fcw = False
  planner.output_a_target = 0.0
  planner.output_should_stop = False
  planner.allow_throttle = True
  planner.set_speed_assist_active = False
  planner.accel_boost_added = 0.0
  planner.force_stop_plan = force_stop_plan
  planner.update = lambda sm, **kwargs: None
  return planner


class Recorder:
  def __init__(self):
    self.sent = []

  def send(self, service, message):
    self.sent.append((service, message))


def fake_sm():
  sm = SM({'radarState': NS(leadOne=NS(present=False))})
  sm.logMonoTime = {'modelV2': MODEL_NS}
  sm.all_checks = lambda services=None: True
  return sm


def test_port_off_publishes_no_companion():
  pm = Recorder()
  bare_planner(None).publish(fake_sm(), pm)
  assert [service for service, _ in pm.sent] == ['longitudinalPlan']


def test_port_on_publishes_the_companion_from_the_port_plan():
  pm = Recorder()
  bare_planner(plan()).publish(fake_sm(), pm, starpilot_plan=(DRIVE, True))
  assert [service for service, _ in pm.sent] == ['longitudinalPlan', 'starpilotLongitudinalPlan']
  plan_msg, companion = pm.sent[0][1], pm.sent[1][1]
  hold = companion.starpilotLongitudinalPlan
  assert hold.version == 1
  assert hold.forceStopHolding is True
  assert hold.driveStartMonoTime == DRIVE
  assert hold.modelMonoTime == MODEL_NS
  assert hold.sourcePlanMonoTime == companion.logMonoTime == plan_msg.logMonoTime


class FakePort:
  def sample(self, sm, clocks, drive_id, follow_seconds, *, receive_clock=None, log=None):
    return plan(), 10.0


def _run_main(monkeypatch, *, force_stop):
  class EndLoop(Exception):
    pass
  drive_now = time.monotonic_ns() - 60_000_000
  model_now = time.monotonic_ns() - 25_000_000
  sent, publish_services = [], []

  class SM(dict):
    def __init__(self):
      super().__init__(deviceState=NS(started=True, startedMonoTime=drive_now),
                       selfdriveState=NS(personality=1), radarState=NS(leadOne=NS(present=False)),
                       modelV2=NS(), carState=NS(), carControl=NS())
      self.logMonoTime = {'deviceState': drive_now, 'modelV2': model_now}
      self.valid = {'deviceState': True}
      self.alive = {'deviceState': True}
      self.updated = {'modelV2': True}
      self.frame = 1
      self._frames = 0

    def update(self):  # ty: ignore[incompatible-method-override]  (SubMaster.update, not dict.update)
      self._frames += 1
      if self._frames > 1:
        raise EndLoop

    def all_checks(self, services=None):
      return True

  class PM:
    def __init__(self, services):
      publish_services.extend(services)

    def send(self, service, message):
      sent.append((service, message))

  fake_params = NS(get=lambda key, **kwargs: b'CP')
  cp = NS(brand='honda', openpilotLongitudinalControl=True, passive=True)
  monkeypatch.setattr(upstream_plannerd, 'config_realtime_process', lambda *args, **kwargs: None)
  monkeypatch.setattr(upstream_plannerd, 'Params', lambda *args, **kwargs: fake_params)
  monkeypatch.setattr(upstream_plannerd.messaging, 'log_from_bytes', lambda *args, **kwargs: cp)
  monkeypatch.setattr(upstream_plannerd, 'LaneDepartureWarning',
                      lambda: NS(update=lambda *args, **kwargs: None, left=False, right=False))
  monkeypatch.setattr(upstream_plannerd.messaging, 'PubMaster', PM)
  monkeypatch.setattr(upstream_plannerd.messaging, 'SubMaster', lambda services, **kwargs: SM())
  monkeypatch.setattr(upstream_plannerd.force_stop_port, 'create', lambda *args, **kwargs: force_stop)
  monkeypatch.setattr(upstream_plannerd, 'LongitudinalPlanner', lambda cp_value, **kwargs: bare_planner(plan()))
  monkeypatch.delenv('REPLAY', raising=False)
  with pytest.raises(EndLoop):
    upstream_plannerd.main()
  return publish_services, sent, drive_now, model_now


def test_plannerd_publishes_nothing_new_when_the_port_is_off(monkeypatch):
  publish_services, sent, _, _ = _run_main(monkeypatch, force_stop=None)
  assert publish_services == ['longitudinalPlan', 'driverAssistance']
  assert [service for service, _ in sent] == ['longitudinalPlan', 'driverAssistance']


def test_plannerd_registers_and_publishes_the_companion_while_the_port_is_on(monkeypatch):
  publish_services, sent, drive_now, model_now = _run_main(monkeypatch, force_stop=FakePort())
  assert 'starpilotLongitudinalPlan' in publish_services
  names = [service for service, _ in sent]
  assert 'starpilotLongitudinalPlan' in names
  plan_msg = sent[names.index('longitudinalPlan')][1]
  companion = sent[names.index('starpilotLongitudinalPlan')][1]
  hold = companion.starpilotLongitudinalPlan
  assert companion.valid is True
  assert hold.version == 1
  assert hold.forceStopHolding is True
  assert hold.driveStartMonoTime == drive_now
  assert hold.modelMonoTime == model_now
  assert hold.sourcePlanMonoTime == companion.logMonoTime == plan_msg.logMonoTime
