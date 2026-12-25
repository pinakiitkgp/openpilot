"""Curve Speed Controller port for the OP ("upstream") planner.

The StarPilot plannerd (selfdrive/controls/plannerd.py) hosts CurvePreferenceHost, CurveHost, and
CurveStatusPublisher, handing a post-MPC curve_provider to LongitudinalPlanner.update() and publishing
diagnostics on slcState.curve. This module hosts those exact same components for the OP plannerd and
qualifies broad bends against the stock lateral acceleration threshold before applying a new ceiling.

Switch: the saved CurveSpeedController setting (read via feature_runtime.enabled(..., 'curve', ...);
default off). create() returns None, and plannerd stays unchanged, unless the feature is enabled for
the current vehicle at startup.
"""

from collections import deque

from openpilot.selfdrive.controls.lib.curve_speed import MAX_LAT_ACCEL
from openpilot.starpilot.curve_speed.approach import BendApproach
from openpilot.starpilot.curve_speed.exit_preview import ExitPreview
from openpilot.starpilot.curve_speed.preferences import PreferenceHost as CurvePreferenceHost
from openpilot.starpilot.curve_speed.runtime import DriverEvent as CurveDriverEvent
from openpilot.starpilot.curve_speed.status import StatusPublisher as CurveStatusPublisher
from openpilot.starpilot.feature_runtime import enabled as feature_enabled
from openpilot.starpilot.longitudinal.cruise_ceiling import CurveCeiling
from openpilot.starpilot.model_geometry import road_curvature
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.speed_limits.planner_host import current_cruise_event

EXTRA_SERVICES = ('deviceState',)


class CurveSpeedPort:
  def __init__(self, params, *, replay: bool = False):
    self.preferences = CurvePreferenceHost(params)
    self.host = self.preferences.make_host(replay=replay)
    self.host.runtime.entry_lateral_accel = MAX_LAT_ACCEL
    self.status = CurveStatusPublisher()
    self.pending = deque(maxlen=64)

  def clear_on_drive_change(self) -> None:
    self.pending.clear()

  def offer(self, event) -> None:
    """Queue a valid physical curveAccelPress event from plannerd's slcCruiseEvent stream."""
    if not event.valid:
      return
    cruise = event.slcCruiseEvent
    if (str(cruise.kind) == 'curveAccelPress' and not cruise.longPress and str(cruise.button) == 'accel' and
        not (cruise.sessionId or cruise.decisionId or cruise.presentationId or cruise.commandId)):
      self.pending.append(CurveDriverEvent(
        str(cruise.producerSessionId), int(cruise.eventId),
        int(cruise.observedMonoTime), 'curveAccelPress', str(cruise.button), int(event.logMonoTime),
      ))

  def wheel_override_blocked(self) -> bool:
    return bool(self.pending) or bool(self.host.runtime.was_controlling)

  def refresh(self, now_ns: int) -> None:
    self.preferences.refresh(self.host, now_ns)

  def prepare(self, sm, cp, now_ns: int, *, drive_id: int = 0, cruise_ceiling_mps: float | None = None):
    """Build one-frame curve_provider for LongitudinalPlanner.update(curve_provider=)."""
    event = current_cruise_event(self.pending, now_ns)
    results = []

    def provider(follow_time_s: float | None):
      result = self.host.sample(sm, cp, now_ns, drive_id=drive_id, event=event,
                                follow_time_s=follow_time_s, cruise_ceiling_mps=cruise_ceiling_mps)
      results.append(result)
      if result.ceiling_mps is None:
        return None
      model_ns = sm.logMonoTime.get('modelV2', 0)
      if type(model_ns) is not int or model_ns <= 0:
        return None
      return CurveCeiling(result.ceiling_mps, model_ns)

    return provider, results

  def finish(self, planner, sm, status, results, *, now_ns: int):
    """Confirm application, persist learned samples, and attach slcState.curve diagnostics."""
    self.host.runtime.confirm_applied(now_ns, applied=bool(planner.last_curve_ceiling_applied))
    if not results:
      return status
    result = results[0]
    self.preferences.persist(self.host, result, now_ns)
    curve_geometry = road_curvature(sm['modelV2'], sm['carState'].vEgo) if result.candidate_mps is not None else None
    return self.status.attach(
      status, self.host, result, planner,
      now_ns=now_ns, model_ns=int(sm.logMonoTime['modelV2']),
      persistence_status=self.preferences.status,
      road_curvature=curve_geometry[0] if curve_geometry is not None else None,
    )

  def close(self) -> None:
    self.preferences.close()


def create(params, cp, environment, *, replay: bool = False) -> CurveSpeedPort | None:
  if not feature_enabled(params, cp, 'curve', environment):
    return None
  port = CurveSpeedPort(params, replay=replay)
  # Native CR-V longitudinal only. ICBM synthesizes openpilotLongitudinalControl
  # for stock ACC, which retains pcmCruise. Keep normal replay and live decisions identical.
  if (getattr(cp, 'carFingerprint', None) == 'HONDA_CRV_5G' and getattr(cp, 'brand', None) == 'honda' and
      cp.openpilotLongitudinalControl and not (cp.pcmCruise or cp.passive or cp.dashcamOnly or cp.notCar) and
      read_saved(params, 'SafeMode', 8) in ((None, True), (b'0', True))):
    from openpilot.starpilot.longitudinal.upstream.planner import A_CURVE_MIN
    port.host.runtime.approach = BendApproach(-A_CURVE_MIN)
    port.host.runtime.preview = ExitPreview()
  return port
