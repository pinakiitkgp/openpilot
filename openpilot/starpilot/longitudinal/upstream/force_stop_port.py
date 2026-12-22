"""Force Stop for the OP ("upstream") planner. Alpha, on when the Force Stop setting (ForceStops) is on.

The StarPilot planner consumes Force Stop's StopPlan through its cruise ceiling and its own MPC. The OP planner has
neither hook, so here the committed stop is one more acceleration candidate in the planner's min(): it rides Force
Stop's own speed profile (0.65 m/s^2 to the handoff point, the steeper latched decel when the stop is seen late) and
hands over to should_stop exactly where the StarPilot planner does. Detection, commit, hold, release and the driver
overrides are EnhancedStopRuntime's, unchanged.

Switch: the existing on-screen Force Stop setting (ForceStops, with SafeMode off: feature_runtime 'vision_stop'), read
once when plannerd starts, so a change applies from the next start. With it off nothing in this module runs and the OP
planner is unchanged.
"""

import math
SERVICES = ('deviceState', 'starpilotCarState', 'slcVisionObservation')  # optional inputs: never gate planning

MIN_ACCEL = -2.5     # the candidate never asks for more (Force Stop's own ENTRY_MAX_DECEL); a later stop is the driver's
ONSET_JERK = 1.5     # m/s^3, how fast the candidate may build braking
BLEND_MPS = 1.0      # braking fades in over this speed band under the profile
MIN_ROOM_M = 0.5
END_TIME_S = 1.0     # never plan to be stopped in under 2 x this: the last meters ease off instead of grabbing
RESUME_ACCEL = 0.2   # as the StarPilot planner: the e2e floor after the driver's resume, below 2 m/s, no lead
FT = 0.3048


def stop_accel(speed: float, ceiling: float, room: float, prev_accel: float, dt: float) -> float | None:
  """Acceleration that follows Force Stop's speed profile, or None when the inputs are unusable.

  speed: vEgo. ceiling: StopPlan.speed_ceiling_mps, the profile speed at this distance. room: meters left to the
  handoff point. prev_accel: the planner's output last frame.
  At the profile (speed == ceiling) the constant decel that reaches the handoff point from here is the profile's own
  decel; above it, proportionally more, so a late or lagging car still makes the point. More than BLEND_MPS under the
  profile nothing is asked, and the request fades in across that band so the onset is not a step.
  """
  if not all(math.isfinite(x) for x in (speed, ceiling, room, prev_accel, dt)) or speed < 0 or ceiling < 0 or dt <= 0:
    return None
  # The stop point is a model estimate good to a few meters; chasing it exactly over the last meters only makes the
  # brake grab, so the room is never taken as less than END_TIME_S of travel (should_stop then finishes the stop).
  need = -speed ** 2 / (2 * max(room, MIN_ROOM_M, speed * END_TIME_S))
  weight = min(1.0, max(0.0, (speed - (ceiling - BLEND_MPS)) / BLEND_MPS))
  target = max(MIN_ACCEL, weight * need)
  return max(target, min(prev_accel, 0.0) - ONSET_JERK * dt)


def accepted(plan, *, model_ns: int, reset_state: bool, gas: bool, brake: bool, force_decel: bool):
  """The plan the planner may act on this frame: same rejects as the StarPilot planner. None = nothing to do."""
  if (plan is None or reset_state or gas or brake or force_decel or plan.model_ns != model_ns):
    return None
  return plan


def candidate(plan, room: float | None, *, speed: float, prev_accel: float, dt: float) -> float | None:
  if plan is None or not plan.forcing or plan.speed_ceiling_mps is None or room is None:
    return None
  accel = stop_accel(speed, float(plan.speed_ceiling_mps), float(room), prev_accel, dt)
  # Approaching (room left, not yet should_stop), only braking is a candidate: a 0 would still cap a positive target in the
  # planner's min() while far under the stop profile. At the stop (should_stop or no room) the 0 stays: no throttle while held.
  if accel is not None and accel >= 0.0 and not plan.should_stop and room > 0.0:
    return None
  return accel


def resume_floor(plan, a_e2e: float, *, speed: float, v_cruise: float, reset_state: bool, fcw: bool,
                 allow_throttle: bool, lead_present: bool, solver_ok: bool) -> float:
  """After the driver's resume the stopped car may creep off even if the model still shows the stop."""
  if (plan is not None and plan.resume_override and not plan.forcing and not plan.should_stop and not reset_state and
      not fcw and allow_throttle and abs(speed) < 2.0 and v_cruise > 0.3 and solver_ok and not lead_present):
    return max(a_e2e, RESUME_ACCEL)
  return a_e2e


def companion(plan_send, plan, *, drive_id: int, distance_braking: bool):
  """The OP planner's starpilotLongitudinalPlan: the force-stop fields from the port's plan, everything else default.

  The StarPilot planner publishes this companion to its longitudinalPlan (selfdrive/controls/lib/longitudinal_planner.py
  publish()); the OP planner fills none of the other fields, so it keeps them at the schema defaults and fills only the
  force-stop ones, with the same stamps and the same validity. The hold alert, the distance braking and the display flags
  read it exactly as they read the StarPilot planner's. plan is the StopPlan the planner acted on this frame (None when
  there is none, as in the StarPilot planner's default StopPlan()).
  """
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message('starpilotLongitudinalPlan')
  msg.logMonoTime = plan_send.logMonoTime
  msg.valid = bool(plan_send.valid and 0 < drive_id < plan_send.longitudinalPlan.modelMonoTime <= plan_send.logMonoTime)
  hold = msg.starpilotLongitudinalPlan
  hold.version = 1
  hold.sourcePlanMonoTime = plan_send.logMonoTime
  hold.modelMonoTime = plan_send.longitudinalPlan.modelMonoTime
  hold.driveStartMonoTime = drive_id
  hold.forceStopHolding = bool(plan is not None and plan.manual_hold)
  hold.forceStopBraking = bool(plan is not None and distance_braking and plan.forcing and plan.should_stop)
  hold.forceStopEpisodeMonoTime = int(plan.episode_ns) if plan is not None else 0
  return msg


class ForceStopPort:
  """plannerd side: owns the runtime, feeds it each model frame, returns (StopPlan, room to the handoff point)."""

  def __init__(self, params, cp):
    import openpilot.cereal.messaging as messaging
    from openpilot.starpilot.longitudinal.enhanced_stop import vehicle_tune
    from openpilot.starpilot.longitudinal.enhanced_stop_runtime import EnhancedStopRuntime
    self.messaging = messaging
    self.cp = cp
    self.owner = EnhancedStopRuntime(params)
    self.tune = vehicle_tune(str(cp.carFingerprint))
    self.resume_sock = messaging.sub_sock('carState', conflate=False)
    self.was_forcing = False

  def room(self, plan) -> float | None:
    if not plan.forcing:
      return None
    return plan.tracked_distance_m + max(-20, min(20, self.owner.offset)) * FT + self.tune.distance_bias_m - self.tune.handoff_m

  def sample(self, sm, clocks, drive_id: int, follow_seconds: float | None, *, receive_clock=None, log=None):
    try:
      return self._sample(sm, clocks, drive_id, follow_seconds, receive_clock, log)
    except Exception:  # fail closed: this frame plans without Force Stop
      self.owner.reset()
      self.was_forcing = False
      return None, None

  def _sample(self, sm, clocks, drive_id, follow_seconds, receive_clock, log):
    from openpilot.starpilot.longitudinal.stop_resume import collect_resume
    if clocks is None:
      self.owner.reset()
      self.was_forcing = False
      return None, None
    now_ns, boot_ns = int(clocks[0]), int(clocks[1])
    collect_resume(self.owner.resume, self.resume_sock, self.messaging.recv_one_or_none, now_ns=now_ns,
                   drive_id=drive_id, receive_clock=receive_clock)
    plan = self.owner.sample(sm, self.cp, now_ns=now_ns, now_boot_ns=boot_ns, drive_id=drive_id,
                             follow_seconds=follow_seconds, traffic_mode=False)
    room = self.room(plan)
    if log is not None and plan.forcing != self.was_forcing:  # one log line per commit and per release
      log("force_stop_op_planner", forcing=bool(plan.forcing), speed=float(sm['carState'].vEgo),
          distance=float(plan.tracked_distance_m), ceiling=plan.speed_ceiling_mps, model_ns=int(plan.model_ns))
    self.was_forcing = bool(plan.forcing)
    return plan, room


def create(params, cp, *, icbm_planner: bool = False):
  """A ForceStopPort when Force Stop is on for an openpilot-longitudinal car, else None (stock OP planner).

  icbm_planner (stock-ACC Honda planned as op-long, ICBM walks the set speed) no longer refuses: the stop's braking
  reaches ICBM through plan.aTarget / shouldStop, and ICBM's own floor (25 mph / 40 km/h) bounds the set speed. The
  exclusion (1b9b82d11d) had no recorded reason; the argument stays so callers need not change."""
  try:
    from openpilot.starpilot import feature_runtime
    if not cp.openpilotLongitudinalControl or params is None or not feature_runtime.requested(params, 'vision_stop'):
      return None
    return ForceStopPort(params, cp)
  except Exception:
    return None  # fail closed: any trouble setting up leaves the planner stock
