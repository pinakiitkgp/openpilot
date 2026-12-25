"""Session-local curve-speed decisions; no Params, bus, or actuator access."""

from collections import deque
from dataclasses import dataclass

from openpilot.starpilot.curve_speed.approach import Bend, BendApproach
from openpilot.starpilot.curve_speed.exit_preview import ExitEvidence, ExitPreview
from openpilot.starpilot.curve_speed.learning import LearnedCurve, finite_number
from openpilot.starpilot.curve_speed.target import CurveProfile, Envelope, TargetFilter, evaluate, EGO_HEADROOM, FLOOR_DEFAULT, MAX_STEP_SECONDS

MODEL_MAX_AGE_NS = 150_000_000
INPUT_MAX_AGE_NS = 150_000_000
OVERRIDE_WATCH_NS = 6_000_000_000
TRAINING_QUIET_NS = 5_000_000_000
TRAINING_SETTLE_NS = 2_000_000_000
LEAD_CLEAR_NS = 1_000_000_000
CRUISE_LAG_CLEAR_NS = 1_000_000_000
GLOW_RELEASE_NS = 3_000_000_000
GLOW_OUTBID_NS = 500_000_000
PERSIST_INTERVAL_NS = 30_000_000_000
CRUISING_SPEED = 5.0
ACTIVE_ON_DELTA = 0.5
ACTIVE_OFF_DELTA = 0.25
IN_CURVE_ACCEL = 1.3
NUDGE = 0.15
# Tighter paths qualify on geometry alone, even at low speeds on a loop.
TIGHT_CURVATURE = 0.003  # 1/m, about 333 m radius
ENTRY_WINDOW_NS = 250_000_000


@dataclass(frozen=True)
class Frame:
  now_ns: int
  model_ns: int
  inputs_fresh: bool
  profile: CurveProfile | None
  system_longitudinal: bool
  long_active: bool
  enabled: bool
  force_decel: bool
  cruise_mps: float
  ego_mps: float
  measured_curvature: float
  tracking_lead: bool | None
  blinker: bool
  gas_pressed: bool
  brake_pressed: bool
  drive_id: int = 0
  following_lead: bool | None = None
  steer_saturated: bool = False
  bend: Bend | None = None
  exit_evidence: ExitEvidence | None = None
  camera_offset_ns: int = 0


@dataclass(frozen=True)
class DriverEvent:
  producer_session: str
  event_id: int
  observed_ns: int
  kind: str
  button: str
  car_state_ns: int


@dataclass(frozen=True)
class Result:
  candidate_mps: float | None
  ceiling_mps: float | None
  binding_distance_m: float
  reason: str
  training: bool
  progress: float
  dirty_revision: int | None
  learning_reason: str = ''


class Runtime:
  """The candidate is diagnostic; only ceiling_mps may later reach a planner."""

  def __init__(self, document: object = None, *, enabled: bool = False, no_lead: bool = False):
    loaded = LearnedCurve.load(document)
    self.curve: LearnedCurve = loaded.curve
    self.document_valid = loaded.valid
    self.document_reason = loaded.reason
    self.enabled = enabled
    self.no_lead = no_lead
    self.comfort_floor = FLOOR_DEFAULT
    self.filter = TargetFilter()
    self.approach: BendApproach | None = None
    self.preview: ExitPreview | None = None
    self.preview_blocked_until_ns = 0
    self.entry_lateral_accel: float | None = None
    self.entry_samples: deque[tuple[int, bool]] = deque(maxlen=5)
    self.last_ns = 0
    self.last_model_ns = 0
    self.last_valid_ns = 0
    self.held: tuple[float | None, float, float, str] | None = None
    self.drive_id = 0
    self.was_controlling = False
    self.was_long_active = False
    self.was_gas = False
    self.was_brake = False
    self.last_training_ns = 0
    self.quiet_until_ns = 0
    self.last_persist_ns = 0
    self.last_lead_ns = 0
    self.watch_until_ns = 0
    self.watch_curvature = 0.0
    self.watch_peak = 0.0
    self.nudged = False
    self.override = False
    self.confirmed_ns = 0
    self.pending_ns = 0
    self.pending_target: float | None = None
    self.pending_cap = False
    self.pending_hold = False
    self.pending_cruise = 0.0
    self.last_cap = False
    self.cruise_lag = False
    self.clear_ns = 0
    self.pending_ego = 0.0
    self.glow = False
    self.glow_release_since_ns = 0
    self.event_session = ''
    self.last_event_id = -1
    self.last_event_ns = 0
    self.event_floor_ns = 0
    self.retired_sessions: set[str] = set()
    self.event_exhausted = False

  def reset(self, *, drive_id: int = 0) -> None:
    self.event_floor_ns = max(self.event_floor_ns, self.last_ns, self.last_event_ns)
    self.filter.reset()
    self._reset_entry()
    self.preview_blocked_until_ns = 0
    self.last_ns = 0
    self.last_model_ns = 0
    self.last_valid_ns = 0
    self.held = None
    self.drive_id = drive_id
    self.was_controlling = False
    self.was_long_active = False
    self.was_gas = False
    self.was_brake = False
    self.last_training_ns = 0
    self.last_lead_ns = 0
    self.quiet_until_ns = 0
    self.watch_until_ns = 0
    self.watch_curvature = 0.0
    self.watch_peak = 0.0
    self.nudged = False
    self.override = False
    self.confirmed_ns = 0
    self.pending_ns = 0
    self.pending_target = None
    self.pending_cap = False
    self.pending_hold = False
    self.pending_cruise = 0.0
    self.last_cap = False
    self.cruise_lag = False
    self.clear_ns = 0
    self.pending_ego = 0.0
    self.glow = False
    self.glow_release_since_ns = 0
    self.event_session = ''
    self.last_event_id = -1
    self.last_event_ns = 0
    self.retired_sessions.clear()
    self.event_exhausted = False

  def acknowledge_saved(self, revision: int) -> None:
    self.curve.acknowledge_saved(revision)
    self.last_persist_ns = self.last_ns

  def confirm_applied(self, frame_ns: int, *, applied: bool) -> bool:
    """Call only after planner composition identifies the selected curve owner."""
    if (type(frame_ns) is not int or type(applied) is not bool or frame_ns != self.pending_ns or
        self.confirmed_ns == frame_ns):
      self.was_controlling = False
      self.glow = False
      return False
    self.confirmed_ns = frame_ns
    if self.pending_hold:
      return True
    target = self.pending_target
    selected = applied and self.pending_cap and target is not None
    at_cap = bool(selected and self.pending_ego >= target - ACTIVE_OFF_DELTA)
    self.was_controlling = at_cap and target is not None and target < self.pending_cruise - 1.0
    outbid = self.pending_cap and not selected
    released = not self.pending_cap and target is not None and target > self.pending_cruise - ACTIVE_OFF_DELTA
    if target is None:
      self.glow = False
      self.glow_release_since_ns = 0
    elif at_cap:
      self.glow = True
      self.glow_release_since_ns = 0
      if self.was_controlling:
        self.quiet_until_ns = frame_ns + TRAINING_QUIET_NS
    elif self.glow and (outbid or released):
      if not self.glow_release_since_ns:
        self.glow_release_since_ns = frame_ns
      elif frame_ns - self.glow_release_since_ns >= (GLOW_OUTBID_NS if outbid else GLOW_RELEASE_NS):
        self.glow = False
        self.glow_release_since_ns = 0
    else:
      self.glow_release_since_ns = 0
    return True

  def _event(self, event: DriverEvent | None, frame: Frame) -> bool:
    if event is None or self.event_exhausted:
      return False
    if (not event.producer_session or type(event.event_id) is not int or event.event_id < 0 or
        type(event.observed_ns) is not int or not self.event_floor_ns < event.observed_ns <= frame.now_ns or
        frame.now_ns - event.observed_ns > MODEL_MAX_AGE_NS or
        type(event.car_state_ns) is not int or not 0 < event.car_state_ns <= frame.now_ns or
        not event.observed_ns <= event.car_state_ns or
        event.car_state_ns - event.observed_ns > MODEL_MAX_AGE_NS):
      return False
    if event.producer_session in self.retired_sessions:
      return False
    if event.producer_session != self.event_session:
      if event.observed_ns <= self.last_event_ns:
        return False
      if self.event_session:
        self.retired_sessions.add(self.event_session)
        if len(self.retired_sessions) > 64:
          self.event_exhausted = True
          return False
      self.event_session = event.producer_session
      self.last_event_id = -1
    if event.event_id <= self.last_event_id:
      return False
    self.last_event_id = event.event_id
    self.last_event_ns = event.observed_ns
    # SLC confirmation, command receipt and ordinary cruise changes are not
    # evidence of an unconsumed physical press. Card emits the separate kind
    # only after excluding actions owned by SLC.
    return event.kind == 'curveAccelPress' and event.button == 'accel'

  def _finish_watch(self, frame: Frame, measured_accel: float) -> None:
    if not self.watch_until_ns:
      return
    if finite_number(measured_accel) and measured_accel > self.watch_peak:
      self.watch_peak = measured_accel
      self.watch_curvature = abs(frame.measured_curvature)
    if frame.now_ns < self.watch_until_ns and (frame.gas_pressed or frame.brake_pressed or
                                               measured_accel >= IN_CURVE_ACCEL):
      return
    if self.document_valid and self.watch_curvature > 0:
      self.curve.nudge(self.watch_curvature, max(self.watch_peak, self.curve.comfort(self.watch_curvature) + NUDGE))
    self.watch_until_ns = 0

  def _reset_entry(self) -> None:
    self.entry_samples.clear()
    if self.preview is not None:
      self.preview.reset()
    if self.approach is not None:
      self.approach.reset()
    if self.entry_lateral_accel is not None:
      self.last_cap = False

  def _entry_confirmed(self, frame: Frame) -> bool:
    """For the stock planner, require three of five recent, distinct model frames."""
    if self.entry_lateral_accel is None:
      return True
    assert frame.profile is not None
    peak = max(map(abs, frame.profile.curvatures))
    # Consider the speed cruise may accelerate back to, even if already slowing.
    speed = max(frame.ego_mps, frame.cruise_mps)
    tight = peak >= TIGHT_CURVATURE
    self.entry_samples.append((frame.model_ns, tight or peak * speed**2 >= self.entry_lateral_accel))
    return sum(hit for ns, hit in self.entry_samples if frame.model_ns - ns < ENTRY_WINDOW_NS) >= 3

  def _eligible(self, frame: Frame) -> bool:
    return (self.enabled and self.document_valid and frame.system_longitudinal and frame.enabled and
            frame.long_active and not frame.force_decel and frame.ego_mps > CRUISING_SPEED and
            not frame.gas_pressed and not frame.brake_pressed and not self.override and
            (not self.no_lead or frame.following_lead is False))

  def step(self, frame: Frame, *, event: DriverEvent | None = None) -> Result:
    now = frame.now_ns
    previous_target = self.pending_target
    if type(now) is not int or now <= 0:
      self.reset()
      return self._result(None, None, 0.0, 'invalid_clock', False, 0)
    if (self.last_ns and (now <= self.last_ns or now - self.last_ns > int(MAX_STEP_SECONDS * 1e9)) or
        self.drive_id and frame.drive_id and frame.drive_id != self.drive_id):
      self.reset(drive_id=frame.drive_id)
    elif self.last_ns and self.confirmed_ns != self.last_ns:
      self.was_controlling = False
    if frame.drive_id:
      self.drive_id = frame.drive_id
    dt = (now - self.last_ns) / 1e9 if self.last_ns else 0.05
    self.last_ns = now
    self.pending_ns = now
    self.pending_target = None
    self.pending_cap = False
    self.pending_hold = False
    if self.preview is not None and (frame.gas_pressed or frame.brake_pressed or event is not None):
      # Do not re-arm the exit preview from a still-lit signal after driver input.
      self.preview_blocked_until_ns = now + OVERRIDE_WATCH_NS
    valid_profile = (frame.inputs_fresh and frame.profile is not None and
                     type(frame.model_ns) is int and 0 < frame.model_ns <= now and
                     now - frame.model_ns <= MODEL_MAX_AGE_NS and
                     frame.profile.observed_ns == frame.model_ns and
                     frame.model_ns > self.last_model_ns)
    # The planner can tick without a new model frame. A repeat of the last model frame, with every
    # other evidence check still passing and inside the existing age/step bounds, carries no new
    # information: re-publish the last ceiling (the safe direction) instead of dropping it for a tick.
    repeat = (frame.inputs_fresh and frame.profile is not None and self.held is not None and
              self.filter.target is not None and type(frame.model_ns) is int and
              0 < frame.model_ns <= now and frame.model_ns == self.last_model_ns and
              now - frame.model_ns <= MODEL_MAX_AGE_NS and frame.profile.observed_ns == frame.model_ns and
              now - self.last_valid_ns <= int(MAX_STEP_SECONDS * 1e9))
    if repeat and self.approach is not None and (not self._eligible(frame) or event is not None or
                                                (self.held is not None and self.held[3] == 'exit_preview')):
      self.filter.reset()
      repeat = False
    if repeat:
      candidate, ceiling, distance, reason = self.held
      self.pending_hold = True
      self.pending_target = self.filter.target
      return self._result(candidate, ceiling, distance, reason, False, now)
    if not valid_profile:
      self._reset_entry()
      self.held = None
      self.clear_ns = 0
      self.cruise_lag = False
      self.watch_until_ns = 0
      self.last_training_ns = 0
      self.pending_hold = (self.filter.target is not None and
                           now - self.last_valid_ns <= int(MAX_STEP_SECONDS * 1e9))
      if self.pending_hold:
        self.pending_target = self.filter.target
      else:
        self.filter.reset()
        self.nudged = False
        self.override = False
        self.was_controlling = False
        self.glow = False
        self.was_long_active = frame.long_active
        self.was_gas = frame.gas_pressed
        self.was_brake = frame.brake_pressed
      return self._result(None, None, 0.0, 'stale_or_invalid_evidence', False, now)
    self.last_model_ns = frame.model_ns
    self.last_valid_ns = now
    self.held = None
    if (not finite_number(frame.cruise_mps) or frame.cruise_mps <= 0 or
        not finite_number(frame.ego_mps) or frame.ego_mps < 0 or
        frame.ego_mps > 100.0 or not finite_number(frame.measured_curvature) or
        abs(frame.measured_curvature) > 0.1):
      self.filter.reset()
      self._reset_entry()
      self.clear_ns = 0
      self.cruise_lag = False
      self.watch_until_ns = 0
      self.last_training_ns = 0
      self.override = False
      self.was_controlling = False
      self.glow = False
      self.was_long_active = frame.long_active
      return self._result(None, None, 0.0, 'invalid_numeric_input', False, now)
    try:
      envelope = evaluate(frame.profile, self.curve, frame.cruise_mps, comfort_floor=self.comfort_floor)
    except (ValueError, OverflowError):
      self.filter.reset()
      self._reset_entry()
      self.clear_ns = 0
      self.cruise_lag = False
      self.watch_until_ns = 0
      self.last_training_ns = 0
      self.override = False
      self.was_controlling = False
      self.glow = False
      self.was_long_active = frame.long_active
      return self._result(None, None, 0.0, 'invalid_profile', False, now)
    candidate = envelope.speed_mps
    measured_accel = abs(frame.measured_curvature) * frame.ego_mps**2
    in_curve = measured_accel >= IN_CURVE_ACCEL
    accel_press = self._event(event, frame)
    gas_edge = frame.gas_pressed and not self.was_gas
    gas_override = gas_edge and previous_target is not None and previous_target < frame.ego_mps - 0.5
    brake_edge = frame.brake_pressed and not self.was_brake
    long_drop = self.was_long_active and not frame.long_active
    feedback_allowed = self.enabled and self.document_valid and frame.system_longitudinal
    if not feedback_allowed:
      self.watch_until_ns = 0
      self.override = False
      self.nudged = False
    if self.was_controlling and feedback_allowed and (accel_press or gas_override):
      self.override = True
    if self.override and not in_curve and candidate >= frame.cruise_mps - ACTIVE_OFF_DELTA:
      self.override = False
    # A driver can signal for a ramp before lateral acceleration builds. Keep
    # evaluating the path and reserve the indicator exclusion for passive learning.
    allowed = self._eligible(frame)
    if not allowed:
      self._reset_entry()
      self.filter.reset()
      if not self.enabled or not self.document_valid or not frame.system_longitudinal:
        self.watch_until_ns = 0
    entry_ok = allowed and self._entry_confirmed(frame)
    # On a signaled stock-planner entry, a warm filter may still be at freeway
    # cruise while the car has already slowed. Use the usual ego + headroom seed
    # only for a newly confirmed tight path. Never restart an existing ceiling.
    if (entry_ok and self.entry_lateral_accel is not None and frame.blinker and not self.last_cap and
        self.filter.target is not None and candidate <= frame.ego_mps + EGO_HEADROOM < self.filter.target and
        max(map(abs, frame.profile.curvatures)) >= TIGHT_CURVATURE):
      self.filter.reset()
    control_envelope = envelope
    if allowed and not entry_ok and candidate < frame.cruise_mps:
      # Keep the filter warm, without winding it down below ego on a broad bend.
      # Once a confirmed bend ends, use the normal rate-limited release to cruise.
      speed = frame.cruise_mps if self.last_cap else min(frame.cruise_mps, max(candidate, frame.ego_mps))
      control_envelope = Envelope(speed, envelope.binding_distance_m)
    try:
      target = self.filter.step(control_envelope, ego_mps=frame.ego_mps, cruise_mps=frame.cruise_mps, dt=dt) if allowed else None
    except ValueError:
      target = None
    camera_now = now + frame.camera_offset_ns
    tightened = False
    if self.approach is not None:
      if entry_ok and target is not None:
        bend = frame.bend
        if bend is not None and not 0 <= camera_now - bend.camera_ns <= MODEL_MAX_AGE_NS:
          bend = None
        limit = self.approach.limit(bend, envelope, frame.ego_mps)
        if limit is not None:
          tightened = limit < target
          self.filter.tighten(limit)
          target = self.filter.target
      else:
        self.approach.reset()
    ceiling = target if target is not None and target < frame.cruise_mps - ACTIVE_ON_DELTA else None
    clear = target is not None and candidate >= frame.cruise_mps and not in_curve
    self.clear_ns = (self.clear_ns or now) if clear else 0
    # Filter lag behind a raised cruise on a clear road is not a curve. Any binding frame ends this.
    self.cruise_lag = (ceiling is not None and clear and ceiling >= frame.ego_mps and
                       (self.cruise_lag or (frame.cruise_mps > self.pending_cruise > 0 and not self.last_cap and
                                            now - self.clear_ns >= CRUISE_LAG_CLEAR_NS)))
    if self.cruise_lag or (not entry_ok and not self.last_cap):
      ceiling = None
    # Keep the preview outside the normal filter and entry hysteresis. It
    # may only lower the current ceiling, and cannot extend its own lifetime.
    self.last_cap = ceiling is not None
    previewed = False
    if self.preview is not None:
      obs = frame.exit_evidence
      if (not allowed or target is None or frame.tracking_lead is not False or frame.following_lead is not False or
          now < self.preview_blocked_until_ns or frame.steer_saturated or obs is None or
          not 0 <= camera_now - obs.camera_ns <= MODEL_MAX_AGE_NS):
        self.preview.reset()
      else:
        preview = self.preview.limit(obs, frame.ego_mps)
        if (preview is not None and preview < frame.cruise_mps - ACTIVE_ON_DELTA and
            (ceiling is None or preview < ceiling)):
          target = ceiling = preview
          previewed = True
    controlling = ceiling is not None
    self.pending_target = target
    self.pending_cap = ceiling is not None
    self.pending_cruise = frame.cruise_mps
    self.pending_ego = frame.ego_mps
    if feedback_allowed:
      self._finish_watch(frame, measured_accel)
    if self.was_controlling and not self.nudged and feedback_allowed:
      if (accel_press or gas_override) and finite_number(measured_accel):
        self.watch_until_ns = now + OVERRIDE_WATCH_NS
        self.watch_curvature = abs(frame.measured_curvature)
        self.watch_peak = measured_accel
        self.nudged = True
      elif (brake_edge or long_drop) and in_curve:
        curvature = abs(frame.measured_curvature)
        self.curve.nudge(curvature, self.curve.comfort(curvature) - NUDGE)
        self.nudged = True
    if not controlling and not self.override:
      self.nudged = False
    if frame.tracking_lead is not False:
      self.last_lead_ns = now
      self.last_training_ns = 0
    elif not self.last_lead_ns:
      self.last_lead_ns = now
    manual = not frame.long_active or frame.gas_pressed or frame.brake_pressed
    trainable = (feedback_allowed and manual and
                 frame.ego_mps > CRUISING_SPEED and frame.tracking_lead is False and not frame.blinker and
                 now - self.last_lead_ns >= LEAD_CLEAR_NS and
                 now >= self.quiet_until_ns and finite_number(measured_accel) and
                 not controlling and not frame.steer_saturated)
    learned = False
    if trainable:
      if not self.last_training_ns:
        self.last_training_ns = now
      if now - self.last_training_ns >= TRAINING_SETTLE_NS and in_curve:
        self.curve.observe(abs(frame.measured_curvature), measured_accel)
        learned = True
    else:
      self.last_training_ns = 0
    learning_reason = ('learning_disabled' if not self.enabled else
                       'invalid_learning_document' if not self.document_valid else
                       'learning_requires_system_longitudinal' if not frame.system_longitudinal else
                       'learning_requires_driver_speed' if not manual else
                       'learning_requires_cruising_speed' if frame.ego_mps <= CRUISING_SPEED else
                       'learning_lead_unknown' if frame.tracking_lead is None else
                       'learning_following_lead' if frame.tracking_lead else
                       'learning_lead_clear_wait' if now - self.last_lead_ns < LEAD_CLEAR_NS else
                       'learning_indicator_active' if frame.blinker else
                       'learning_feedback_quiet_wait' if now < self.quiet_until_ns else
                       'learning_controller_active' if controlling else
                       'learning_steer_saturated' if frame.steer_saturated else
                       'learning_settling' if now - self.last_training_ns < TRAINING_SETTLE_NS else
                       'learning' if learned else 'learning_waiting_for_curve')
    self.was_long_active = frame.long_active
    self.was_gas = frame.gas_pressed
    self.was_brake = frame.brake_pressed
    reason = ('available' if controlling else 'not_binding' if allowed else
              'invalid_learning_document' if not self.document_valid else 'not_eligible')
    if ceiling is not None:
      if previewed:
        reason = 'exit_preview'
      elif tightened:
        reason = 'adaptive_bend'
      self.held = (candidate, ceiling, envelope.binding_distance_m, reason)
    return self._result(candidate, ceiling, envelope.binding_distance_m, reason, learned, now, learning_reason)

  def _result(self, candidate: float | None, ceiling: float | None, distance: float,
              reason: str, training: bool, now_ns: int, learning_reason: str | None = None) -> Result:
    revision = (self.curve.revision if self.document_valid and self.curve.dirty and
                (not training or now_ns - self.last_persist_ns >= PERSIST_INTERVAL_NS) else None)
    return Result(candidate, ceiling, distance, reason, training, self.curve.progress, revision, learning_reason or reason)
