"""Check live EPS layout, build, mode, faults and loop feedback before steering."""
from opendbc.car.carlog import carlog
from opendbc.car.honda.meps.angle_mode import angle_mode
from opendbc.car.honda.meps.protocol import KNOWN_BUILDS, MODE_ANGLE, decode_layout4, is_layout4, protocol_of

STATUS_TIMEOUT_FRAMES = 50   # carState updates (100 Hz): 0.5 s, 25 periods of the 50 Hz frame
# carState updates (100 Hz) an angle request may go without the EPS reporting its loop running: 100 ms. Owner's 0x09 drives
# (56 engages): first 0x6A4 with the loop running 14 ms after the request rose (median), 34 ms at most.
LOOP_START_FRAMES = 10
MSG = "EPS_CAL_STATUS"


class EpsCalStatus:
  def __init__(self, CP):
    self.enabled = angle_mode(CP)
    self.angle = self.enabled   # angle mode chosen at startup
    self.announced = False      # a valid 0x6A4 seen since start: this EPS is switch-capable
    self.frames_since = 0
    self.last_ts = 0
    self.active_mode = -1
    self.build_id = -1
    self.fault = ""             # "" = OK, else the reason
    self.loop_running = False   # STEERING (byte 0 bit 5)
    self.angle_ref_deg = 0.0
    self.angle_out = 0
    self.request_sent = False   # the angle request bit CarController sent last frame (note_angle_request)
    self.not_running_frames = 0
    self.reason = ""            # the EPS's REASON for not steering (layout 4 byte 2)
    self.clamp = False          # the EPS lateral-accel clamp is acting

  def update(self, cp) -> str:
    if not self.enabled:
      return ""
    ts = cp.ts_nanos[MSG]["COUNTER"]
    if ts and ts != self.last_ts:
      self.last_ts, self.frames_since, self.announced = ts, 0, True
    else:
      self.frames_since += 1
    if self.announced:
      fault = self._check(cp.vl[MSG])
    else:
      fault = "no_status" if self.angle else ""
    return self._set_fault(fault)

  def _set_fault(self, fault: str) -> str:
    if fault != self.fault:
      carlog.warning(f"EPS_CAL_STATUS: {fault or 'ok'} (active mode {self.active_mode}, angle {self.angle}, build {self.build_id:#04x})")
      self.fault = fault
    return fault

  def _check(self, vl) -> str:
    if self.frames_since > STATUS_TIMEOUT_FRAMES:
      return "lost"
    if not is_layout4(vl):
      self.build_id = int(vl["BUILD_ID"])
      return "unsupported_build"
    return self._check_layout4(vl)

  def _check_layout4(self, vl) -> str:
    s = decode_layout4(vl)
    self.build_id, self.active_mode = s["build"], s["mode"]
    self.reason, self.clamp = s["reason_name"], s["clamp"]
    if self.build_id not in KNOWN_BUILDS:
      return "unknown_build"
    if not self.angle:
      return "mode_not_built"
    if self.active_mode != MODE_ANGLE:
      return "inactive_mode"
    self.loop_running = s["steering"]
    self.angle_ref_deg, self.angle_out = float(vl["ANGLE_REF"]), int(vl["ANGLE_OUT"])
    self.not_running_frames = self.not_running_frames + 1 if (self.request_sent and not self.loop_running) else 0
    if s["fault"]:
      return f"angle_fault ({self.reason})"
    if self.not_running_frames > LOOP_START_FRAMES:
      return f"loop_not_running ({self.reason})"
    return ""

  def note_angle_request(self, sent: bool, target_deg: float = 0.0) -> None:
    """CarController, every frame in angle mode: whether the 0xE4 it just built carries the angle request, and its target
    (carState degrees)."""
    self.request_sent = bool(sent)
    self.target_deg = float(target_deg)
    if not self.request_sent:
      self.not_running_frames = 0

  @property
  def protocol(self) -> int | None:
    """3 (byte-2 angle marker, build 0x15); None before a known build reports."""
    return protocol_of(self.build_id) if self.announced else None

  @property
  def angle_ready(self) -> bool:
    """Angle mode only: a v3 EPS runs MODE 1, reports no fault, and is not lost."""
    return self.angle and self.announced and self.fault == ""
