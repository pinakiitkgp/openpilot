"""Linear angle (angle-mode builds 0x15, 0x16): 0x6A2 EPS_LINEAR_ANGLE carries the rack-linear angle (the EPS raw angle
minus its reference, before the firmware VGR map) next to the published 0x14A angle of the same pass, at 100 Hz. 0xE4
bytes 0-1 are a target in those linear units, panda checks against them (honda.h: 0x6A2 is its RX check and only measured
angle), and openpilot steers in them: carState.steeringAngleDeg is the linear angle and the lateral controller uses a
plain vehicle model with paramsd's single steer ratio (no VGR table, no rack map). VSR stays in the EPS.

Until the first valid 0x6A2 (CANParser checks checksum and counter) nothing steers and carState keeps the published
angle; a stale 0x6A2 after that is a temporary steering fault, never a silent switch back to the published angle.
"""

MSG = "EPS_LINEAR_ANGLE"
STALE_FRAMES = 5   # carState updates (100 Hz): 50 ms, panda's measured-angle timeout
# carState updates without a new 0x6A2 after which CarController stops sending the angle request: 30 ms, two 100 Hz
# frames inside panda's 50 ms block (carState sees the bus 10-20 ms after panda does), so openpilot drops the request
# before panda would block a frame; the fault (STALE_FRAMES) follows and disengages
SEND_FRAMES = 3
# Backstop cross-check of the EPS's own linear angle against the published angle of the same 0x6A2 frame. The EPS owns
# plausibility: an SAS-referenced build (THR family, V850) runs its own guard against 0x156 and re-aligns its reference
# when it fails; openpilot only refuses while the two angles disagree, so it follows the EPS's re-align instead of
# outlasting it. gross: |linear - published| > GROSS_DEG + |published| * GROSS_REL for MISMATCH_FRAMES -> temporary fault.
# These are the THR-family firmware's original gross limits (10 deg + |SAS|/4, 100 ms), sized for the RDX's VGR rack, so
# every angle rack in the fleet passes them. A sign error (linear = -published) trips it for |published| > ~6 deg.
# No sticky latch: Biscuit-Labs#149's mirror latch (both beyond 5 deg, opposite signs) read a boot reference offset as a
# sign error and refused a whole drive after the EPS had re-aligned (Fit route 00000022, 12-04).
MISMATCH_FRAMES = 10   # 100 ms of 100 Hz 0x6A2
GROSS_DEG = 10.0
GROSS_REL = 0.25


class LinearAngle:
  """enabled: angle mode. Until the first valid linear angle it never steers, whatever build 0x6A4 reports."""
  def __init__(self, enabled: bool):
    self.enabled = enabled
    self.latched = False
    self.angle_deg = 0.0        # rack-linear angle (carState sign: left positive)
    self.published_deg = 0.0    # the 0x14A angle of the same pass
    self.frames_since = 0
    self.last_ts = 0
    self.build_id = -1
    self.fault_reason = ""
    self.ref_latched = False
    self.gross_frames = 0

  @property
  def steer_ok(self) -> bool:
    """CarController may send an angle request: the linear angle latched and fresh. Without one there is never a
    request, whatever 0x6A4 says."""
    if not self.enabled:
      return True
    if self.gross_frames >= MISMATCH_FRAMES:
      return False
    if self.latched:
      return self.ref_latched and self.frames_since <= SEND_FRAMES
    return False

  def update(self, cp, build_id: int) -> str:
    """Returns a fault reason ("" = OK)."""
    self.fault_reason = self._update(cp, build_id)
    return self.fault_reason

  def _update(self, cp, build_id: int) -> str:
    if not self.enabled:
      return ""
    self.build_id = build_id
    ts = cp.ts_nanos[MSG]["COUNTER"]
    if ts and ts != self.last_ts:
      self.last_ts, self.frames_since, self.latched = ts, 0, True
      self.angle_deg = float(cp.vl[MSG]["LINEAR_ANGLE"])
      self.published_deg = float(cp.vl[MSG]["PUBLISHED_ANGLE"])
      # A published SAS angle alone does not establish the rack reference.
      self.ref_latched = bool(cp.vl[MSG]["REF_LATCHED"])
      if self.ref_latched:
        lin, pub = self.angle_deg, self.published_deg
        gross = abs(lin - pub) > GROSS_DEG + abs(pub) * GROSS_REL
        self.gross_frames = self.gross_frames + 1 if gross else 0
      else:
        self.gross_frames = 0
    else:
      self.frames_since += 1
    if self.gross_frames >= MISMATCH_FRAMES:
      return "linear_angle_mismatch"   # temporary: linear and published disagree beyond the gross limit
    if self.latched and self.frames_since > STALE_FRAMES:
      return "linear_angle_lost"
    if self.latched and not self.ref_latched:
      return "linear_angle_not_aligned"   # not ready: a temporary fault until the EPS latches its reference
    if not self.latched:
      return "no_linear_angle"     # no 0x6A2 yet: never steer
    return ""
