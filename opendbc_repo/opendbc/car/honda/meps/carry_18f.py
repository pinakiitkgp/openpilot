"""RDX (39990-TJB-A220) angle-carry build behind the RDX's CAN gateway: the rack-linear angle from 0x18F + 0x156.

The RDX gateway forwards the EPS's 0x18F but drops 0x6A2-0x6A4 (rwd-xray lab/ptm-family/RDX_A_ROUTE2_20261204/txverify).
The carry build (39990+TJB+A220-Angle-ATM-*-15-A-carry2, rwd-xray .../carry_probe) puts the low byte of the 0x6A2
LINEAR_ANGLE word into 9 bits of every 0x18F, only while its angle MODE is 1 (openpilot sends v3 angle frames, STANDBY or
DRIVE) and its reference is latched (ALIGNED, plausibility good); in MODE 1 without a latched reference the 9 bits are 0,
and outside MODE 1 0x18F is the stock frame:

  byte 6 bit 7          ANGLE_CARRY = 1
  byte 6 bit 6          P bit 7     (CARRY_P7)
  byte 5 bits 7..4      P bits 6..3 (CARRY_P6_3)
  byte 4 bits 2..0      P bits 2..0 (CARRY_P2_0)
  P = theta[7:0] of the theta of that 0x18F pass (100 Hz, the word 0x6A2 would carry in the same cycle)

These are stock-written internal flags; on stock firmware they were 0 in all 825,396 frames of 8 RDX routes (torque mode),
but byte 6 bit 7 is a stock LKAS stage flag that the angle build sets once its lane is engaged (bench), so ANGLE_CARRY
means "carry" only from the carry build in angle mode, which always writes it.

The high bits come from 0x156 STEERING_SENSORS (the column angle, which does reach openpilot): G(0x156), the RDX rack's
measured variable ratio (rwd-xray .../vgr/vgr2_rdx_map.json, 8 routes), is the linear angle to within 2.05 deg (p99) and
7.5 deg at worst (a 480-700 deg/s spin) over 434,466 frames; one low byte is unique within +-12.8 deg, so theta is the value
with low byte P nearest to G(0x156). A theta more than 12.8 deg from the previous frame's (a resolution slip) is dropped.
Integer math, the same as panda (safety/modes/honda.h honda_angle_carry_resolve).

The carry is proof of the build and of a latched reference: the A build, stock and the '+' stock re-ident send no carry
frames in standby, so the linear angle never latches and openpilot never sends an angle request on them.
"""
MSG = "STEER_STATUS"
RAW_PER_DEG = -10.0   # 0x6A2 LINEAR_ANGLE / 0x156 STEER_ANGLE factor -0.1 (carState: left positive)
JUMP_MAX = 128        # 0.1 deg per 100 Hz frame: past this the low byte is ambiguous (1280 deg/s)

# G: |0x156| raw (0.1 deg) -> |linear| raw (0.1 deg), odd-symmetric; past the last knot the last segment extends
G_BP = (0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000,
        2100, 2200, 2300, 2400, 2500, 2600, 2700, 2800, 2900, 3000, 3100, 3200, 3300, 3400, 3500, 3600, 3700, 3800, 3900, 4080,
        4100)
G_LIN = (0, 99, 196, 293, 392, 493, 596, 704, 816, 933, 1052, 1173, 1294, 1415, 1534, 1651, 1767, 1881, 1995, 2109, 2223,
         2339, 2456, 2574, 2693, 2814, 2936, 3059, 3181, 3302, 3423, 3543, 3661, 3778, 3894, 4008, 4123, 4238, 4353, 4470, 4687,
         4712)


def _cdiv(a: int, b: int) -> int:
  """C integer division (truncates toward zero)"""
  q = abs(a) // abs(b)
  return q if (a >= 0) == (b > 0) else -q


def g_raw(raw156: int) -> int:
  a = abs(int(raw156))
  i = 1
  while i < len(G_BP) - 1 and a > G_BP[i]:
    i += 1
  g = G_LIN[i - 1] + _cdiv((G_LIN[i] - G_LIN[i - 1]) * (a - G_BP[i - 1]), G_BP[i] - G_BP[i - 1])
  return g if raw156 >= 0 else -g


def resolve(p: int, raw156: int) -> int:
  """the theta (raw, 0.1 deg) with low byte p nearest to G(0x156)"""
  g = g_raw(raw156)
  return g + ((int(p) - (g & 0xFF) + 128) & 0xFF) - 128


def payload(p7: int, p6_3: int, p2_0: int) -> int:
  return ((int(p7) & 1) << 7) | ((int(p6_3) & 0xF) << 3) | (int(p2_0) & 7)


class Carry18F:
  """feed() every valid 0x18F in arrival order with the latest 0x156 raw; returns the raw theta for a carry frame, None for
  a frame without the carry (not the carry build, not angle mode, reference not latched) or a dropped slip."""
  def __init__(self):
    self.prev: int | None = None   # the previous frame's theta, None after a frame without one

  def feed(self, marker: bool, p: int, raw156: int) -> int | None:
    if not marker:
      self.prev = None
      return None
    theta = resolve(p, raw156)
    if self.prev is not None and abs(theta - self.prev) > JUMP_MAX:
      self.prev = None
      return None
    self.prev = theta
    return theta

  def feed_parser(self, cp, raw156: int) -> list[int]:
    """every 0x18F CANParser received since the last update (vl_all keeps them in arrival order)"""
    vl = cp.vl_all[MSG]
    out = []
    for mark, p7, p63, p20 in zip(vl["ANGLE_CARRY"], vl["CARRY_P7"], vl["CARRY_P6_3"], vl["CARRY_P2_0"], strict=True):
      theta = self.feed(bool(mark), payload(p7, p63, p20), raw156)
      if theta is not None:
        out.append(theta)
    return out
