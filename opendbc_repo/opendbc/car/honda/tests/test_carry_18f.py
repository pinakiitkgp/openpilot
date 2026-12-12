"""meps/carry_18f.py: the RDX carry2 reader (low byte of the linear angle in 0x18F, high bits from 0x156 through G)."""
import numpy as np
import pytest

from opendbc.car.honda.meps import carry_18f as c


def test_g_is_odd_monotonic_and_extends_past_the_last_knot():
  assert c.G_BP[0] == c.G_LIN[0] == 0 and len(c.G_BP) == len(c.G_LIN)
  assert all(b > a for a, b in zip(c.G_BP, c.G_BP[1:], strict=False))
  assert all(b > a for a, b in zip(c.G_LIN, c.G_LIN[1:], strict=False))
  for raw in range(-4500, 4501, 7):
    assert c.g_raw(raw) == -c.g_raw(-raw)
  assert [c.g_raw(b) for b in c.G_BP] == list(c.G_LIN)
  assert c.g_raw(4120) == 4712 + 25   # the last segment's slope (25 / 20) past 4100


def test_cdiv_truncates_like_c():
  assert c._cdiv(7, 2) == 3 and c._cdiv(-7, 2) == -3 and c._cdiv(7, -2) == -3 and c._cdiv(-7, -2) == 3


@pytest.mark.parametrize("theta", list(range(-4712, 4713, 37)) + [-256, -129, -128, -127, -1, 0, 1, 127, 128, 255, 256])
def test_resolve_is_exact_within_half_a_byte_of_g(theta):
  # any 0x156 whose G is within 127 counts (12.7 deg) of theta resolves to theta exactly
  for raw156 in range(-4800, 4801, 3):
    g = c.g_raw(raw156)
    if abs(g - theta) <= 127:
      assert c.resolve(theta & 0xFF, raw156) == theta, (theta, raw156, g)


def test_resolve_picks_the_nearest_alias():
  g = c.g_raw(1000)
  for p in range(256):
    th = c.resolve(p, 1000)
    assert th & 0xFF == p and -128 <= th - g < 128


def test_payload_bit_layout():
  for p in range(256):
    assert c.payload(p >> 7, (p >> 3) & 0xF, p & 7) == p


def test_no_marker_is_no_sample_and_resets_the_slip_reference():
  r = c.Carry18F()
  assert r.feed(False, 0x12, 0) is None and r.prev is None
  assert r.feed(True, 0x12, 0) == 0x12
  assert r.feed(False, 0x34, 0) is None and r.prev is None


def test_slip_is_dropped_and_the_next_frame_resolves():
  r = c.Carry18F()
  raw156 = 2000
  theta = c.g_raw(raw156)
  assert r.feed(True, theta & 0xFF, raw156) == theta
  # a 0x156 jump that moves the resolve by one alias (256 counts) is a slip: dropped
  far = raw156 + 230
  assert abs(c.resolve(theta & 0xFF, far) - theta) > c.JUMP_MAX
  assert r.feed(True, theta & 0xFF, far) is None and r.prev is None
  # the next frame takes whatever it resolves to (no reference), then tracks again
  t2 = c.resolve(theta & 0xFF, far)
  assert r.feed(True, theta & 0xFF, far) == t2
  assert r.feed(True, (t2 + 100) & 0xFF, far) == t2 + 100


def test_a_spin_at_1000_deg_s_tracks():
  # 100 counts (10 deg) per frame stays inside JUMP_MAX; 0x156 lags by up to 7 deg (map error)
  r = c.Carry18F()
  rng = np.random.default_rng(3)
  inv = lambda th: int(np.interp(abs(th), c.G_LIN, c.G_BP)) * (1 if th >= 0 else -1)
  for theta in range(-4600, 4601, 100):
    raw156 = inv(theta) + int(rng.integers(-70, 71))
    assert r.feed(True, theta & 0xFF, raw156) == theta
