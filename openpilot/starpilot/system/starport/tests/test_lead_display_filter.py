"""Static: the lead distance / speed low-pass (pure, no raylib)."""
import math

from openpilot.starpilot.system.starport.projection_onroad import LeadDisplayFilter


def feed(f, frames, radar, d, v, t0=0., dt=.05):
  out, t = None, t0
  for _ in range(frames):
    out = f.update(True, radar, d, v, t)
    t += dt
  return out, t


def test_first_frame_is_raw():
  assert LeadDisplayFilter().update(True, True, 30., 20., 0.) == (30., 20.)


def test_step_response_is_63_percent_after_one_tau():
  for radar, tau in ((True, .5), (False, 1.)):
    f = LeadDisplayFilter()
    f.update(True, radar, 0., 0., 0.)
    n = round(tau / .05)
    out, _ = feed(f, n, radar, 10., 10., t0=.05)
    assert math.isclose(out[0], 10. * (1 - math.exp(-1)), rel_tol=1e-9)
    assert math.isclose(out[1], out[0], rel_tol=1e-9)
    assert 6.2 < out[0] < 6.4


def test_flip_does_not_jump_and_respects_slew_limit():
  f = LeadDisplayFilter()
  f.update(True, True, 30., 20., 0.)
  prev, t = 30., .05
  for _ in range(4):  # steady, radar
    prev = f.update(True, True, 30., 20., t)[0]
    t += .05
  # source flips to vision, which reads 5 m further
  steps = []
  for _ in range(10):  # 0.5 s
    d = f.update(True, False, 35., 20., t)[0]
    steps.append(d - prev)
    prev, t = d, t + .05
  assert steps[0] < 5. and all(abs(s) <= 15. * .05 + 1e-9 for s in steps)
  assert max(steps) > 0 and prev < 35.


def test_slew_binds_on_a_big_step():
  f = LeadDisplayFilter()
  f.update(True, True, 30., 20., 0.)
  d = f.update(True, False, 80., 20., .1)[0]   # alpha ~ .095 * 50 = 4.7 m, slew limit 1.5 m
  assert math.isclose(d, 31.5)


def test_slew_expires_after_half_a_second():
  f = LeadDisplayFilter()
  f.update(True, True, 30., 20., 0.)
  f.update(True, False, 80., 20., .1)
  d0 = f.update(True, False, 80., 20., .65)[0]
  d1 = f.update(True, False, 80., 20., .7)[0]
  assert d1 - d0 > 15. * .05   # no longer limited


def test_reset_after_one_second_gap():
  f = LeadDisplayFilter()
  f.update(True, True, 30., 20., 0.)
  assert f.update(False, True, 0., 0., .5) is None
  assert f.update(False, True, 0., 0., 1.2) is None
  assert f.update(True, True, 80., 5., 1.25) == (80., 5.)   # raw, no sweep from the old lead


def test_short_gap_keeps_state():
  f = LeadDisplayFilter()
  f.update(True, True, 30., 20., 0.)
  assert f.update(False, True, 0., 0., .5) is None
  d = f.update(True, True, 80., 5., .9)[0]
  assert 30. < d < 80.


def test_dt_is_clamped_to_two_tenths():
  f = LeadDisplayFilter()
  f.update(True, True, 0., 0., 0.)
  d = f.update(True, True, 10., 10., 5.)[0]   # a 5 s stall counts as 0.2 s
  assert math.isclose(d, 10. * (1 - math.exp(-.2 / .5)))
  d = f.update(True, True, 10., 10., 4.)[0]   # time going backwards counts as 0
  assert math.isclose(d, 10. * (1 - math.exp(-.2 / .5)))


def test_non_finite_input_shows_nothing():
  assert LeadDisplayFilter().update(True, True, float('nan'), 1., 0.) is None


def test_alpha_full_on_radar_dim_on_vision():
  f = LeadDisplayFilter()
  assert f.display_alpha == 1.0
  f.update(True, True, 30., 20., 0.)
  assert f.display_alpha == 1.0
  f.update(True, False, 30., 20., .05)
  assert f.display_alpha == .55
  f.update(True, True, 30., 20., .1)
  assert f.display_alpha == 1.0
  f.update(True, False, 30., 20., .15)
  f.reset()
  assert f.display_alpha == 1.0


def test_vision_time_constant_is_slower_than_radar():
  out = []
  for radar in (True, False):
    f = LeadDisplayFilter()
    f.update(True, radar, 0., 0., 0.)
    out.append(feed(f, 5, radar, 10., 10., t0=.05)[0][0])
  assert out[0] > out[1]
