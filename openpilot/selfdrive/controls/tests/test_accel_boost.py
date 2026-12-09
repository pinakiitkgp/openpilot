from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost

V = 17.0
SETTLE = int(10 / DT_MDL)  # 10 s, many filter time constants

Personality = log.LongitudinalPersonality


def make_sm(personality=Personality.standard, plan_ahead=2.0, v_ego=V):
  # the plan's average speed over 10 s is v_ego + plan_ahead
  t = [10.0 * i / 32 for i in range(33)]
  x = [(v_ego + plan_ahead) * ti for ti in t]
  return {'selfdriveState': SimpleNamespace(personality=personality),
          'modelV2': SimpleNamespace(position=SimpleNamespace(x=x, t=t)),
          'carState': SimpleNamespace(vEgo=v_ego)}


def run(b, sm, a_e2e, curve_offset=0.0, frames=SETTLE):
  out = a_e2e
  for _ in range(frames):
    out = b.update(sm, a_e2e, curve_offset)
  return out


def test_relaxed_adds_nothing():
  assert run(AccelBoost(), make_sm(Personality.relaxed), 0.5) == pytest.approx(0.5)
  assert run(AccelBoost(), make_sm(Personality.relaxed), -0.5) == pytest.approx(-0.5)


def test_standard_clear_plan_adds_bias_and_gain():
  for a in (0.0, 0.5, 1.2):
    assert run(AccelBoost(), make_sm(Personality.standard), a) - a == pytest.approx(0.15 + 0.1 * max(a, 0.0), abs=1e-3)


def test_aggressive_clear_plan_adds_bias_and_gain():
  for a in (0.0, 0.5, 1.2):
    assert run(AccelBoost(), make_sm(Personality.aggressive), a) - a == pytest.approx(0.3 + 0.2 * max(a, 0.0), abs=1e-3)


def test_slowing_plan_adds_nothing():
  for personality in (Personality.standard, Personality.aggressive):
    assert run(AccelBoost(), make_sm(personality, plan_ahead=-0.5), 0.5) == pytest.approx(0.5)
    assert run(AccelBoost(), make_sm(personality, plan_ahead=-3.0), 0.5) == pytest.approx(0.5)


def test_empty_plan_adds_nothing():
  sm = make_sm(Personality.aggressive)
  sm['modelV2'].position.x, sm['modelV2'].position.t = [], []
  assert run(AccelBoost(), sm, 0.5) == pytest.approx(0.5)


def test_curve_offset_adds_nothing():
  for personality in (Personality.standard, Personality.aggressive):
    assert run(AccelBoost(), make_sm(personality), 0.5, curve_offset=-0.2) == pytest.approx(0.5)


def test_negative_model_accel_gets_no_gain_term():
  b = AccelBoost()
  assert run(b, make_sm(Personality.aggressive), -1.0) == pytest.approx(-1.0 + 0.3, abs=1e-3)  # bias only


def test_reset_zeroes_the_bias():
  b = AccelBoost()
  sm = make_sm(Personality.aggressive)
  run(b, sm, 0.0)
  assert b.bias_filter.x == pytest.approx(0.3, abs=1e-3)
  b.reset()
  assert b.bias_filter.x == 0.0
  assert not b.plan_ahead_filter.initialized
