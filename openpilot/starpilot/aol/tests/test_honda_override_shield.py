"""honda_override_shield: up from the first temporary EPS fault of a latched Honda override until the driver lets go,
and dropped by every real fault."""
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from opendbc.car.honda.values import HondaFlags
from openpilot.starpilot.aol.honda_override import HONDA_LOCKOUT_TAIL_S, honda_override_shield

HONDA = NS(brand="honda")
HONDA_ANGLE = NS(brand="honda", flags=int(HondaFlags.EPS_MODIFIED | HondaFlags.MEPS_ANGLE_MODE))


def cs(**kw):
  base = {'steeringPressed': True, 'steerFaultTemporary': True, 'steerFaultPermanent': False, 'canValid': True,
          'canTimeout': False, 'accFaulted': False}
  return NS(**(base | kw))


@pytest.fixture(autouse=True)
def qualified():
  with patch("opendbc.car.honda.stock_aol.qualified", return_value=True) as q:
    yield q


def test_rises_with_the_fault_and_holds_until_the_driver_lets_go():
  owner = NS()
  assert not honda_override_shield(owner, HONDA, cs(steerFaultTemporary=False), latched=True)   # a press alone
  assert honda_override_shield(owner, HONDA, cs(), latched=True)
  assert honda_override_shield(owner, HONDA, cs(steerFaultTemporary=False), latched=True)   # the fault blips clear
  assert honda_override_shield(owner, HONDA, cs(), latched=True)                            # and rises again
  assert not honda_override_shield(owner, HONDA, cs(steeringPressed=False, steerFaultTemporary=False), latched=True)
  assert not honda_override_shield(owner, HONDA, cs(steerFaultTemporary=False), latched=True)   # a new press: off


def test_needs_the_latch_when_the_fault_rises():
  assert not honda_override_shield(NS(), HONDA, cs(), latched=False)


@pytest.mark.parametrize("bad", [{'steerFaultPermanent': True}, {'canValid': False}, {'canTimeout': True}, {'accFaulted': True}])
def test_drops_on_real_faults(bad):
  owner = NS()
  assert honda_override_shield(owner, HONDA, cs(), latched=True)
  assert not honda_override_shield(owner, HONDA, cs(**bad), latched=True)


def test_honda_and_qualified_only(qualified):
  assert not honda_override_shield(NS(), NS(brand="toyota"), cs(), latched=True)
  qualified.return_value = False
  assert not honda_override_shield(NS(), HONDA, cs(), latched=True)


def run(cp, seq, latched=True):
  """seq: (frames, steeringPressed, steerFaultTemporary) at card's 100 Hz -> shield per frame"""
  owner, out = NS(), []
  for n, pressed, fault in seq:
    out += [honda_override_shield(owner, cp, cs(steeringPressed=bool(pressed), steerFaultTemporary=bool(fault)), latched)
            for _ in range(n)]
  return out


# carState of the Pilot TG7-A070 0x15 drive 00000015--471dca8a57 (seg 2-3), 100 Hz run lengths of (pressed, fault): a hard
# press, the EPS hard-press latch, then carstate's OverrideLockoutHold keeps the fault 0.29 s past the release. The shield
# dropped on the release frame and card cleared the latch (allowedLatch False at 134.63 s; re-latch only at 138.68 s).
PILOT_1208 = {
  "131s": [(22, 1, 0), (4, 1, 1), (1, 1, 0), (305, 1, 1), (29, 0, 1), (29, 0, 0)],
  "170s": [(2, 0, 0), (17, 1, 0), (4, 1, 1), (1, 1, 0), (3, 1, 1), (7, 1, 0), (4, 1, 1), (1, 1, 0), (341, 1, 1), (29, 0, 1),
           (30, 0, 0)],
  "185s": [(11, 1, 0), (263, 1, 1), (29, 0, 1), (27, 0, 0)],
}


@pytest.mark.parametrize("name", PILOT_1208)
def test_angle_mode_shield_covers_the_lockout_hold_tail(name):
  seq = PILOT_1208[name]
  out = run(HONDA_ANGLE, seq)
  faulted = [f for n, _, f in seq for _ in range(n)]
  first = faulted.index(1)
  last = len(faulted) - 1 - faulted[::-1].index(1)
  assert all(out[first:last + 1])         # every fault frame shielded, the release tail included
  assert not any(out[last + 1:])           # and down once the hold lets the fault go


@pytest.mark.parametrize("name", PILOT_1208)
def test_torque_mode_unchanged_drops_on_release(name):
  seq = PILOT_1208[name]
  out = run(HONDA, seq)
  release = sum(n for n, p, f in seq[:-2])
  assert not any(out[release:])


def test_tail_is_bounded():
  n = int(round(HONDA_LOCKOUT_TAIL_S / 0.01))
  out = run(HONDA_ANGLE, [(5, 1, 1), (n + 20, 0, 1)])
  assert all(out[:5 + n]) and not any(out[5 + n:])   # a fault outliving the hold is a real one


def test_tail_needs_the_fault_to_stay_on():
  out = run(HONDA_ANGLE, [(5, 1, 1), (1, 0, 0), (5, 0, 1)])
  assert all(out[:5]) and not any(out[5:])           # cleared once: a later fault is not the override's


@pytest.mark.parametrize("bad", [{'steerFaultPermanent': True}, {'canValid': False}, {'canTimeout': True}, {'accFaulted': True}])
def test_tail_drops_on_real_faults(bad):
  owner = NS()
  assert honda_override_shield(owner, HONDA_ANGLE, cs(), latched=True)
  assert honda_override_shield(owner, HONDA_ANGLE, cs(steeringPressed=False), latched=True)
  assert not honda_override_shield(owner, HONDA_ANGLE, cs(steeringPressed=False, **bad), latched=True)
