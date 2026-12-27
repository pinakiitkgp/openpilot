"""card's control loop never touches the disk for these settings or the learned gas value: its settings thread does."""
import json
import threading
from types import SimpleNamespace as NS

import pytest

from opendbc.car.honda import bosch_gas_alpha
from opendbc.car.honda.bosch_gas_alpha import GasAlphaStore
from openpilot.common.params import Params
from openpilot.starpilot.car import card_hooks
from openpilot.starpilot.car.honda.bcan_turn_signals import BcanTurnSignalsPreference
from openpilot.starpilot.car.honda.clear_dash_faults import ClearDashFaultsPreference
from openpilot.starpilot.car.honda.modified_eps_settings import ModifiedEpsPreferences
from openpilot.starpilot.car.seatbelt_check import SeatbeltCheck


class Clock:
  def __init__(self):
    self.t: float = 0

  def __call__(self):
    return self.t


# source, key, its value when nothing is saved, the value in use
SOURCES = (
  (SeatbeltCheck, "DisableSeatbeltCheck", False, lambda s: s.disabled()),
  (BcanTurnSignalsPreference, "HondaBcanTurnSignals", False, lambda s: s.current()),
  (ClearDashFaultsPreference, "HondaClearDashFaults", False, lambda s: s.current()),
  (lambda params, clock: ModifiedEpsPreferences(params, clock, follow_car=True), "HondaEpsOverrideFollow", True,
   lambda s: s.current().override_follow),
)


def forbid_reads(params, monkeypatch):
  def forbidden(*_, **__):
    raise AssertionError("control loop read a file")
  for name in ("get", "get_bool", "get_param_path"):
    monkeypatch.setattr(params, name, forbidden)


@pytest.mark.parametrize("make,key,unset,value", SOURCES, ids=[s[1] for s in SOURCES])
def test_the_control_loop_uses_the_worker_value_and_never_reads(tmp_path, monkeypatch, make, key, unset, value):
  params, clock = Params(str(tmp_path)), Clock()
  source = make(params, clock)
  assert value(source) is unset
  source.refresh_settings()
  params.put_bool(key, not unset, block=True)
  source.refresh_settings()
  forbid_reads(params, monkeypatch)
  for clock.t in range(0, 5_000_000_000, 250_000_000):
    assert value(source) is (not unset)


@pytest.mark.parametrize("make,key,unset,value", SOURCES, ids=[s[1] for s in SOURCES])
def test_without_a_worker_the_once_a_second_read_stays(tmp_path, make, key, unset, value):
  params, clock = Params(str(tmp_path)), Clock()
  source = make(params, clock)
  params.put_bool(key, not unset, block=True)
  clock.t = 999_999_999
  assert value(source) is unset
  clock.t = 1_000_000_000
  assert value(source) is (not unset)


def test_the_learned_gas_value_is_saved_without_a_thread_once_the_worker_runs(tmp_path, monkeypatch):
  path = tmp_path / "alpha.json"
  store = GasAlphaStore(str(path), clock=(clock := Clock()))
  store.save_pending()
  assert not path.exists()                       # nothing to save yet

  def no_thread(*_, **__):
    raise AssertionError("control loop started a thread")
  monkeypatch.setattr(bosch_gas_alpha.threading, "Thread", no_thread)
  assert store.maybe_save(0.05) and not path.exists()
  clock.t = 0.9
  assert not store.maybe_save(0.06)              # still at most one save per second
  clock.t = 1.0
  assert store.maybe_save(0.07)
  store.save_pending()
  assert json.loads(path.read_text()) == {"gas_alpha": 0.07}   # the newest value
  path.unlink()
  store.save_pending()
  assert not path.exists()                       # written once


def card_with(sources, store=None):
  names = ("modified_eps_settings", "bcan_blinker_settings", "dash_fault_settings")
  controller = NS(**dict(zip(names, sources[1:], strict=True)))
  if store is not None:
    controller.bosch_longitudinal = NS(gas_alpha_store=store)
  return NS(seatbelt_check=sources[0], CI=NS(CC=controller))


def test_every_control_loop_source_is_refreshed():
  calls = []
  sources = [NS(refresh_settings=lambda i=i: calls.append(i)) for i in range(4)]
  card_hooks.refresh_control_settings(card_with(sources, NS(save_pending=lambda: calls.append('alpha'))))
  assert calls == [0, 1, 2, 3, 'alpha']
  card_hooks.refresh_control_settings(card_with([None] * 4))     # another car: no such sources
  card_hooks.refresh_control_settings(NS(CI=NS(CC=None)))


def test_card_settings_thread_runs_it(monkeypatch):
  from openpilot.selfdrive.car import card
  stop, calls = threading.Event(), []
  instance = card.Car.__new__(card.Car)
  vars(instance).update(params=NS(get_bool=lambda _: False, get=lambda *_, **__: None), CP=NS(openpilotLongitudinalControl=True),
                        aol_card_intent=None, read_slc_configuration=lambda: None, v_cruise_helper=NS(), CI=NS(CC=None))
  monkeypatch.setattr(card, "read_cruise_intervals", lambda *_: None)
  monkeypatch.setattr(card.hooks, "refresh_control_settings", lambda owner: calls.append(owner))
  monkeypatch.setattr(card.time, "sleep", lambda _: stop.set())
  instance.params_thread(stop)
  assert calls == [instance]
