"""Dedicated low-latency XCP Array B reader daemon for Honda Bosch-A."""
from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import signal
import threading
import time

from opendbc.car.structs import car
import openpilot.cereal.messaging as default_messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.car.honda import xcp_derived_layout
from openpilot.starpilot.car.honda.xcp_auto_setup import cp_radar_fw, drive_session_id, runtime_unlocked, unlock_completed
from openpilot.starpilot.car.honda.xcp_fw_survey import XcpFwSurvey
from openpilot.starpilot.car.honda.xcp_radar_logger import (
  _DEFAULT_SENDER_LOCK_PATH,
  XcpRadarLogger,
)
from openpilot.starpilot.car.honda.xcp_tx_channel import XcpTxSender

PARAM_KEY = "AlphaHondaXcpRadarAssist"  # the one combined toggle; AlphaHondaXcpDaemon is deprecated/ignored


def _drain_latest(sock, recv_fn):
  latest = None
  while True:
    msg = recv_fn(sock)
    if msg is None:
      break
    latest = msg
  return latest


def _feed_lead(verifier, rs_msg) -> None:
  """radarState event -> verifier reference lead. An event with valid False is no reference (skipped; the last lead ages out);
  the lead is stamped with the event's own logMonoTime, not the time xcpd happened to receive it."""
  if not rs_msg.valid:
    return
  lead = rs_msg.radarState.leadOne
  verifier.on_lead(rs_msg.logMonoTime / 1e9, (float(lead.dRel), float(lead.vRel)) if lead.present else None)


def _survey_parked(cs_msg, ps_msg, mono_ns: int, boot_ns: int) -> bool:
  # card stamps carState with Python monotonic time. C++ pandad uses CLOCK_BOOTTIME.
  if cs_msg is None or not cs_msg.valid or not 0 <= mono_ns - cs_msg.logMonoTime <= 100_000_000:
    return False
  if ps_msg is None or not ps_msg.valid or not 0 <= boot_ns - ps_msg.logMonoTime <= 300_000_000:
    return False
  cs = cs_msg.carState
  ps = ps_msg.pandaStates
  return (cs.canValid and not cs.canTimeout and cs.standstill and abs(cs.vEgo) < 0.1 and
          cs.gearShifter == car.CarState.GearShifter.park and len(ps) > 0 and
          any(p.ignitionLine or p.ignitionCan for p in ps) and not any(p.controlsAllowed for p in ps))


def _boot_ns() -> int:
  return time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))


def run_xcpd(
  *,
  params=None,
  messaging_mod=None,
  stop_event: threading.Event | None = None,
  clock_ns: Callable[[], int] = time.monotonic_ns,
  boot_ns: Callable[[], int] = _boot_ns,
  sender_lock_path: Path | object | None = _DEFAULT_SENDER_LOCK_PATH,
  shm_path: Path | None = None,  # /dev/shm JSON writes are off by default; consumers read the xcpRadar message
  assist_shm_path: Path | object | None = None,
  exit_if_disabled: bool = False,
  poll_sleep_s: float = 0.05,
  sender=None,
) -> None:
  params = params if params is not None else Params()
  messaging_mod = messaging_mod if messaging_mod is not None else default_messaging
  stop_event = stop_event if stop_event is not None else threading.Event()

  if not params.get_bool(PARAM_KEY) or not unlock_completed():
    return

  car_state_sock = messaging_mod.sub_sock("carState", conflate=True)
  radar_tracks_sock = messaging_mod.sub_sock("radarTracks", conflate=True)

  cp_bytes: bytes | None = None
  car_state_seen = False
  latest_v_ego = 0.0

  while not stop_event.is_set():
    cs_msg = _drain_latest(car_state_sock, messaging_mod.recv_one_or_none)
    if cs_msg is not None:
      car_state_seen = True
      latest_v_ego = float(cs_msg.carState.vEgo)
    if cp_bytes is None:
      raw = params.get("CarParams")
      if raw:
        cp_bytes = raw
    if car_state_seen and cp_bytes:
      break
    stop_event.wait(poll_sleep_s)

  if stop_event.is_set() or not cp_bytes or not car_state_seen:
    return

  with car.CarParams.from_bytes(cp_bytes) as CP_reader:
    CP = CP_reader.as_builder()

  if not runtime_unlocked(CP, verified=False):  # the state file's radar FW must be the radar connected this drive
    return

  sender = sender if sender is not None else XcpTxSender()
  pm = messaging_mod.PubMaster(["xcpRadar"])
  logger = XcpRadarLogger(
    CP,
    pipeline_depth=2,
    sender=sender,
    pm=pm,
    params=params,
    radar_topic="xcpRadar",
    use_io_thread=False,
    sender_lock_path=sender_lock_path,
    shm_path=shm_path,
    assist_shm_path=assist_shm_path,
  )
  try:
    if not logger.enabled:
      logger.close()
      if XcpFwSurvey.is_eligible(CP):
        survey = XcpFwSurvey(CP, sender=sender, sender_lock_path=sender_lock_path)
        try:
          if survey.enabled:
            cloudlog.info(f"xcpd: unmapped Bosch-A radar FW ({survey.radar_fw or 'none'}); running parked XCP survey")
            can_sock = messaging_mod.sub_sock("can", timeout=5)
            panda_sock = messaging_mod.sub_sock("pandaStates", conflate=True)
            latest_cs = latest_ps = None
            survey.arm_tx(clock_ns())
            try:
              while not stop_event.is_set() and not survey.done:
                can_strs = messaging_mod.drain_sock_raw(can_sock, wait_for_one=True)
                cs_msg = _drain_latest(car_state_sock, messaging_mod.recv_one_or_none)
                ps_msg = _drain_latest(panda_sock, messaging_mod.recv_one_or_none)
                if cs_msg is not None:
                  latest_cs = cs_msg
                if ps_msg is not None:
                  latest_ps = ps_msg
                now_ns = clock_ns()
                survey.step_io(can_strs, now_ns, parked=_survey_parked(latest_cs, latest_ps, now_ns, boot_ns()))
            finally:
              del can_sock
          else:
            cloudlog.info("xcpd: logger and survey lock held or disabled; idling")
        finally:
          survey.close()
      else:
        cloudlog.info("xcpd: logger disabled for current vehicle or lock held; idling")
      if not exit_if_disabled and not stop_event.is_set():
        stop_event.wait()
      return

    with logger._lock:
      logger.last_v_ego = latest_v_ego

    # A derived (not table) layout in "candidate" status runs read-only here and is compared with radard's own lead on every
    # published frame; radarState carries no XCP input while the assist is gated off (radard subscribes xcpRadar only then).
    verifier = None
    radar_state_sock = None
    radar_fw = cp_radar_fw(CP)
    if radar_fw is not None and xcp_derived_layout.status(radar_fw) == xcp_derived_layout.CANDIDATE:
      drive_verifier = xcp_derived_layout.DriveVerifier(radar_fw, drive_id=drive_session_id())
      if drive_verifier.active:
        verifier = drive_verifier
        radar_state_sock = messaging_mod.sub_sock("radarState", conflate=True)
        logger.frame_observer = lambda event_kwargs: drive_verifier.observe(clock_ns() / 1e9, event_kwargs.get("targets") or [])

    can_sock = messaging_mod.sub_sock("can", timeout=5)
    logger.arm_tx(clock_ns())
    try:
      while not stop_event.is_set():
        can_strs = messaging_mod.drain_sock_raw(can_sock, wait_for_one=True)
        now_ns = clock_ns()
        logger.step_io(can_strs, now_ns)

        cs_msg = _drain_latest(car_state_sock, messaging_mod.recv_one_or_none)
        if cs_msg is not None:
          with logger._lock:
            logger.last_v_ego = float(cs_msg.carState.vEgo)

        rd_msg = _drain_latest(radar_tracks_sock, messaging_mod.recv_one_or_none)
        if rd_msg is not None:
          logger.observe_radar_tracks(rd_msg.radarTracks, now_ns)

        if verifier is not None:
          if verifier.drive_id is None:  # the manager writes the session id when going onroad; pick it up if xcpd started first
            verifier.drive_id = drive_session_id()
          rs_msg = _drain_latest(radar_state_sock, messaging_mod.recv_one_or_none)
          if rs_msg is not None:
            _feed_lead(verifier, rs_msg)
    finally:
      del can_sock
      if verifier is not None:
        verifier.flush()
  finally:
    logger.close()
    if hasattr(sender, "close"):
      sender.close()


def main() -> None:
  stop_event = threading.Event()

  def _handle_sig(_signum, _frame) -> None:
    stop_event.set()

  signal.signal(signal.SIGINT, _handle_sig)
  signal.signal(signal.SIGTERM, _handle_sig)
  run_xcpd(stop_event=stop_event)


if __name__ == "__main__":
  main()
