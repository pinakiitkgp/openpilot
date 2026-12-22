import gzip
import json
import math
import os
import struct
import sys
import time
import tqdm
import traceback
from argparse import ArgumentParser
from opendbc.car.structs import CarParams
from rwd_format.x5a import x5a
from panda import Panda
from opendbc.car.uds import UdsClient, SESSION_TYPE, ACCESS_TYPE, ROUTINE_CONTROL_TYPE, ROUTINE_IDENTIFIER_TYPE, DATA_IDENTIFIER_TYPE, RESET_TYPE, NegativeResponseError, MessageTimeoutError
from unittest import mock

# --events: one machine-readable line per milestone, for the Galaxy flasher (flash_worker.py). Human output is unchanged.
EVENT_PREFIX = "@@EPS_EVENT "
_EVENTS = False
_LAST_DOWNLOAD_EMIT = 0.0


def emit(event, **fields):
  if _EVENTS:
    print(EVENT_PREFIX + json.dumps({"event": event, **fields}), flush=True)


def checksum_detail(fw):
  """What check_rwd verified for this image, in a few words (validate_fw has already passed)."""
  from check_rwd import is_t6z, rom_crc_definitions, shadow_family
  if is_t6z(fw):
    return "V850 bank sums OK · validate sum OK"
  parts = ["sum OK", "negative-sum OK"]
  if rom_crc_definitions(fw):
    parts.append("ROM CRC OK")
  if shadow_family(fw):
    parts.append("monitor shadows OK")
  return " · ".join(parts)

# Honda EPS firmware decryption-key DID. Not present in stock opendbc
# DATA_IDENTIFIER_TYPE (only the old flasher-branch opendbc defined it).
FLASH_DECRYPTION_KEY = 0xF101

# NRCs that mean the ECU's security-access delay timer is running — waiting and
# re-requesting the seed is the only way through. 0x35 (invalid key) is
# deliberately absent: re-sending a key increments the ECU's failed-attempt
# counter and restarts the timer, making the lockout worse.
SEED_DELAY_NRCS = {0x36: 'exceed number of attempts', 0x37: 'required time delay not expired'}
SEED_RETRY_INTERVAL_S = 10.0
DEFAULT_SEED_TIMEOUT_S = 120.0
# The EPS refuses security access for a period after power-up and immediately
# after a session change; don't send the first seed request into that window.
SESSION_SETTLE_S = 0.5

# Checksum constants and validation are canonical in check_rwd.py.
# The former duplicate validator was retired: unknown lengths used to pass,
# and its checksum assertion could be disabled by optimized Python.

# V850 (Ridgeline T6Z / Pilot TG7) bootloader, lab/pilot-tg7/V850_FLASH_PROTOCOL_20261124.md (traced from the boot and
# loader code, run end to end in v850-emu): the same request sequence as below, with three differences handled here.
# - 10 02 hands over to a RAM loader that refuses 10 01/10 03 (7F 10 7E); 11 01 is its only way out. The dry run
#   therefore leaves with 11 01: nothing was erased, so the ECU resets into the untouched app.
# - With consecutive frames back to back the emulated loader dropped about one 36 in 270 without replying; it accepts
#   the same sequence counter again (answered without rewriting). So frames go out at least 1 ms apart and a 36
#   that times out is resent with the same counter.
# - 10 02 answers 7F 10 78 and 50 02 follows 0.4-0.9 s later; the client's response-pending wait covers it.
V850_CF_SPACING_S = 0.001
V850_TRANSFER_RETRIES = 3


def is_v850(fw):
  from check_rwd import is_t6z
  return is_t6z(fw)


def space_consecutive_frames(uds_client, spacing_s):
  """Send ISO-TP consecutive frames at least spacing_s apart, whatever STmin the ECU's flow control asks for."""
  can_client = uds_client._can_client
  send = can_client.send
  can_client.send = lambda msgs, delay=0: send(msgs, delay=max(delay, spacing_s) if len(msgs) > 1 else delay)


def transfer_block(uds_client, seq, data, retries):
  """36 with a resend on timeout: the loader answers a repeated counter positively without writing twice."""
  for attempt in range(retries + 1):
    try:
      return uds_client.transfer_data(seq, data)
    except MessageTimeoutError:
      if attempt == retries:
        raise
      print(f"\n  block {seq:#04x}: no reply, resending ({attempt + 1}/{retries})")
      emit("resend", seq=seq, attempt=attempt + 1, retries=retries)


def auto_int(i):
  return int(i, 0)

def read_file(fn):
  f_name, f_ext = os.path.splitext(fn)
  open_fn = open
  if f_ext == ".gz":
    open_fn = gzip.open
  f_name, f_ext = os.path.splitext(f_name)

  with open_fn(fn, 'rb') as f:
    f_data = f.read()

  return f_data

def validate_fw(fw):
  # No bypass: an image that is malformed or fails a checksum is never flashed.
  from check_rwd import require_uds_flashable, validate_container, validate_firmware
  validate_container(fw)
  validate_firmware(fw)
  require_uds_flashable(fw)


def calculate_session_key(const_bytes, seed_bytes):
  k0, k1, k2 = struct.unpack('!HHH', const_bytes)
  seed = struct.unpack('!H', seed_bytes)[0]
  if k2 == 0:
    k2 = 0x10000

  key = ((seed + k0) ^ (seed * k1) % k2) & 0xFFFF
  return struct.pack('!H', key)

def get_uds_client(can_addr, bus, use_mock=False):
  if not use_mock:
    try:
      panda = Panda(disable_checks=True)
      panda.set_safety_mode(CarParams.SafetyModel.elm327)
    except Exception as e:
      raise SystemExit(f"Could not open the Panda ({e}). Stop openpilot, check the connection, "
                       "or pass --mock to rehearse without hardware.") from e
    uds_client = UdsClient(panda, can_addr, bus=bus)
    print("Using real client")
  else:
    mock_helper = mock.patch('opendbc.car.uds.UdsClient', autospec=True)
    uds_client = mock_helper.start()
    uds_client.security_access.return_value = b'1234'
    uds_client.request_download.return_value = 514
    uds_client.read_data_by_identifier.return_value = b'39990-TG7-A060\x00\x00'
    print("Using mock client")

  return uds_client

def _normalize_app_id(value):
  # TRW/Honda software IDs use '-' and ',' interchangeably as field separators,
  # and the ECU reports them differently than they're stored in the .rwd headers
  # (e.g. ECU 'b39990,TRW,A020' or a modded 'b39990-TLA,A040' vs header
  # 'b39990-TLA-A040'). Normalize both separators to ',' and drop trailing NULs
  # so the seed lookup matches on content.
  return value.replace(b'-', b',').rstrip(b'\x00')

def get_seed_secret(fw, app_id):
  headers = fw.file_headers
  target = _normalize_app_id(app_id)
  for i in range(len(headers[4].values)):
    if _normalize_app_id(headers[3].values[i].value) == target:
      return headers[4].values[i].value

  raise RuntimeError(f"Couldn't find software seed for software application ID {app_id}")

def get_can_address(fw):
  return 0x18da00f1 | struct.unpack('!B', fw.file_headers[2].values[0].value)[0] << 8

# The extended session drops after about 5 s without a request (S3; measured on the V850 app and boot server, 5.0 s kept,
# 5.5 s dropped). A seed retry 10 s later then got 7F 27 7F and the flash stopped: the common case is recovery, right
# after a power cycle, when the boot's seed delay is still running. Tester present every 2 s holds the session while
# the seed requests themselves keep their slow interval.
SESSION_KEEPALIVE_S = 2.0


def keep_session_alive(uds_client, wait_s):
  """Sleep wait_s, sending tester present between 2 s slices so the extended session survives the wait."""
  slices = max(1, math.ceil(wait_s / SESSION_KEEPALIVE_S))
  for i in range(slices):
    time.sleep(min(SESSION_KEEPALIVE_S, wait_s - i * SESSION_KEEPALIVE_S))
    if i < slices - 1:
      uds_client.tester_present()


def request_seed(uds_client, timeout_s):
  """Request a security-access seed, waiting out the ECU's delay timer.

  Per ISO 14229 the ECU restarts its security-access delay timer at power-up if
  the failed-attempt counter was non-zero when it lost power, so a seed request
  made seconds after ignition-on can be refused with NRC 0x37 even on the first
  attempt of a session. Retry on a slow interval until the timer expires.
  """
  deadline = time.monotonic() + timeout_s
  started = time.monotonic()
  attempt = 0
  while True:
    attempt += 1
    try:
      seed = uds_client.security_access(ACCESS_TYPE.REQUEST_SEED)
      emit("seed_granted", attempts=attempt, waited_s=round(time.monotonic() - started))
      if attempt > 1:
        print(f"  seed granted after {time.monotonic() - started:.0f}s ({attempt} attempts)")
      return seed
    except NegativeResponseError as e:
      if e.error_code not in SEED_DELAY_NRCS:
        raise
      reason = SEED_DELAY_NRCS[e.error_code]
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        emit("seed_locked", reason=reason, attempts=attempt, timeout_s=timeout_s)
        print(f"  still refused ({reason}) after {timeout_s:.0f}s over {attempt} attempts.")
        print("  The EPS security-access lockout has not expired. Leave the ignition ON")
        print("  (engine OFF) and retry with a longer --seed-timeout.")
        raise
      wait = min(SEED_RETRY_INTERVAL_S, remaining)
      emit("seed_wait", reason=reason, attempt=attempt, wait_s=round(wait), remaining_s=round(remaining), timeout_s=timeout_s)
      print(f"  attempt {attempt}: {reason} — waiting {wait:.0f}s "
            f"({remaining:.0f}s of {timeout_s:.0f}s budget left)")
      keep_session_alive(uds_client, wait)

def leave_diagnostic_session(uds_client):
  """Drop back to the default session so the EPS isn't left in extended/programming."""
  try:
    uds_client.diagnostic_session_control(SESSION_TYPE.DEFAULT)
    print("Returned EPS to default diagnostic session.")
    emit("session_exit", how="default")
  except NegativeResponseError as e:
    # The V850 RAM loader refuses 10 01 once a flash has started (7F 10 7E); 11 01 or a power cycle are its only exits,
    # and until then the EPS gives no assist. After a failed write the reset boots the recovery server (same IDs), so
    # the flash can be retried straight away.
    print(f"EPS refused the default session ({e}); resetting it (11 01).")
    try:
      uds_client.ecu_reset(RESET_TYPE.HARD)
      print("EPS reset.")
      emit("session_exit", how="reset")
    except Exception as e2:
      print(f"Could not reset the EPS ({e2}) — power-cycle the car.")
      emit("session_exit", how="failed")
  except Exception as e:
    print(f"Could not return EPS to default session ({e}) — power-cycle the car.")
    emit("session_exit", how="failed")


if __name__ == "__main__":
  parser = ArgumentParser()
  parser.add_argument("rwd", help="RWD firmware file to flash")
  parser.add_argument("-b", "--bus", default=1, type=auto_int, help="CAN bus number (default 1)")
  parser.add_argument("--debug", action="store_true", help="Enable debug output")
  parser.add_argument("--danger", action="store_true", help="Run in danger mode that actually performs mutating actions")
  parser.add_argument("--mock", action="store_true", help="Rehearse the dry-run flow with a mock client instead of a Panda")
  parser.add_argument("--seed-timeout", default=DEFAULT_SEED_TIMEOUT_S, type=float,
                      help=f"Seconds to keep retrying the security-access seed request while the EPS "
                           f"reports a delay/lockout (default {DEFAULT_SEED_TIMEOUT_S:.0f})")
  parser.add_argument("--events", action="store_true", help=f"Also print '{EVENT_PREFIX}<json>' progress lines (Galaxy flasher)")
  args = parser.parse_args()
  _EVENTS = args.events

  emit("stage", stage="validate")
  try:
    fw = x5a(read_file(args.rwd))
    validate_fw(fw)
  except (OSError, ValueError) as e:
    emit("checksums", ok=False, detail=str(e))
    emit("error", stage="validate", message=f"Image validation failed: {e}", kind="ValidationError")
    raise SystemExit(f"Image validation failed: {e}") from e
  emit("checksums", ok=True, detail=checksum_detail(fw))

  print(fw)

  can_addr = get_can_address(fw)
  print(f"Connecting to CAN address 0x{can_addr:08X}")
  emit("stage", stage="tester_present")
  try:
    uds_client = get_uds_client(can_addr, args.bus, args.mock)
  except SystemExit as e:
    emit("error", stage="connect", message=str(e), kind="PandaError")
    raise
  emit("client", real=not isinstance(uds_client, mock.Mock), can_addr=can_addr, bus=args.bus)
  # --danger must never proceed on the mock fallback — it would "succeed" without
  # programming the EPS.
  if args.danger and isinstance(uds_client, mock.Mock):
    emit("error", stage="connect", message="--danger requires a real Panda connection (got mock client)")
    raise SystemExit("ERROR: --danger requires a real Panda connection (got mock client)")

  debug_output = list()
  v850 = is_v850(fw)
  if v850 and not isinstance(uds_client, mock.Mock):
    space_consecutive_frames(uds_client, V850_CF_SPACING_S)

  try:
    print("tester present ...")
    uds_client.tester_present()

    print("Getting software version")
    emit("stage", stage="app_id")
    app_id = uds_client.read_data_by_identifier(DATA_IDENTIFIER_TYPE.APPLICATION_SOFTWARE_IDENTIFICATION)
    print(f"Application Software ID = {app_id}")
    emit("app_id", value=bytes(app_id).decode("latin-1", "replace").strip("\x00").strip() if app_id else "")

    print("Set diagnostic session type to 3 (extended diagnostic)")
    emit("stage", stage="extended_session")
    data = uds_client.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
    debug_output = debug_output + [data]
    time.sleep(SESSION_SETTLE_S)

    print("Security access request key for seed 1")
    emit("stage", stage="seed")
    data = request_seed(uds_client, args.seed_timeout)
    debug_output = debug_output + [data]
    secret_key = get_seed_secret(fw, app_id)
    if data is None:
      raise ValueError("Security access request returned no seed data")
    key = calculate_session_key(secret_key, data[-2:])
    print("key = ", key)

    print("Security access send key for seed 1")
    emit("stage", stage="send_key")
    data = uds_client.security_access(ACCESS_TYPE.SEND_KEY, key)
    debug_output = debug_output + [data]

    print("Set diagnostic session type to programming")
    emit("stage", stage="programming_session")
    data = uds_client.diagnostic_session_control(SESSION_TYPE.PROGRAMMING)
    debug_output = debug_output + [data]

    if not args.danger:
      if v850:
        # the V850 loader is now running from RAM and refuses 10 01; reset back into the app (nothing erased)
        print("V850: leaving the loader with ECU reset (nothing erased, the app restarts)")
        uds_client.ecu_reset(RESET_TYPE.HARD)
        emit("session_exit", how="reset")
      emit("dry_run_ok")
      raise RuntimeError('Safe mode: aborting before mutating actions')

    print("Erasing flash")
    emit("stage", stage="erase")
    data = uds_client.routine_control(ROUTINE_CONTROL_TYPE.START, ROUTINE_IDENTIFIER_TYPE.ERASE_MEMORY)
    debug_output = debug_output + [data]

    print("Setting firmware decryption key")
    emit("stage", stage="set_key")
    data = uds_client.write_data_by_identifier(FLASH_DECRYPTION_KEY, fw.keys)
    debug_output = debug_output + [data]

    print("Requesting download")
    emit("stage", stage="request_download")
    if len(fw.firmware_blocks) != 1:
      raise ValueError("exactly one firmware block is required")
    block = fw.firmware_blocks[0]
    length = block["length"]
    max_chunk_size = uds_client.request_download(block["start"], length)
    max_chunk_size -= 2 # subtract header bytes
    if max_chunk_size <= 0:
      # A zero chunk would never advance the transfer loop below.
      raise ValueError(f"ECU reported an unusable max block length ({max_chunk_size + 2} bytes)")

    emit("download", done=0, total=length)
    with tqdm.tqdm(total=length, unit='B', unit_scale=True, disable=_EVENTS) as t:
      cursor = 0x0
      seq = 1
      while cursor < length:
        block_size = min(max_chunk_size, length - cursor)
        chunk = fw.firmware_encrypted[0][cursor:cursor+block_size]
        data = (transfer_block(uds_client, seq, chunk, V850_TRANSFER_RETRIES) if v850 else
                uds_client.transfer_data(seq, chunk))
        debug_output = debug_output + [data]
        seq = (seq + 1) & 0xFF
        cursor += block_size
        t.update(block_size)
        if time.monotonic() - _LAST_DOWNLOAD_EMIT >= 0.25 or cursor >= length:
          _LAST_DOWNLOAD_EMIT = time.monotonic()
          emit("download", done=cursor, total=length)

    print("Requesting transfer exit")
    emit("stage", stage="transfer_exit")
    data = uds_client.request_transfer_exit()
    debug_output = debug_output + [data]

    print("Checking programming dependencies")
    emit("stage", stage="check_dependencies")
    data = uds_client.routine_control(ROUTINE_CONTROL_TYPE.START, ROUTINE_IDENTIFIER_TYPE.CHECK_PROGRAMMING_DEPENDENCIES)
    debug_output = debug_output + [data]

    print("Resetting ECU")
    emit("stage", stage="reset")
    data = uds_client.ecu_reset(RESET_TYPE.HARD)
    debug_output = debug_output + [data]
    emit("flash_ok")

  except Exception as e:
    expected_abort = isinstance(e, RuntimeError) and str(e) == "Safe mode: aborting before mutating actions"
    if expected_abort:
      print(str(e))
    else:
      print(traceback.format_exc())
      if "cursor" in globals() and "length" in globals():
        emit("download", done=cursor, total=length)  # where the write stopped
      emit("error", stage="uds", message=f"{type(e).__name__}: {e}", kind=type(e).__name__)
    if not isinstance(uds_client, mock.Mock) and not (v850 and expected_abort):
      leave_diagnostic_session(uds_client)
    # Dry-run intentionally raises here; treat that as success. Any other failure
    # must be a non-zero exit so callers (e.g. flash.py) don't treat it as done.
    if expected_abort:
      sys.exit(0)
    else:
      sys.exit(1)

  if args.debug:
    print("\nDebug output:")
    print(*debug_output, sep="\n")
