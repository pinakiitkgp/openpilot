# PBM Honda XCP & `pandad` Safeguards

Reference notes for the safety and validation hardening merged in **PR #7** (`6bffcfd8b`) on `Honda-ATM-Testing-pbm`.

## Scope & Impact
- **Hardening only:** Live radar tracking, lead fusion, steering, and longitudinal behavior for already-unlocked, mapped CR-V radars (such as `36802-TNY-A030` and `36802-TLA-A060`) are unchanged.
- **Files governed by these notes:**
  - `openpilot/selfdrive/pandad/pandad.cc`
  - `openpilot/selfdrive/pandad/xcp_tx_channel.h`
  - `openpilot/selfdrive/pandad/pandad` and `openpilot/selfdrive/pandad/pandad.o` (tracked ARM64 AGNOS binaries)
  - `openpilot/selfdrive/pandad/tests/test_xcp_tx_parse.cc`
  - `openpilot/starpilot/car/honda/xcp_tx_channel.py` and `openpilot/starpilot/car/honda/tests/test_xcp_tx_channel.py`
  - `openpilot/starpilot/car/honda/enable_bosch_a_xcp.py` and `openpilot/starpilot/car/honda/tests/test_enable_bosch_a_xcp.py`
  - `openpilot/starpilot/car/honda/xcpd.py`, `openpilot/starpilot/car/honda/xcp_fw_survey.py`, and `openpilot/starpilot/car/honda/tests/test_xcp_fw_survey.py`

---

## 1. `pandad` & XCP Transmit Channel

- **Owner-only socket:** `/tmp/honda_xcp_tx.sock` is created with `fchmod(fd, 0600)` before `bind()` (both in `pandad.cc` and `xcp_tx_channel.py`). `pandad.cc` also uses `lstat()` and refuses to unlink/replace non-socket or foreign-owned files.
- **Lockstep 8-byte request allowlist:** Both C++ `valid_xcp_request()` (`xcp_tx_channel.h`) and Python `_valid_request()` (`xcp_tx_channel.py`) enforce `len == 8` and allow only:
  - **Opcodes:** `0xFF`, `0xFE`, `0xFD` (zero-padded bytes 1..7); `0xF8` (`0x00 0x04` + zeros); `0xF7` (`byte[1] == 4`, bytes 6..7 zero); `0xF4` (`size` in `1..7`, bytes 2..3 zero).
  - **Read-only address windows:**
    - Application flash (parked surveys): `[0x00030000, 0x00180000)`
    - Array B RAM (live logger): `[0x40030000, 0x4003C000)`
- **Upstream sync & enhancement rules:**
  - **Never overwrite `openpilot/selfdrive/pandad/pandad` or `pandad.o` with an upstream `Biscuit-Labs` binary** without preserving the `pandad.cc` and `xcp_tx_channel.h` safeguards and **re-cross-compiling ARM64 `pandad` against AGNOS system libraries** (`libusb-1.0.so.0`, `libstdc++.so.6`, `libgcc_s.so.1`, `libc.so.6`; max symbol versions `GLIBC_2.38`, `GLIBCXX_3.4.32`).
  - If a future feature needs new XCP opcodes (for example DAQ streaming commands) or reads outside those flash/RAM windows, update **both** `xcp_tx_channel.py` and `xcp_tx_channel.h`, update `test_xcp_tx_channel.py` and `test_xcp_tx_parse.cc`, and rebuild ARM64 `pandad` / `pandad.o`.
  - Adding a new Bosch-A `36802-*` Array B layout inside `0x40030000–0x4003C000` requires no `pandad` change.

---

## 2. `enable_bosch_a_xcp.py` Safeguards & Trade-Offs

- **Continuous `ParkedTransport` gate:** Enforced across passive startup, active UDS/XCP calls, writes, post-write waits, and surveys (including the derived-layout pause):
  - Checksummed `ENGINE_DATA` (`0x158`) with `0.00 km/h`, unbroken counter, and age `<= 0.10 s`.
  - Checksummed gear selector on the selected bus with unbroken counter and age `<= 0.30 s`:
    - `0x191` CVT: `SHIFTER_POSITION_VALID` (`data[5] & 0x20`), `SELECTED_P` (`data[0] & 0xF == 1`), and `GEAR_SHIFTER == 1` (`data[5] & 31 == 1`).
    - `0x1A3` AUTO: `GEAR_SHIFTER == 1` (`data[4] & 15 == 1`).
  - Ignition ON (`ignition_line` or `ignition_can`) and expected Panda safety mode (`SAFETY_SILENT` while passive, active mode afterward; `controls_allowed == False` while passive).
  - Any refusal latches permanently for the session (`ParkedCheckError`); only teardown (`0xFE` disconnect / `10 01` session reset) uses the raw transport afterward.
- **Bench flags restricted:** `--allow-ignition-off`, `--allow-unknown-fw`, and `--no-disconnect` are accepted for `--status` only.
- **Strict FD07 writes & restores:**
  - `--restore` requires complete backup metadata (`schema_version`, `original_sha256`, `fd07_len`, `enable_byte_idx`, `enable_byte_val`, `radar_fw`) matching the live radar firmware (`36802-[A-Z0-9]{3}-[A-Z0-9]{4}`).
  - Rejects any diff outside the single XCP-enable byte in `DID 0xFD07` (both enable/disable and restore).
  - Verifies exact `6E FD 07` ACK and `62 FD 07` readback.
  - Clears stale runtime unlock state before a change/disable; on post-write failure, warns that radar settings may have changed and exits without attempting an automatic rollback.
- **Known trade-offs:**
  - **Bench testing:** `--enable`, `--disable`, `--restore`, and `--survey-only` on a desk-bench radar ECU without simulated `0x158` + `0x191`/`0x1A3` CAN frames will be refused by design. Standalone scratch scripts that do not go through `enable_bosch_a_xcp.py` or `pandad` are unaffected.
  - **Manual-transmission Hondas:** Cars without `0x191` or `0x1A3` gearbox messages will be refused for setup and parked surveys by design (does not affect CVT CR-V).
- **Upstream sync note:** Future `Biscuit-Labs` changes to `enable_bosch_a_xcp.py` should be reviewed carefully during merges so they do not silently weaken `ParkedTransport`, backup validation, or single-byte `FD07` constraints.

---

## 3. Parked Survey Gate (`xcpd.py` & `xcp_fw_survey.py`)

- **Unmapped firmware only:** `_survey_parked()` applies solely to parked flash surveys for unmapped radar firmware; live mapped radar reading is unaffected.
- **Clocks & freshness:**
  - `carState` is stamped with Python `CLOCK_MONOTONIC` (must be valid, `0 <= mono_ns - logMonoTime <= 100 ms`, `canValid`, not `canTimeout`, `standstill`, `|vEgo| < 0.1`, `gearShifter == park`).
  - `pandaStates` is stamped with C++ `CLOCK_BOOTTIME` (must be valid, `0 <= boot_ns - logMonoTime <= 300 ms`, non-empty, ignition ON, no `controlsAllowed`).
- **Fail-closed:** Losing parked evidence after a survey session starts sends `0xFE` disconnect once and permanently aborts (`error_parked_check`).

---

## 4. Fast Update Receipt (`prebuilt.json`)

- `openpilot/common/prebuilt_manifest.py` hashes all files not under its runtime UI/Galaxy exemptions — including `AGENTS.md`, `docs/`, `openpilot/selfdrive/pandad/`, and `openpilot/starpilot/car/honda/`.
- Always refresh `prebuilt.json` after committing changes to any protected path.
- **Windows / WSL2 `/mnt/c` pitfall:** Do **not** run `prebuilt_manifest.write_receipt()` directly against `/mnt/c/...` (DrvFs reports `0o777` mode bits on all files, producing the wrong SHA-256). Compute the digest from git's tree instead:
  ```python
  receipt = {"schema_version": 1, "protected_inventory_sha256": pm.revision_digest(git, "HEAD")}
  ```
- Verify after committing `prebuilt.json`:
  ```bash
  python3 tools/ci/check_prebuilt_receipt.py
  ```
