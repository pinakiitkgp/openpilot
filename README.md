# Honda Bosch-A XCP Radar Assist & ATM Angle Testing

Branch: `Biscuit-Labs/openpilot` — `Honda-ATM-Testing`

This branch provides the Honda/Acura Bosch-A (`36802-*`) XCP radar pipeline (Panda `0x1EC00079` read-only XCP carve-out + `xcpd` + `XcpRadarLogger` + `XcpRadarAssist` + Accord-tuned Lead Policy), **one-tap Galaxy onboarding** (**Set up XCP automatically** and **Lock XCP (back to stock)**), automatic derived-layout verification for unmapped radar firmwares, and a standalone parked-only SSH utility ([`enable_bosch_a_xcp.py`](openpilot/starpilot/car/honda/enable_bosch_a_xcp.py)) for advanced inspection or manual recovery.

---

## How the Two Locks Work

A stock Honda Bosch-A radar (`36802-*`) has **two separate XCP gates**:

1. **Radar NVM Enable Flag (`UDS DID 0xFD07`, byte `7` or byte `6`) — One-Time While Parked:**
   - Installing openpilot **does not** modify radar NVM on its own. Writing `2E FD 07` requires UDS service access (`0x18DAB0F1`), which normal Panda driving safety blocks.
   - Until this flag is set, the radar does not reply to XCP `CONNECT` (`0x1EC00079`), and **XCP Radar Assist (Bosch-A)** stays **Locked** in Galaxy.
   - Unlock it **once** from **Galaxy → Vehicle Settings → Set up XCP automatically** (while parked with ignition ON and **Drive Mode** set to **Offroad**). It saves an immutable factory backup before writing a single byte.
2. **Per-Session XCP Seed/Key (`0xF8`/`0xF7` on `0x1EC00079`) — Automatic After Step 1:**
   - Once `DID 0xFD07` is enabled and **XCP Radar Assist (Bosch-A)** (`AlphaHondaXcpRadarAssist`) is On in **Galaxy**, `xcpd` unlocks read-only XCP sessions automatically on every boot/drive using Panda's whitelisted read-only XCP safety carve-out. The toggle is read once when the car starts, so cycle ignition after changing it.

---

## Requirements & Safety Rules

- **Vehicle:** Honda or Acura with a Bosch-A millimeter-wave radar (`36802-*` — not Bosch radarless, not CAN-FD).
- **Device:** Comma 3X or Comma 4 with **Galaxy** connected.
- **Parked Only:** Unlocking or locking `DID 0xFD07` requires the car to be **stationary in Park (`P`)** with **ignition fully ON** (or engine running in Park) and **Drive Mode set to Offroad**. Never run `--enable`, `--disable`, or `--restore` while moving.

---

## Quick Start — Unlock XCP in Galaxy (Recommended)

No SSH is required for normal setup.

### 1. Install or Switch to `Honda-ATM-Testing`

- **Fresh install (on the Comma screen):**
  Tap **Custom Software** during setup and enter:
  ```text
  installer.comma.ai/Biscuit-Labs/Honda-ATM-Testing
  ```
- **Switch branches over SSH (if already on `Biscuit-Labs/openpilot`):**
  ```bash
  ssh comma@<device-ip>
  cd /data/openpilot
  git remote set-branches origin Honda-ATM-Testing
  git fetch origin Honda-ATM-Testing
  git checkout -B Honda-ATM-Testing origin/Honda-ATM-Testing
  sudo reboot
  ```
  The installer clones a single branch, so `set-branches` points `origin` at `Honda-ATM-Testing` before fetching.
- **Already on `Honda-ATM-Angle-Testing`:** nothing to do. That branch is frozen; the next update moves the device to
  `Honda-ATM-Testing` by itself after a reboot, with the same software.

### 2. Fingerprint Your Car Once

Start the car once on this branch so the device saves `CarParamsPersistent` and recognizes your Honda Bosch-A radar.

On non-hybrid Bosch Hondas with a radar and openpilot longitudinal control, starting with the engine off can keep **System Initializing** on screen. If this happens, start the engine and allow about 11 seconds for radar initialization. Driver assistance is unavailable during this wait.

### 3. Run **Set up XCP automatically**

1. Shift into **Park (`P`)** with **ignition fully ON** (or engine running).
2. In **Galaxy**, set **Drive Mode** to **Offroad**.
3. Select **Set up XCP automatically** on the device’s **Vehicle** page or in **Galaxy → Vehicle Settings** and confirm the prompt. The device hides the setup button after successful setup. Use Galaxy for progress details and **Lock XCP (back to stock)**.
   *(If you searched "radar" in Galaxy and landed on **XCP Radar Assist (Bosch-A)** showing **Locked**, this row under **Vehicle Settings** is what unlocks it.)*

What happens while it runs (takes up to 3 minutes; openpilot pauses its car connection and displays live step progress in Galaxy `1/8`–`8/8`):

1. **Safety checks:** Verifies the car is parked (`< 0.5 km/h` on CAN `0x158`), ignition is ON, Panda is not in bootstub, and radar firmware (`22 F1 81`) starts with `36802-`.
2. **Immutable backup:** Reads current `DID 0xFD07` in session `10 60` (`27 61/62`) and saves both a timestamped JSON backup and a never-overwritten `/data/xcp_fd07_backups/<FW>_fd07_factory_original.json` (`O_CREAT | O_EXCL` + `fsync`).
3. **Single-byte unlock + readback verification:** Sets only `byte[7]` (`48` B payloads) or `byte[6]` (`47` B `TLA`/`TGG` payloads) to `0x01`, verifies `22 FD 07` readback, and confirms live XCP `CONNECT` + `SEED/KEY` + 64-byte flash banner read.
4. **Firmware handling:**
   - **Pre-mapped firmware (in table below):** Unlocks **XCP Radar Assist (Bosch-A)** immediately and sets it **On**. The setup row changes to **Done** (greyed out), and **Lock XCP (back to stock)** appears below it.
   - **Unmapped `36802-*` firmware:** Runs a targeted flash survey, derives a candidate `Array B` layout, and runs a read-only parked sanity check. On your next drives, `xcpd` runs read-only while `DriveVerifier` compares XCP against camera-derived `radarState.leadOne` (assist and lead policy stay off until verified). Once it reaches **2+ drives** and **600 s** of matched lead time with **≥ 95% agreement** inside 40 m, the layout promotes to **verified** and **XCP Radar Assist** unlocks automatically.

---

## XCP Radar Assist & Lead Policy

Once unlocked, the same **XCP Radar Assist** toggle appears on the device’s **Vehicle** page and in Galaxy under **Vehicle Settings** and **Long Planner**.

- **XCP Radar Assist (Bosch-A)** (`AlphaHondaXcpRadarAssist`, applies on the next drive)
  - **On:**
    - **20 Hz XCP Track Fusion (`xcpd` → `radard`):** Reads the radar's internal `Array B` target bank at 20 Hz (range, closing speed, and acceleration) and blends fresh, range-matched XCP kinematics into verified radar tracks rather than relying solely on the camera's published object list.
    - **Accord-Tuned Lead Policy (`radar_lead_policy.py`, based on PR #283):**
      - **Freshness & range gating (R1–R6):** Uses XCP velocity only while fresh and matched to the camera track's range; falls back cleanly to the camera Kalman filter when unpaired.
      - **Short pairing hold:** Bridges brief XCP/camera pairing dropouts without velocity spikes.
      - **Dropped in-lane lead hold (up to 2 s):** Retains a confirmed in-lane lead briefly across transient dropouts.
      - **Early vision-confirmed pickup:** Picks up an in-lane lead sooner when both the radar and the driving model confirm it.
      - **Camera-speed contradiction voting:** Votes down anomalous camera velocity spikes when both the model and radar contradict them.
      - **Low-speed lead-speed floor gate:** Applies the lead-speed floor only above `2.0 m/s` ego speed so creep and stop-and-go tracking stay accurate.
  - **Off:** Disables `xcpd` reads completely and reverts to stock radar track and lead handling.

---

## Lock XCP (Revert Back to Stock Anytime)

To return your radar to factory stock from **Galaxy** (no SSH needed):

1. Shift into **Park (`P`)** with **ignition ON** and set **Drive Mode** to **Offroad**.
2. Open **Galaxy → Vehicle Settings → Lock XCP (back to stock)** and confirm.
   - This saves a backup, writes the `DID 0xFD07` XCP-enable byte back to `0x00`, and locks **XCP Radar Assist (Bosch-A)** (takes under a minute).
3. **Cycle the ignition OFF for at least 5 seconds**, then back ON. Some radars only re-read NVM on a full power cycle (rebooting the comma device alone does not power-cycle the radar).

---

## Supported & Pre-Mapped Firmware Table

| Firmware | Family / Header | `FD07` Length (Enable Byte) | `ARRAY_B_BASE` | `REC0` | Kin / Lat Offsets | Live Logger Behavior |
| --- | --- | --- | --- | --- | --- | --- |
| `36802-TBA-A150` | 16 B header | 48 B (`byte[7]`) | `0x400371A4` | `0x400371B4` | `+16` / `+22` | Active on drive |
| `36802-TBA-A160` | 16 B header | 48 B (`byte[7]`) | `0x400371C4` | `0x400371D4` | `+16` / `+22` | Active on drive |
| `36802-TGH-A140` | 16 B header | 48 B (`byte[7]`) | `0x4003695C` | `0x4003696C` | `+16` / `+22` | Active on drive |
| `36802-TLA-A050` | 8 B header | auto-detected | `0x40034478` | `0x40034480` | `+18` / `+24` | Active on drive (CR-V 5G MY17; layout from parked flash survey only; not yet checked on a drive) |
| `36802-TLA-A060` | 8 B header | auto-detected | `0x40034C68` | `0x40034C70` | `+18` / `+24` | Active on drive (CR-V 5G MY17; layout from parked flash survey only; not yet checked on a drive) |
| `36802-TLA-A070` | 8 B header | 47 B (`byte[6]`) | `0x40034CA8` | `0x40034CB0` | `+18` / `+24` | Active on drive |
| `36802-TLA-A080` | 8 B header | 47 B (`byte[6]`) | `0x400333E8` | `0x400333F0` | `+18` / `+24` | Active on drive (layout from parked flash survey; read live on a drive and verified) |
| `36802-TVA-A160` | 8 B header | auto-detected | `0x40034F94` | `0x40034F9C` | `+18` / `+24` | Active on drive (layout from flash survey; read live on a drive and verified) |
| `36802-TVA-A170` | 8 B header | 48 B (`byte[7]`) | `0x40034F94` | `0x40034F9C` | `+18` / `+24` | Active on drive |
| `36802-TVA-A180` | 8 B header | 48 B (`byte[7]`) | `0x40034FB4` | `0x40034FBC` | `+18` / `+24` | Active on drive |
| `36802-TWA-A080` | 8 B header | auto-detected | `0x40035074` | `0x4003507C` | `+18` / `+24` | Active on drive (layout from complete flash survey; read live on a drive and verified) |
| `36802-TWA-A210` | 8 B header | 48 B (`byte[7]`) | `0x400350B4` | `0x400350BC` | `+18` / `+24` | Active on drive |
| `36802-TWA-A330` | 16 B header | auto-detected | `0x400363AC` | `0x400363BC` | `+16` / `+22` | Active on drive (layout from complete flash survey; read live on a drive and verified) |
| `36802-TGG-A070` | 8 B header | 47 B (`byte[6]`) | `0x40033968` | `0x40033970` | `+18` / `+24` | Active on drive |
| `36802-TGG-G060` | 8 B header | 47 B (`byte[6]`) | `0x40034C48` | `0x40034C50` | `+18` / `+24` | Active on drive |
| `36802-TJB-A050` | 8 B header | 48 B (`byte[7]`) | `0x400350B4` | `0x400350BC` | `+18` / `+24` | Active on drive |
| `36802-TXM-A080` | 8 B header | 48 B (`byte[7]`) | `0x40036094` | `0x4003609C` | `+18` / `+24` | Active on drive |
| `36802-TGV-A060` | 16 B header | 48 B (`byte[7]`) | `0x400381AC` | `0x400381BC` | `+16` / `+22` | Active on drive (Acura TLX 2G; layout from flash survey; read live on a drive and verified) |
| `36802-TNY-A030` | 16 B header | 48 B (`byte[7]`) | `0x400360FC` | `0x4003610C` | `+16` / `+22` | Active on drive (layout seen parked; read live on a drive and verified) |
| `36802-THR-A220` | 16 B header | auto-detected | `0x4003928C` | `0x4003929C` | `+16` / `+22` | Active on drive (layout from parked flash survey; read live on a drive and verified) |
| Any other `36802-*` | Unmapped | `47` or `48` B auto-detected | Derived from flash survey | `base + hdr` | Reconstructed | Runs read-only `DriveVerifier` until verified (≥ 2 drives, 600 s, ≥ 95% match); assist stays **fail-closed** until verified |

---

## Advanced: Manual SSH Utility & Unmapped Firmware Surveys

You only need SSH for read-only inspection, manual recovery, or extracting survey files for maintainers. Always stop `openpilot` first so `pandad` releases the Panda:

```bash
ssh comma@<device-ip>
tmux kill-server && sleep 2
```

- **Read-only status check:**
  ```bash
  python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py --status
  ```
- **Manual one-command unlock & survey (same flow as Galaxy):**
  ```bash
  python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py --auto --parked
  sudo reboot
  ```
- **Manual lock / exact-bytes factory restore:**
  ```bash
  # Flip only the XCP-enable byte back to 0x00:
  python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py --disable --parked

  # Or restore exact original DID 0xFD07 bytes from the first-run backup:
  python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py \
    --restore /data/xcp_fd07_backups/<FW>_fd07_factory_original.json --parked
  ```
  Cycle ignition OFF for at least 5 seconds afterward and verify with `--status`.
- **Sharing an unmapped firmware survey with maintainers:**
  - Copy `/data/xcp_fd07_backups/*_xcp_survey.json` via `scp`, **or** let the parked route upload to **Konik Stable** ([stable.konik.ai](https://stable.konik.ai)), request full `rlogs`, and share the route link.
  - Maintainers can reconstruct `_ArrayBLayout(...)` offline from a shared route:
    ```bash
    python3 -m openpilot.starpilot.car.honda.extract_xcp_survey_from_rlog "<route_id_or_rlog_dir>" --export-pages /tmp/pages_out
    ```
    Add the verified entry to `_ARRAY_B_LAYOUT_BY_FW` in [`openpilot/starpilot/car/honda/xcp_radar_logger.py`](openpilot/starpilot/car/honda/xcp_radar_logger.py).

---

## Troubleshooting

- **`XCP Radar Assist (Bosch-A)` shows `Locked`:** Open **Galaxy → Vehicle Settings → Set up XCP automatically** while parked with ignition ON and **Drive Mode** set to **Offroad**.
- **`pandad is still running` (SSH only):** Run `tmux kill-server && sleep 2` and retry.
- **`Ignition appears OFF`:** Turn the ignition fully ON (accessory mode is not enough) or start the engine, and stay in Park (bench setups without an ignition line can pass `--allow-ignition-off`).
- **`Vehicle moving (... km/h)`:** Stop completely and shift into Park (`P`) before retrying.
- **`XCP CONNECT still failed` right after `FD07` write:** Cycle ignition OFF for 5 seconds then back ON so the radar re-reads NVM at startup, then retry or run `--survey-only`.
- **Survey pages time out (`WARN: survey page 0x... unreadable`) on unmapped firmware:**
  - Ensure you are on an updated build (builds prior to PR #233 let Panda drop to `SAFETY_SILENT` ~5 s into a survey).
  - If a few pages fail, retry just those pages with `--survey-only --survey-pages 0xADDR,0xADDR`.
  - If default pages (`0x000A6000`–`0x000AF000`) all read without resolving `_ArrayBLayout(...)`, scan wider: `--survey-only --survey-scan 0x30000 0x180000` (parked with ignition ON; takes several minutes) and share `<FW>_xcp_survey.json`.

---

# StarPilot


[![Ask DeepWiki](https://img.shields.io/badge/Ask-DeepWiki-blue?logo=readthedocs&logoColor=white)](https://deepwiki.com/StarPilotHQ/StarPilot)
[![Discord](https://img.shields.io/discord/1387432184121393333?label=Discord)](https://firestar.link/discord)
[![Last Updated](https://img.shields.io/github/last-commit/StarPilotHQ/StarPilot)](https://github.com/StarPilotHQ/StarPilot)
[![Wiki](https://img.shields.io/badge/Wiki-StarPilot-blue?logo=wiki)](https://wiki.firestar.link)
[![App Store](https://img.shields.io/badge/App_Store-black?logo=apple&logoColor=white)](https://firestar.link/ios)
[![Google Play](https://img.shields.io/badge/Google_Play-green?logo=googleplay&logoColor=white)](https://firestar.link/android)

StarPilot is an open source driver assistance system for comma 3, 3X, and 4. This branch is where you can try StarPilot 7.0.

## What's on testing

* **Lane Centering 2.0** can keep the car centered when only one lane line is visible in certain scenarios. When lane markings are unreliable, it falls back to the driving model's path.
* **Enhanced Stops** improves stops at stop signs and traffic lights. Vision Stop Sign Detection uses the road camera to recognize stop signs.
* **Custom Controllers** improve turning behavior on supported vehicles. The Firestar Lateral Method adapts steering to your car, and StarPilot's longitudinal planner manages acceleration and braking on supported radar and vision-only configurations.
* **Custom Models** let you choose from community fine tunes in Galaxy's Model Manager.
* **On-Device UI Replay** lets you review a recorded drive with the driving interface overlaid on the footage.

## StarPort and companion apps

**StarPort** puts the driving display on a compatible Android Auto head unit, with navigation, music controls, and model connection status. Use Mapbox or Google Maps for route guidance, and play audio through compatible car speakers with Spotify Connect or phone audio.

**Galaxy** lets you change settings, download models, update StarPilot, run diagnostics, and manage dashcam footage from your phone. The native apps connect over Wi-Fi, Firestar Link (HTTPS), or Bluetooth. [Download for iOS](https://firestar.link/ios) · [Download for Android](https://firestar.link/android)

## Getting started

Find supported hardware, installation steps, and settings in the [StarPilot wiki](https://wiki.firestar.link). Ask questions in the [community Discord](https://firestar.link/discord) or [open a driving support ticket](https://firestar.link/logs).

## More driving and device features

* Always On Lateral keeps steering assistance available independently of adaptive cruise on supported vehicles.
* Speed Limit Controller uses dashboard, map, or vision data. Curve Speed Controller learns from how you take curves.
* Driving Profiles and Traffic Mode, adjustable alert volume, and vehicle-specific tuning.
* Bluetooth keyboards, controllers, and steering wheel remotes.
* Sentry Mode records motion while parked. V-ASM uses the driver-facing camera to detect vehicles alongside the car.

## GM-only Features

* Increased LKAS fault resiliency
* ASCM_INT and SASCM support
* Custom lateral torque controller, with special tuning for Bolts
* 50% extra torque on 2017 Chevy Bolt
* Improved lateral and longitudinal tuning
* Dashboard cruise control display speed spoofing for vehicles with pedal interceptor
* Extra steering wheel button functionality for vehicles with pedal interceptor
* Optional toggle to boot comma when remote starting your vehicle

## Development

Dependencies are included as ordinary source folders. No recursive submodule checkout is needed. [upstream-sync.json](upstream-sync.json) records the openpilot baseline and the source revisions used for vendored dependencies.

The familiar development entry points are retained:

| Command | Purpose |
| --- | --- |
| `./build` | Build the device software using the matching AGNOS environment |
| `./build --panda` | Build the supported Panda firmware targets |
| `./c3` | Open the comma 3 interface on a development host |
| `./c4` | Open the comma four interface on a development host |
| `./onroad` | Open the onroad development view |
| `./dev` | Use the isolated host development environment |
| `./test` | Run local pre-push regression checks without changing device artifacts |

See the [build guide](docs/how-to/laptop-device-build.md) for setup, prerequisites, and target-specific behavior. The [UI guide](openpilot/starpilot/ui/README.md) describes desktop previews and their limits.

## Testing and vehicle support

StarPilot retains upstream vehicle and Panda safety interfaces and adds regression coverage for its custom behavior. The [safety workflow](.github/workflows/safety.yaml) and feature tests cover distinct parts of the system. A passing interface test, model comparison, or bench run does not establish driving support for every configuration.

Support depends on the vehicle configuration and enabled feature. An existing vehicle identifier or settings page does not by itself establish driving support. Model Laboratory currently exposes management controls, but paired driving inference remains unavailable pending integration and Chestnut validation.

## Integrations and credits

StarPilot builds on [comma.ai's openpilot](https://comma.ai/openpilot), which provides automated lane centering, adaptive cruise control, lane change assist, and driver monitoring.

* **JetLink** is an experimental integration with Zeph Leggett / ZoomPilot's host software. Run a larger driving model on a compatible USB-connected laptop, phone, tablet, or Jetson. See the [JetLink setup and hardware guide](openpilot/starpilot/models/JETLINK.md).
* **Chestnut eGPU** is supported on comma 3, 3X, and 4. The 3 and 3X may need additional GPS setup. The model switcher also supports comma's tinygrad driving models.
* Additional vehicle and hardware integrations include the comma pedal interceptor, Toyota SDSU, ZSS and CAN filter configurations, pre-AP Tesla, Ford, and Polestar 2.

Ford-specific lateral-control and vehicle-support work includes substantial adaptations from
[BluePilot](https://github.com/BluePilotDev/bluepilot/tree/bp-7.0), principally developed by
[Alan Polk](https://github.com/alan-polk) with additional BluePilot contributors. StarPilot's
implementation has since diverged, but that does not erase its lineage. See [CREDITS.md](CREDITS.md)
for the code-level provenance and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for applicable
upstream notices and terms. BluePilot and its contributors do not maintain or endorse StarPilot;
please direct support requests for this adaptation to the StarPilot project.

Hyundai, Kia, and Genesis angle steering and related vehicle support include substantial adaptations
from [sunnypilot](https://github.com/sunnypilot/sunnypilot/tree/hkg-angle-steering-2025) and its
[opendbc angle-steering branch](https://github.com/sunnypilot/opendbc/tree/hkg-angle-steering-2025).
StarPilot's implementation has diverged significantly; the upstream contributors do not maintain
this adaptation. Detailed code lineage is recorded in [CREDITS.md](CREDITS.md).

## Third-Party Notices

* Portions of this software include modified versions of the Material Design Icons provided by Google under the Apache License 2.0. A copy of the license is included in the `LICENSE-MDI` file.
* Ford support includes software adapted from BluePilot's `bp-7.0` branch. The source repository contains both a standard MIT notice and a separate custom SUNNYPILOT LLC notice; StarPilot preserves both in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
* Hyundai, Kia, and Genesis support includes software adapted directly from sunnypilot's HKG angle-steering branch and sunnypilot/opendbc. StarPilot preserves the applicable notices in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

> This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.

## Branch note: `honda-hu-dash-map-ptm` (head-unit feed on Honda-PTM-Testing)

This branch is Biscuit-Labs `Honda-PTM-Testing` (`7c83d1df7c`) plus StarPort's channel-13 head-unit feed
(`openpilot/starpilot/system/starport/hu_feed.py`) ported from fork commit `5044693486`. StarPilot-only.

- **Schema (additive only):** `Navigation.routeCongestion @14`, `Instruction.exitDegrees..toward @7-@12`,
  `StarPilotCarState.headUnitGps @4`. Ordinals differ from the fork's, so logs are not wire-compatible with it.
  `cereal/gen/cpp` and `libcereal.a` are not regenerated here; rebuild with the repo toolchain.
- **Lanes:** PTM keeps text lanes (`directions`, `activeDirection`). `hu_feed.lane_row` maps them to the head
  unit's bitmask (straight 1 … slight left 128). Merge arrows (256/512) cannot be derived and are never sent.
- **Published by `navigation/route_engine.py` + `runtime.py`** (ported from `5044693486`): `routeCongestion` (Mapbox
  `congestion` annotation, one level per preview point, refreshed every 5 min through Directions Refresh),
  `exitDegrees`/`exitNumber`/`drivingLeft` (roundabout), `roadName`/`roadRef` (step name/ref) and `toward` (banner
  secondary line, else the next road's destinations). Lanes are still PTM's text lanes. Only static and
  stub-runner checks so far: no live Mapbox request or drive. Not ported: the fork's `endWhenOffroad` setting
  (`runtime.end_if_offroad`, needs `owner.py`/Galaxy changes) and its intersection-lane / merge-arrow lane fallbacks.
- **Behaviour change:** `starport/network.py` now yields the other Wi-Fi interface after joining the car's AP.
- **Verification: static only.** Compile, import/name resolution and the added unit tests under a stub runner.
  Full pytest, a real head unit and a drive have not been run.
