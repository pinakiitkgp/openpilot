# Honda AnglePTM on sunnypilot staging

This is an experimental source branch for bench validation. The primary target is the fifth-generation CR-V with the TLA-A220 EPS on comma four. This repository does not include an EPS image or a flasher. The changes have not been verified against a physical EPS, stock radar or comma four. Do not use them on public roads without independent hardware and safety validation.

## Source revisions

- [sunnypilot staging build b5ba280](https://github.com/sunnypilot/sunnypilot/commit/b5ba280f89e675ab2fbeec3e260ad2ec6b1cf546) identifies [041deeb](https://github.com/sunnypilot/sunnypilot/commit/041deebcaac5747be87fad70ce600a896f50c1e1) as its source. This branch starts at that source revision so the software and Panda firmware can be built together.
- The first fork commit imports the unchanged [opendbc tree](https://github.com/sunnypilot/opendbc/tree/4009e8248ad44629c3fc2343e57a317c58772910) from the staging source. The next commit contains the port. Other submodules remain pinned.
- Honda AnglePTM protocol, controller, EPS feedback, timing and safety rules are adapted from [Honda-ATM-Testing-pbm at f182881](https://github.com/pinakiitkgp/openpilot/tree/f182881d11bee5de79203d392b9b11d344258319). The angle port keeps sunnypilot MADS and the original longitudinal defaults. The separate [Honda longitudinal options](HONDA_LONGITUDINAL.md) include experimental CR-V radar support.

## Controls

On comma four, look under **Settings → Driving → Honda angle** after a recognized EPS is detected. On the larger display the controls are in Vehicle. All controls are available offroad while disengaged. With the car running, minimum speed and rate can also be changed in Park at a standstill with assistance and MADS disengaged. These two settings refresh every 100 ms in the background. Angle mode and prediction time change at the next car start.

Angle mode defaults on for recognized AnglePTM images. A saved Off value is preserved, including one stored automatically by an earlier build. Check the switch after upgrading.

| Setting | Default | Behavior |
|---|---|---|
| Angle mode | On | Selects the rack-linear angle controller on a recognized image. Off keeps the stock torque path. |
| Minimum steer speed | 1 mph | Select 0–25 mph. Zero permits angle requests at standstill when authorized. |
| Steering angle rate limit | 170°/s | Select 0–170°/s in steps of 10. Zero disables the additional cap. The controller and Panda still enforce their limits. |
| Steering prediction time | Automatic | Select 5–400 ms in steps of 5 for timed action models. Plan-only models retain their timing. |

The CR-V uses a 16.28 starting ratio, a 2.66 m wheelbase and Panda profile 1. The controller applies the donor's engagement fade, trajectory limits and 0.1 s smoothing for models with curvature smoothing. Switching between stock and rack-linear coordinates invalidates the previous steering calibration. Builds 0x15 and 0x16 handle driver override inside the EPS. The donor's Follow Wheel option is Accord-only and is unavailable on the CR-V.

## Optional lane centering

**Settings → Models → Blendful (Alpha)** works with the default Scarab model and supported custom models, independently of the longitudinal planner. It defaults off. The saved choice follows model changes, so an existing on setting also applies to Scarab after updating.

Blendful uses the selected model’s lane lines, uncertainty and predicted path to adjust curvature before the existing steering filters and limits. It fades during lane changes, turn requests and below 5 m/s. The [sunnypilot curve filter](https://github.com/sunnypilot/sunnypilot/pull/2223) keeps at least 50 ms of smoothing on the correction in curves. Blendful can back off when the path moves away from the lane center. This is a heuristic and cannot identify obstacles.

When Blendful runs, [MVL lane centering](HONDA_LONGITUDINAL.md) stays out of the way even if Blendful deliberately adds zero correction. If the inputs are unusable, Blendful clears its correction. The enabled MVL profile can then apply its own checks. In logs, `modelV2.action.blendfulActive` shows which frames Blendful handled and `modelDataV2SP` reports trust, curvature correction and yielding.

## Safety and validation

The CR-V identity check requires a matching EPS response such as 39990+TLA+A220 at the Honda EPS address. The part number alone cannot identify the build. Angle mode requires live layout-4 status, build 0x15 or 0x16, mode 1, no fault and fresh, aligned rack feedback. Earlier and unknown builds stay in standby. Loss of readiness while in angle mode never switches to torque commands. Gateway-only profiles without direct EPS feedback are excluded.

Use a matched source build including the changed Panda safety code and parameter keys. Stock staging prebuilt files do not contain these checks. The source tree uses the upstream Git LFS endpoint and the remaining submodules. No prebuilt binaries are published here.

Before any vehicle evaluation, verify the actual EPS identity, firmware status, angle sign, rack alignment, sensor freshness, radar forwarding, driver takeover, cancel, brake, steering fault recovery and MADS behavior on an isolated bench. Synthetic tests cannot establish those properties on hardware.

Run the focused host tests from the repository root with the development dependencies installed.

```sh
PYTHONPATH="$PWD/opendbc_repo:$PWD" python -m pytest -c /dev/null --noconftest -q \
  opendbc_repo/opendbc/car/honda/tests \
  opendbc_repo/opendbc/sunnypilot/car/honda/test_honda.py \
  opendbc_repo/opendbc/safety/tests/test_honda.py \
  opendbc_repo/opendbc/safety/tests/test_release_build.py \
  openpilot/selfdrive/controls/tests/test_honda_angleptm.py
```
