# PBM Honda longitudinal controls

Experimental source for bench and replay testing on a fifth-generation Bosch Honda CR-V and comma four. This work has no vehicle, hardware-in-the-loop or road validation. **Alpha Long disables Honda emergency braking (CMBS/AEB)** on this vehicle. The new controls never select Alpha Long. Do not rely on these controllers or on the radar feed for collision avoidance.

## Choosing a controller

After the CR-V has been identified, open **Settings → Driving → Honda longitudinal** on comma four while parked, offroad and disengaged. Restart the car process to apply the settings. Controller selection uses the CR-V platform fingerprint and Honda hardware flags. The [0x16 angle checks](HONDA_ANGLEPTM.md) remain separate. TLA-A220 identifies the EPS and cannot confirm radar compatibility.

With factory ACC, Honda retains acceleration and braking in every mode. **Receive radar** can separately request the camera-side object feed. The controller table applies only if openpilot longitudinal control was already selected and is available.

| Mode | Object feed | Planner and actuator behavior |
|---|---|---|
| Staging (default) | Optional | Original sunnypilot planner, cruise control and actuator path |
| NRDR standard | Vision only | NRDR planning and dedicated Honda gas, coast and brake commands with speed and grade compensation |
| MVL | Optional | MVL lead planning, gas and road-load learning, grade compensation, low-speed brake correction and acceleration ramp |
| Bosch-A | Required | NRDR planning with fused tracks, turn-off coasting, stop-and-go gap handling, learned road load, brake onset and release shaping |

The radar toggle defaults off. With Alpha Long, Bosch-A requests tracks automatically and Standard ignores the toggle. A healthy stream with no objects can still produce a vision lead. A missing or faulty stream can block engagement or disengage assistance. Switching to Staging and turning off Receive radar restores this branch's original defaults. Restoring factory ACC also requires disabling Alpha Long separately.

## Settings and tradeoffs

- **Econ override** selects the fourth profile in all three NRDR modes. The steering wheel continues to select the underlying staging personality. Turn off Econ to use it again. Nominal following targets are 1.25 s for Aggressive, 1.45 s for Standard, 1.75 s for Relaxed and 2.25 s for Econ. PBM retains the staging Aggressive target. These targets do not guarantee clearance.
- **ACC only** defaults off. Enabling it excludes the model's direct acceleration and stop requests. Camera detections still inform following. The driver must handle intersections, traffic lights and stop signs.
- **Extra stopped gap** adds 0–5 m in 0.5 m increments to real lead obstacles across the prediction horizon, including while moving. Default is 0 m. **Cruise calibration** scales driver cruise speed from 95–105% before sunnypilot applies curve and speed-limit targets. Above 100% can exceed the displayed set speed. Default is 100%. Both apply to Standard and Bosch-A.
- **Set speed assist** and **NRDR curve speed** default off and apply to Standard and Bosch-A with model braking enabled. The former can reduce model slowdown as it nudges acceleration toward cruise. PBM inhibits the adjustment during a stop request. The latter uses predicted turn rate and vehicle roll. Smart Cruise Control vision takes priority.
- Standard and Bosch-A use Human Following when fresh, aligned camera and lead data qualify. Otherwise the planner extrapolates the measured lead. The donor [replay notes](../openpilot/nrdr/features/longitudinal/bosch_a/human_following.py) report two responses 1.05 s and 0.35 s later than stock ACC. Those results concern donor logs. Timing on this CR-V is unknown.
- MVL and Bosch-A persist separate learned factors every minute. Both freeze learning on pedal override. The Bosch-A brake compensation includes Civic-derived coefficients that require independent CR-V validation. All three modes inhibit positive gas while stopping and preserve staging's forward-collision warning probability criterion.

## NRDR Standard compensation

Standard applies compensation automatically. At 50 Hz the controller adds speed-dependent road load, road grade and a small calibrated offset to the requested acceleration. The wind factor scales an estimate of drag based on vehicle speed. It does not measure local wind. Positive force requests gas scaled by the gas factor, zero coasts and negative force requests braking. Gas can rise by at most 60 command units per update. PBM retains its stop guard, which suppresses gas and requests braking during a stop. Disengagement clears the gas ramp and acceleration history.

- **Learn Standard factors** defaults off, matching NRDR's Standard selection. Standard uses the last valid calibration even when learning is off. New installations start with gas and wind factors of 1.0 and a low-force offset of 0 m/s². Enabling learning lets the controller compare delayed commands with measured acceleration under steady conditions. It saves the three values together every minute in `PbmStandardFactors`. Invalid, incompatible or out-of-range records fall back to the defaults. MVL and Bosch-A keep separate calibrations.
- **Standard accel boost** defaults off. It can increase the model's acceleration request based on personality, speed, predicted pedal use and curvature. ACC only, stop requests, pedal override and Set speed assist (including fade-out) inhibit boost. The planner still applies cruise and curve limits.

## Radar and validation

The decoder reads the 16-slot Bosch-A bank on the camera side of ACC-CAN (bus 2 on the normal harness). It uses raw range divided by 16, then subtracts 341/128 m for the CR-V. The object bank may contain camera-fused estimates. A radar-tagged lead does not prove a physically independent measurement. The ATM fixes clear stale status and bound coast history. The car process pairs status with its original sweep timestamp between updates. Radar health, CAN validity, freshness and frequency checks remain active.

Build the matching source, including the parameter library, cereal schema, opendbc, longitudinal solver and existing AnglePTM Panda code. No flashed firmware, prebuilt image, diagnostic changes or DTC clearing are included in this port. This code excludes Nidec-specific PCM and pedal-interceptor features.

Run these tests after building the native dependencies. They exercise synthetic CAN, radar association, model and lead timing, stop requests, controller selection, learning persistence, brake release, disengagement and the existing steering and safety tests.

```sh
PYTHONPATH="$PWD/opendbc_repo:$PWD:$PWD/msgq_repo" python -m pytest -c /dev/null --noconftest -q \
  opendbc_repo/opendbc/car/honda/tests \
  opendbc_repo/opendbc/sunnypilot/car/honda/test_honda.py \
  opendbc_repo/opendbc/safety/tests/test_honda.py \
  opendbc_repo/opendbc/safety/tests/test_release_build.py \
  openpilot/selfdrive/controls/tests/test_honda_angleptm.py \
  openpilot/selfdrive/controls/tests/test_longcontrol.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_stop_hold.py \
  openpilot/sunnypilot/selfdrive/controls/lib/e2e_set_speed/tests \
  openpilot/nrdr/tests
```

For the Standard port, a synthetic comparison against NRDR opendbc fe5e316 used twelve CR-V scenarios with default factors, saved factors and live learning. All 3,600 ACC_CONTROL payloads and corresponding gas, wind and offset values matched in those runs. The [Standard regression tests](../opendbc_repo/opendbc/car/honda/tests/test_standard_longitudinal.py) also check the PBM stop and disengagement behavior separately.

An independent bench review still needs to verify the physical bus and calibration, signal freshness while Alpha Long is active, CAN timing, braking and release on grades, pedal and cancel takeover, close cut-ins, stationary targets, lead departures, loss of radar, and concurrent 0x16 steering. The synthetic tests cannot establish these properties. Keep this experimental build off public roads.

## Sources

- [NRDR development ac552be](https://github.com/nrdr/openpilot/tree/ac552be59339382db66cc7b0b5d6e90096bf809b) supplied planning, fusion, controller logic and tests, including the zoompilot Set Speed Assist port by Zeph Leggett.
- [NRDR opendbc fe5e316](https://github.com/nrdr/opendbc/tree/fe5e31637acc2fc1047b5e8b896ff81dfae4368c) supplied Honda decoding, Standard, MVL and Bosch-A actuator logic, learners and tests.
- [Honda-ATM-Testing-pbm f182881](https://github.com/pinakiitkgp/openpilot/tree/f182881d11bee5de79203d392b9b11d344258319) supplied CR-V radar cross-checks and stale-track fixes.

This software is licensed under a custom license requiring permission for use.
This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
See [LICENSE](../LICENSE), [LICENSE.md](../LICENSE.md) and [opendbc licensing](../opendbc_repo/LICENSE.md).
