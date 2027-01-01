# PBM Honda longitudinal controls

Experimental source for bench and replay testing on a fifth-generation Bosch Honda CR-V and comma four. This work has no vehicle, hardware-in-the-loop or road validation. **Alpha Long disables Honda emergency braking (CMBS/AEB)** on this vehicle. The new controls never select Alpha Long. Do not rely on these controllers or on the radar feed for collision avoidance.

## Choosing a controller

After the CR-V has been identified, open **Settings → Driving → Honda longitudinal** on comma four while parked, offroad and disengaged. Restart the car process to apply the settings. Controller selection uses the CR-V platform fingerprint and Honda hardware flags. The [0x16 angle checks](HONDA_ANGLEPTM.md) remain separate. TLA-A220 identifies the EPS and cannot confirm radar compatibility.

With factory ACC, Honda retains acceleration and braking in every mode. **Receive radar** can separately request the camera-side object feed. The controller table applies only if openpilot longitudinal control was already selected and is available.

| Mode | Object feed | Planner and actuator behavior |
|---|---|---|
| Staging (default) | Optional | sunnypilot planner, cruise control and actuator path with Set Speed Assist on and Curve Braking Assist off by default |
| NRDR standard | Vision only | NRDR planning and dedicated Honda gas, coast and brake commands with speed and grade compensation |
| MVL | Optional | MVL lead planning, gas and road-load learning, grade compensation, low-speed brake correction and acceleration ramp |
| Bosch-A | Required | NRDR planning with fused tracks, turn-off coasting, stop-and-go gap handling, learned road load, brake onset and release shaping |
| Zoompilot | Optional | Zoompilot curve and speed limit planning, CR-V Set Speed Assist calibration and the existing Honda actuator path |

The radar toggle defaults off. With Alpha Long, Bosch-A requests tracks automatically and Standard ignores the toggle. A healthy stream with no objects can still produce a vision lead. A missing or faulty stream can block engagement or disengage assistance. For the original Staging behavior, select Staging, leave Stock curve slowdown on and turn off Receive radar, Set speed assist and Curve braking assist. Restoring factory ACC also requires disabling Alpha Long separately.

## Optional XCP radar

**This branch consumes decoded telemetry. It has no onboard XCP reader.** A live bench setup needs a separate trusted source of ATM-compatible `xcpRadar` messages. Switching on the feature alone cannot obtain these measurements. This port adds no ECU unlock, memory access, diagnostic transmissions or Panda changes. The EPS firmware version does not establish that a radar feed is available.

The three controllers listed below each have their own saved choices under **Settings → Driving → Honda longitudinal**. All three switches default off. Changes apply at the next start on eligible development builds with openpilot longitudinal control. Factory ACC, NRDR Standard, passive mode and release builds cannot activate the XCP policy. Enabling these options never enables Alpha Long. **Alpha Long disables Honda CMBS/AEB on this CR-V.**

| Controller | Required camera-side object feed | Saved XCP settings |
|---|---|---|
| Staging | Receive radar | Staging only |
| MVL, including Boston | Receive radar | Shared by both MVL strategies |
| Bosch-A | Already requested by Bosch-A | Bosch-A only |

- **XCP radar assist** matches targets one to one with the camera-side tracks. It uses gated Doppler speed estimates, blends range changes and cross-checks the model and camera readings. A persistent in-lane candidate can qualify early after 0.5 s with vision support. A previously selected lead can persist for up to 2 s under continuity and lane checks while usable telemetry continues.
- **XCP anchor only** restricts radar candidates to XCP-supported tracks or short holds and permits independently tracked XCP targets under additional checks. Vision fallback remains available. This can change which stationary or merging objects qualify.
- **XCP radar points** draws camera-side objects in red, XCP objects in blue and visually associated pairs in purple. Yaw compensation and visual matching affect the display only. A purple dot does not identify a selected lead.

The two additional switches appear when assist is selected. The radar daemon keeps the ordinary Sunny lead calculation running independently. If telemetry is absent, invalid, out of order, over 200 ms old, more than 60 ms ahead, or has no usable targets, the daemon discards XCP state and publishes the ordinary result. It also rejects repeated sample timestamps on new messages, inconsistent ego speeds (over 3 m/s apart), non-finite motion data and reported read timeouts. Radar faults and CAN checks still apply. These checks cannot authenticate a telemetry source or establish the accuracy of its measurements.

The [Cereal schema](../openpilot/cereal/log.capnp) preserves ATM's 20 Hz `xcpRadar` event and registers it for full route logging when supplied. Inspect `radarState.xcp` to distinguish a fresh feed (`receiving`) from a cycle using the optional policy (`active`). The status includes paired and native track counts, early confirmation and held-lead indicators. Point lists are populated only with the overlay enabled. Rebuild cereal and the parameter library with this revision.

### Distance smoothing and track selection

Staging, MVL and Bosch-A share the same range calculation when XCP assist is active. [Biscuit-Labs #441](https://github.com/Biscuit-Labs/openpilot/pull/441) smooths a jump **more than 3.5 m farther** on an established XCP source over 10 model frames (about 0.5 s at 20 Hz). Each frame uses the current measurement. A step from 35.98 m to 41.88 m first publishes 36.57 m. PBM also cancels this ramp if a new measurement comes closer than the published range mid-transition. The rule changes distance only. The existing handoff between sources, camera-dropout bridge and nearer-distance bounds remain separate.

The [tracking tests](../openpilot/nrdr/tests/test_xcp.py) cover six cases from ATM's link-retention tests. The advanced matcher can pair a target 3–16 m farther than the camera object if its speed and other checks agree. Link retention is a fallback when normal matching fails. Its 150 ms motion-data limit, distance cap, path and vision checks, and 1 s grace period do not veto an independent match.

In continuous 20 Hz synthetic runs with the camera object at 28 m, the prior pairing ended after 0.40 s for 160 ms motion data, a 13 m range difference, disabled link retention, an off-path object or a nearer vision lead. With a recent qualifying link it ended after 1.35 s. These are observed times for those inputs. A paired track may never be selected as a lead. A lost pairing with continued valid telemetry can leave a brief speed hold. A failed telemetry stream resets the XCP policy instead. XCP uses only measured vehicle speeds for its history so a moving restart cannot seed the hold from a startup zero.

### Offline comparison

After building, run the [local replay tool](../openpilot/nrdr/tests/replay_xcp.py) from the source root on one CR-V rlog segment containing decoded XCP data. Omit `--anchor-only` to test assist alone.

```sh
PYTHONPATH="$PWD/opendbc_repo:$PWD:$PWD/msgq_repo" python -m openpilot.nrdr.tests.replay_xcp /path/to/rlog.zst --anchor-only
```

The tool compares both radar policies on `modelV2`, `carState`, `radarTracks` and `xcpRadar` in timestamp order. Fork-specific status messages are excluded because their schemas differ. It runs entirely offline without publishing messages or changing vehicle settings. Check that `xcp_messages` and `active` are nonzero and `fallback_mismatch` is zero. Changes in the lead estimate alone say nothing about which estimate was more accurate. No road or hardware validation has been performed.

## Settings and tradeoffs

- **Econ override** selects the fourth profile in all three NRDR modes. The steering wheel continues to select the underlying staging personality. Turn off Econ to use it again. Nominal following targets are 1.25 s for Aggressive, 1.45 s for Standard, 1.75 s for Relaxed (1.45 s with MVL Boston) and 2.25 s for Econ. PBM retains the staging Aggressive target. These targets do not guarantee clearance.
- **ACC only** defaults off. Enabling it excludes the model's direct acceleration and stop requests. Camera detections still inform following. The driver must handle intersections, traffic lights and stop signs.
- **Extra stopped gap** adds 0–5 m in 0.5 m increments to real lead obstacles across the prediction horizon, including while moving. Default is 0 m. **Cruise calibration** scales driver cruise speed from 95–105% before sunnypilot applies curve and speed-limit targets. Above 100% can exceed the displayed set speed. Default is 100%. Both apply to Standard and Bosch-A.
- **Set speed assist** uses the Zoompilot controller to nudge the model’s acceleration toward the cruise target. It can reduce model slowdown. Standard, MVL and Bosch-A share one switch that defaults off and require model braking (ACC only off). Staging and Zoompilot have independent switches that both default on.
- **NRDR curve speed** defaults off and applies to Standard and Bosch-A with model braking enabled. It uses predicted turn rate and vehicle roll. Smart Cruise Control vision takes priority.
- Standard and Bosch-A use Human Following when fresh, aligned camera and lead data qualify. Otherwise the planner extrapolates the measured lead. The donor [replay notes](../openpilot/nrdr/features/longitudinal/bosch_a/human_following.py) report two responses 1.05 s and 0.35 s later than stock ACC. Those results concern donor logs. Timing on this CR-V is unknown.
- MVL and Bosch-A persist separate learned factors every minute. Both freeze learning on pedal override. The Bosch-A brake compensation includes Civic-derived coefficients that require independent CR-V validation. All three modes inhibit positive gas while stopping and preserve staging's forward-collision warning probability criterion.

## Zoompilot Set Speed Assist

All five planners share [Zoompilot’s approach and lift logic](https://github.com/zoompilot/zoompilot/tree/794133263d3970635501d1dddc547385960d9ff7/openpilot/sunnypilot/selfdrive/controls/lib/e2e_set_speed). Each planner keeps its own cruise, lead and stopping limits. The assist can raise the model’s acceleration request toward those limits. It can also reduce a model-requested slowdown.

For the same speed deficit, the approach is brisker at low speeds and gentler on the highway. The approach parameter starts at 0.10 m/s³ up to 8 m/s. It tapers to 0.035 m/s³ at 16 m/s for CR-V Staging and Zoompilot. Standard, MVL and Bosch-A retain the original 14 m/s breakpoint. Near the target, the remaining speed difference divided by one second also limits assistance. Above target this limit is negative. The assist itself never adds braking.

PBM preserves saved preferences, including a previously saved off setting for Staging. Econ uses the Relaxed ceiling.

At or below 5 m/s, Zoompilot’s launch assist requires a present `leadOne` with `radar` set and `modelProb` of at least 0.5. The lead must be pulling away with enough room. A stop request or either turn signal blocks launch. Vision-only operation, including NRDR Standard, cannot trigger this assist.

Honda’s lead tracker can filter `modelProb`. Set Speed Assist uses that value directly, so it can add acceleration even when the latest camera prediction has low confidence or disagrees on distance. The planner still controls when to release a stop.

Logs expose `longitudinalPlanSP.zoompilot.e2eSetSpeed`. The `boost` field is the acceleration added to the model request in m/s² before final planner limits. The report also includes `floor`, `gain`, `fade`, `planFade`, `launch` and `inhibit`.

### Zoompilot planner

Select **Controller → Zoompilot** to run [Zoompilot develop at 79413326](https://github.com/zoompilot/zoompilot/tree/794133263d3970635501d1dddc547385960d9ff7) on the supported CR-V. Each selection takes effect at the next start. The independent **Set speed assist** switch defaults on. Switching it off restores Zoompilot’s Accel Boost while keeping its planner.

- **Curve speed** selects Gentle, Normal (default) or Sporty for Zoompilot's Vision and Map Smart Cruise Control. These profiles scale the lateral acceleration ceiling. The existing Vision and Map switches determine which sources are enabled. A curve target can request up to 1.2 m/s² of deceleration through the cruise candidate. The lead planner and model can still request more braking.
- **Speed Limit Assist** uses the existing mode setting. When enabled, Zoompilot handles the CR-V’s cruise button confirmations and publishes its speed cap to the planner. A press used to confirm a limit can be consumed by the prompt. Honda uses the map speed limit source in this planner.
- **Receive radar** remains optional. Zoompilot uses the existing vehicle and radar messages. PBM XCP, NRDR tuning, ACC only and Econ settings do not apply. Upstream has no Honda stock-gap table, so personality determines the gap. The CR-V keeps its existing gas, brake, steering and disengagement paths.

Zoompilot calculates the assist before the stop-hold decision. A departing lead can contribute to the planned acceleration while the car is still held. The stop request still controls release. Zoompilot resets assistance from the longitudinal control state and uses its own curve fade. Staging adds separate checks for pedals, overrides and the curve slowdown offset. A positive plan value during a hold or override does not establish a gas command.

The only CR-V adjustment to Zoompilot’s planning calibration is the upper Set Speed Assist approach breakpoint. At 14 m/s with 2 m/s left to gain, the approach limit increases from 0.37 to 0.45 m/s². The actual request still depends on the model, cruise and lead limits. This can also increase the request behind a moving lead. The change has no effect with assistance off and its lift fully faded.

Offline replay used 257,624 active frames from 14 of 16 CR-V drives recorded on Honda ATM Angle Testing. With the Standard personality, Vision curve control on Normal and map control off, five drives provided 933 clear-road frames between 8 and 16 m/s with a stable set speed and a shortfall of 0.5–5 m/s. Mean absolute difference between the planner request and the following second’s recorded acceleration fell from 0.140 to 0.117 m/s² on those frames. This measures agreement with the recording on the calibration sample. The recorded vehicle motion stays fixed during replay.

The replay compared upper breakpoints from 14 through 18 m/s. With equal weight for each of the 24 continuous sample windows, the average error was 0.098 m/s² at 14, 0.092 at 15, 0.097 at 16, 0.101 at 17 and 0.106 at 18. The 16 m/s setting gave the lowest frame-weighted error among the settings that also improved the window average. Across the full replay it increased the request by up to 0.059 m/s² while closing on the primary lead. Stop decisions and lead launch activation were unchanged.

In a simulated 30 to 35 mph recovery with a neutral model and a 0.9 s actuator time constant, the car reached 34 mph 0.70 s sooner. Peak overshoot increased from 0.12 to 0.15 mph. Recorded braking response varied by speed and road curvature, so curve timing and deceleration limits retain their upstream values. These checks do not establish on-road performance.

The [port notes](../openpilot/zoompilot/README.md) describe how to check the integration offline.

### Staging settings

Choose **Settings → Driving → Honda longitudinal → Controller → Staging** while offroad to check **Set speed assist**. This switch only affects the supported CR-V with openpilot longitudinal control. It leaves Honda factory ACC, radar selection and the other controllers’ preferences unchanged. A saved NRDR **ACC only** preference has no effect on Staging.

Staging takes the cruise target after Smart Cruise Control and Speed Limit Assist, then limits assistance using the lead planner, previous cruise acceleration and personality-dependent approach rate. Staging still selects the lowest requested acceleration from lead, cruise and model. A curve slowdown from Staging, a forward collision warning or invalid inputs inhibit assistance.

The CR-V calibration allows a firmer recovery between 8 and 16 m/s (about 18–36 mph). At 14 m/s with 2 m/s left to gain, the approach limit rises from 0.37 to 0.45 m/s² before other limits apply. This can also affect acceleration behind a lead. The launch criteria, following time settings, rise rate limit and acceleration ceiling for each personality are unchanged.

The calibration uses offline replay of fifth-generation CR-V CVT drives recorded on Honda ATM Angle Testing. Five drives supplied about 47 seconds of clear-road samples in this speed range with a stable set speed and a shortfall of 0.5–5 m/s. Comparing Staging’s requested acceleration with the car’s recorded speed change over the following second, mean absolute error fell from 0.140 to 0.117 m/s². Replay holds the recorded motion fixed. A closer match does not establish road performance or safety, and simulations showed slightly more overshoot with a slow actuator response.

Staging updates the Accel Boost filters every frame. While Set Speed Assist is on, the planner ignores the boosted acceleration request. On the first frame that reads the switch as off, the planner uses the boosted request even if the previous Set Speed Assist contribution is still fading. Disengagement resets the filters.

During stop hold, Set Speed Assist continues tracking the model request with zero added acceleration. The model, lead planner and cruise control still determine when the stop clears. Once the normal release delay expires, assistance can begin on the release frame if launch conditions are met.

#### Curve Braking Assist

On the supported CR-V, select **Staging** under **Settings → Driving → Honda longitudinal** while parked and disengaged. The three settings below apply only to Staging with openpilot longitudinal control. They do not enable Alpha Long or change factory ACC.

| Setting | Default | Behavior |
|---|---|---|
| Curve braking assist | Off | Supplements the model's braking when a confirmed curve requires more deceleration. |
| Curve comfort | 2.5 m/s² | Visible when the assist is on. Choose 1.5–3.2 m/s² in 0.1 steps. Lower targets request slower turns. |
| Stock curve slowdown | On | Independent stock offset of up to −0.5 m/s². Smart Cruise Control Vision already replaces this offset when enabled. |

The [original Honda ATM controller](https://github.com/pinakiitkgp/openpilot/blob/f182881d11bee5de79203d392b9b11d344258319/openpilot/starpilot/longitudinal/curve_braking_assist.py) checks the predicted path for sustained curvature. It needs three qualifying samples among the last five distinct frames within 300 ms. Stock slowdown can act before confirmation. Once confirmed, the planner clears the stock offset even if the model is already slowing enough or the vehicle is below the comfort speed. A high lateral acceleration forecast can still block Set Speed Assist and Accel Boost without adding braking.

Staging always considers the model's acceleration request with openpilot longitudinal control, so this port uses that condition in place of Honda ATM's Experimental Mode flag. Staging's lead, cruise, speed limit and Smart Cruise Control limits still apply. Actual cornering speed can differ from the comfort target.

## NRDR Standard compensation

Standard applies compensation automatically. At 50 Hz the controller adds speed-dependent road load, road grade and a small calibrated offset to the requested acceleration. The wind factor scales an estimate of drag based on vehicle speed. It does not measure local wind. Positive force requests gas scaled by the gas factor, zero coasts and negative force requests braking. Gas can rise by at most 60 command units per update. PBM retains its stop guard, which suppresses gas and requests braking during a stop. Disengagement clears the gas ramp and acceleration history.

- **Learn Standard factors** defaults off, matching NRDR's Standard selection. Standard uses the last valid calibration even when learning is off. New installations start with gas and wind factors of 1.0 and a low-force offset of 0 m/s². Enabling learning lets the controller compare delayed commands with measured acceleration under steady conditions. It saves the three values together every minute in `PbmStandardFactors`. Invalid, incompatible or out-of-range records fall back to the defaults. MVL and Bosch-A keep separate calibrations.
- **Standard accel boost** defaults off. It can increase the model's acceleration request based on personality, speed, predicted pedal use and curvature. ACC only, stop requests, pedal override and Set speed assist (including fade-out) inhibit boost. The planner still applies cruise and curve limits.

## MVL Boston on the Bosch CR-V

While offroad, choose **Settings → Driving → Honda longitudinal → Controller → MVL**. The two switches below default off and take effect after a restart. They operate independently. Both require MVL with openpilot longitudinal control on the supported CR-V. Choosing Staging, NRDR standard, Bosch-A or factory ACC bypasses both switches. The switches do not enable Alpha Long or change the radar setting.

**MVL Boston planner** selects the following behavior in place of the original NRDR MVL profile.

- Lead prediction incorporates model acceleration for qualified leads. It falls back to the original lead extrapolation when model lead data is unavailable or invalid. **Relaxed starts at 1.45 seconds**, the same as Standard. Check any existing time-gap offsets because the two MVL profiles share advanced tuning.
- Cruise acceleration uses filtered speed and the previous selected acceleration. **ACC only** uses base ceilings of 1.6, 1.2, 0.8 and 0.6 m/s² at 0, 10, 25 and 40 m/s. With model braking enabled, the Boston planner uses the vehicle acceleration limit for cruise and selects the lowest acceleration from the model, cruise and lead planner. Cruise multipliers apply only to ACC only or the separate PBM Econ curve.
- Curve slowdown uses predicted turn rate and roll with model braking enabled. Smart Cruise Control vision takes priority. The Boston personality boost replaces the pedal-override boost. Set speed assist, ACC only, curve slowdown, pedal override and stopping inhibit the boost.
- Gas offset learning requires positive propulsion. Boston stores gas, wind and offset factors separately from NRDR MVL. **Reset Boston learning** clears only that calibration on the next Boston learner start. **PBM adaptive gas** overrides the native learner and retains its own shared MVL calibration.
- On torque steering with a usable VIN, the Boston profile records steering angle estimates in 5 mph bands for diagnostics. They never drive steering. **0x16 angle steering skips this estimator** because the estimator needs a normalized torque command.

**MVL lane centering** applies a bounded correction before the existing curvature and steering limits. When [Blendful](HONDA_ANGLEPTM.md#optional-lane-centering) handles a frame, MVL does not add a second correction, even while Blendful yields to the model. With Blendful off or unavailable, MVL uses its own checks. The correction needs both lane lines with adequate confidence, a plausible lane width and at least 5 m/s. Driver steering, lane changes, invalid inputs and maneuver plans suspend it.

The default lane offset is 0 cm, adjustable from 30 cm left to 30 cm right. Corrections have an 8 cm deadband. **Pause on signal** defaults on and fades out the correction while signaling. **Model authority** defaults to 100%. A confident model path progressively suppresses centering as its distance from the target grows from 15 to 50 cm. This relies on path uncertainty data. It cannot identify an obstacle or tell a deliberate avoidance maneuver from drift. Lower authority allows stronger correction during such a maneuver.

## MVL and Bosch-A tuning

Select **MVL** or **Bosch-A** under **Honda longitudinal**, then open **Advanced tuning**. Each has an independent profile. Changes apply at the next process start. **Reset tuning** restores the selected advanced profile without erasing its learned calibration. The profile is shared by the planner and the stop controller for the drive.

**MVL accel boost** and **Bosch-A accel boost** are separate switches, both off by default. When enabled they use sunnypilot's personality-based boost. When disabled, the original MVL profile keeps NRDR's native pedal-override boost and Bosch-A uses no extra boost. The Boston profile hides the MVL boost switch and uses its own boost logic. ACC only excludes all boost. Gas and wind learning operate independently.

| Setting | How it changes planning |
|---|---|
| Aggressive, Standard, Relaxed and Econ | Each personality has a time-gap offset and two weights. Increasing the weights penalizes changes in acceleration and jerk. PBM retains a minimum nominal headway of 1.25 s. |
| Cruise acceleration | Four multipliers from 0.5× to 1.5× apply at 0, 10, 25 and 40 m/s. The controller interpolates between them and retains vehicle and personality limits. |
| Following | Adjust low-speed jerk weighting, the lead braking estimate and the base stop distance. The distance can add up to 1.5 m to the solver's 6 m baseline. Combined with extra stopped gap, the total addition is capped at 5 m. These are planning targets, never guaranteed clearances. |
| Stopping | Adjust the speed threshold, stop acceleration and rate of brake buildup. MVL defaults to 0.3 m/s and 1 m/s³. Bosch-A defaults to 0.5 m/s and 0.3 m/s³. Both default to −2 m/s². |
| Bosch-A following | Tune the braking threshold and limit for a lead sustaining deceleration. Human Following retains control of lead trajectory selection. |
| Bosch-A adaptive hold | Enable or disable grade and gap compensation. Adjust the rolling hold target, transition speed, proximity scale and grade compensation. At standstill the target requests at least 1 m/s² of braking magnitude. The aligned first-lead distance comes from the solver. A second lead alone cannot supply that distance. |

NRDR normally uses its advanced tune with the non-MVL planner. PBM extends the applicable weights, cruise curve and stopping settings to MVL while keeping its own lead extrapolation, Econ cap and brake control. PBM retains the staging forward-collision warning criterion, stop guard and pedal-override protections. The startup settings exclude the Nidec and pedal-interceptor controls that do not apply to this Bosch CR-V.

### Optional NRDR file import

If `/data/nrdr_long_tune.json` exists, **Import NRDR tune** offers to replace the selected advanced profile. Inspect the file before confirming. Omitted fields take defaults, numeric settings are bounded, and unknown fields have no effect. Import retains only the selected mode's settings. The running controllers do not poll the file. Editing or deleting the file alone leaves saved profiles in place. The [NRDR file editor](../openpilot/nrdr/features/longitudinal/long_tune.py) supports `show`, `set` and `reset` for the file.

### PBM adaptive gas

Under **Honda longitudinal**, select **MVL** or **Bosch-A** and enable **PBM adaptive gas** while offroad. Each controller has its own switch, off by default. The change takes effect on the next car process start. Turning it off restores the selected profile’s native learner and saved calibration. The switch leaves the planner, brake logic, radar selection, 0x16 steering and Alpha Long selection alone.

The learner compares measured acceleration with the controller’s acceleration command about 460 ms earlier. That delay comes from six rolling CR-V recordings cited in the Honda ATM code. It is an estimate for this configuration. Only the calibration uses the delay. Gas commands still go out on the usual 50 Hz cycle.

- Learning starts at 5 m/s. Corrections fade in between 3 and 5 m/s. The nominal gas and road-load factors start at 1, with zero offset. The mapping preserves each controller’s zero-gas threshold.
- Steady acceleration adjusts throttle gain (0.65–1.35). Near cruise, speeds below 22 m/s adjust the offset (±0.10 m/s²), and higher speeds adjust road load (0.75–1.35). Only one factor changes at a time.
- The error must exceed 0.03 m/s² in the same direction for 13 eligible samples. At or above 0.08 m/s² for half a second, the learning rate starts to rise, reaching up to twice the base rate after one second. Per-second changes are capped at 0.10 for gain, 0.05 for road load and 0.05 m/s² for offset.
- The learner rejects unstable commands and pitch, timing discontinuities, missing orientation, invalid CAN, pedal overrides, braking, stopping, disengagement and limited or saturated gas. A sustained grade estimation error or unusual wind can still bias learning.
- **Reset adaptive gas** clears only the selected controller’s adaptive record on its next adaptive startup. A missing or unknown VIN makes adaptive calibration session-only. The original NRDR records stay separate.

The [offline tests](../openpilot/nrdr/tests/test_crv_adaptive.py) include five cycles of acceleration and coast with delays from 0 to 700 ms. All three factors stayed neutral for each tested delay. A separate fixed-speed simulation at 15 m/s used a 0.4 m/s² request, 460 ms delay and identical starting gains of 1 for PBM and the Honda ATM learning rule. With 20% less throttle response, the error settled within 0.03 m/s² in 6.46 s versus 6.94 s on the MVL map and 4.00 s versus 4.42 s on Bosch-A. With 10% less response, confirmation added 0.24 s on both maps. These are simplified lookup simulations, with no vehicle or planner feedback beyond the simulated throttle response.

### Saved calibration

**Reset learning** schedules a reset for the selected controller's next active startup. Turn it off before then to cancel. Other modes keep their calibrations and tuning. MVL and Bosch-A validate a record of the mode, learner version, vehicle fingerprint, a VIN digest when available, factors and a checksum. Without a usable VIN the fingerprint identifies the platform only. Older untagged lists and invalid records start with nominal gas and wind factors of 1 and an MVL offset of 0. The next periodic save replaces the old record.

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

A separate comparison covered 7,200 nominal ACC_CONTROL frames across MVL with radar off and on and Bosch-A, using both nominal and preloaded factors. The command bytes and learned values matched the pinned NRDR implementation for those simulated inputs. That comparison supplies acceleration requests directly. It does not validate perception, lead selection or closed-loop response. Override and uphill stop cases intentionally differ from the donor.

An independent bench review still needs to verify the physical bus and calibration, signal freshness while Alpha Long is active, CAN timing, braking and release on grades, pedal and cancel takeover, close cut-ins, stationary targets, lead departures, loss of radar, and concurrent 0x16 steering. The synthetic tests cannot establish these properties. Keep this experimental build off public roads.

## Sources

- [MVL Boston sp-honda-202612](https://github.com/mvl-boston/openpilot/tree/389a6d0fc9c1999ed1fc8da0a18366fc25b72bb2) supplied Boston planner behavior, lane centering and its tests. [MVL Boston opendbc](https://github.com/mvl-boston/opendbc/tree/f0013e2252a2f1647da44fc1c4e871d848179c30) supplied the offset learning condition and torque steering estimator.
- [NRDR development ac552be](https://github.com/nrdr/openpilot/tree/ac552be59339382db66cc7b0b5d6e90096bf809b) supplied planning, fusion, controller logic and tests, including the zoompilot Set Speed Assist port by Zeph Leggett.
- [NRDR opendbc fe5e316](https://github.com/nrdr/opendbc/tree/fe5e31637acc2fc1047b5e8b896ff81dfae4368c) supplied Honda decoding, Standard, MVL and Bosch-A actuator logic, learners and tests.
- [Honda-ATM-Testing-pbm f182881](https://github.com/pinakiitkgp/openpilot/tree/f182881d11bee5de79203d392b9b11d344258319) supplied CR-V radar cross-checks, stale-track fixes, decoded XCP fusion and radar point display, and the delayed gas learner used as the basis for PBM adaptive gas.

This software is licensed under a custom license requiring permission for use.
This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
See [LICENSE](../LICENSE), [LICENSE.md](../LICENSE.md) and [opendbc licensing](../opendbc_repo/LICENSE.md).
