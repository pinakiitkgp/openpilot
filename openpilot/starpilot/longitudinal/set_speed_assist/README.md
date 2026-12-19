# Set Speed Assist telemetry

Both planners attach `longitudinalPlan.setSpeedAssist` while SSA owns the experimental-mode candidate, including the fade after switching it off. A missing struct means there is no SSA sample. Old logs and the Accel Boost path have no struct. The existing `accelBoost` field stays zero during SSA ownership.

From a built checkout, export local segments in chronological order with

```sh
python -m openpilot.starpilot.longitudinal.set_speed_assist.export segment0/rlog.zst segment1/rlog.zst > ssa.csv
```

The exporter retains the event validity flag. Filter invalid rows before computing rates and split at gaps in `modelMonoTime`. Join car state and radar by monotonic time when investigating a specific stop or lead.

| Question | Fields to inspect |
| --- | --- |
| What did the planner request? | `model` is the input to SSA. The upstream planner includes its curve offset here. `requested` is the result before the rise limit. `candidate` is the result after it. `lift` equals candidate minus model. Compare with the parent `aTarget`, `shouldStop`, `fcw` and source after planner arbitration and Honda shaping. |
| Which ceiling bound the lift? | Compare `mpc`, `cruise`, `previousCruise`, `approach` and `floor`. `targetSpeed` is in m/s. Acceleration fields use m/s². The CR-V rolling allowance can raise the approach ceiling within the planner limits. |
| Why was assistance reduced? | Check `enabled` and `inhibit` first. A reset clears internal factors. Otherwise inspect `nearFade`, `previewFade`, `planFade`, `curveFade`, `leadScale`, `gain` and `authority`. A factor of zero withdraws its contribution. |
| How did assistance return? | `previousTarget` is the previous planner output. `riseBase` also accounts for the previous constrained candidate. `riseLimited` shows whether the limit applied. `riseJerk` is in m/s³. `recoverySeconds` measures consecutive qualifying clear-road time. |
| Was the CR-V following or launching? | `followSeconds` is zero when headway assistance is unavailable. `leadReleased` comes from Honda stop-gap logic. `promptLift`, `openingLift`, `closingLift` and `rollingIncrease` show the corresponding requests or state. These values overlap and should not be summed. |

## Behavior under evaluation

- A three-second slowdown signal includes both predicted speed loss and lead closing. Its reduction combines with the model's immediate braking reduction. A separate preview uses two adjacent forecast samples between three and ten seconds. It ignores losses up to 1.5 m/s and withdraws assistance at 3 m/s. An isolated low endpoint has no effect.
- The rise limit applies after all lift paths. Falling ceilings bind immediately. At 10 m/s and above, the ordinary limit is 0.40 m/s³. Sustained clear-road hesitation can restore 0.60 m/s³ after 0.75 seconds. At lower speeds the launch and recovery rates blend in. A qualified departure can still request 0.35 m/s² on the first eligible frame. A stronger model request passes through. The limit only governs SSA additions and does not bound vehicle jerk.
- A curve offset in either planner clears stored assistance. A turn signal below 8 m/s on a supported Bosch-A Honda also clears assistance. Input health and freshness checks apply at all speeds. The final planner minimum, lead checks, stop requests and Honda stop hold still apply.

Run the SSA tests with `pytest openpilot/starpilot/longitudinal/set_speed_assist/tests` in a built environment. Compare the planner output and measured acceleration separately. Replaying recorded inputs cannot establish how the vehicle would respond to modified commands.

## CR-V Personalized Stop & Go

In Galaxy, open **Long Planner**, enable **Set Speed Assist**, then turn on **CR-V Personalized Stop & Go**. The preference defaults to off. It applies in Experimental mode with either planner on a fifth-generation CR-V using openpilot longitudinal control. Switching SSA off suspends the profile and preserves its saved preference.

The calibration uses one straight manual restart behind a lead and one straight departure without a lead. Turning and creeping examples were excluded. No route files are needed on the device. The profile is fixed and does not learn while you drive.

| Seconds after first motion | 1 | 2 | 3 | 5 |
| --- | ---: | ---: | ---: | ---: |
| Following (mph) | 2.7 | 6.7 | 9.6 | 15.0 |
| Clear (mph) | 4.1 | 8.6 | 12.1 | 18.0 |

The speed changes give average accelerations for each interval. The profile interpolates these at the interval midpoint speeds to cap SSA additions, including rolling assistance. With either lead present, the ratio of following to clear speed also scales the allowed rate of increase. This is a tuning choice based on a small sample. These speeds are never commanded. The limits blend in above 0.3 m/s and fade out by 8 m/s (about 18 mph). They apply during low-speed rolling as well as departures.

The profile leaves the model request, planner limits, following gap, stop hold and release checks in place. It cannot initiate a restart. Look at `requested`, `riseJerk`, `candidate` and `lift` alongside the final `aTarget`. Check on a closed course before relying on the behavior.
