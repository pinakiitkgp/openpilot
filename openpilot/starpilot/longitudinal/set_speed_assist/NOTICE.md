# Set Speed Assist: provenance and license

Set Speed Assist (SSA) is ported from zoompilot's `e2e_set_speed` package
(`openpilot/sunnypilot/selfdrive/controls/lib/e2e_set_speed/`), commits `e6baf0b50`
(Set Speed Assist, lift-only toward chill's answer) and `2e9506a87` (approach pace and plan fade).
Copyright (c) 2026-, Zeph Leggett (zoompilot).

zoompilot's `LICENSE.md` is the sunnypilot Custom MIT License (Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC),
which requires permission for commercial, for-profit or closed-source use and requires these acknowledgments:

- This software is licensed under a custom license requiring permission for use.
- This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.

Contact sunnypilot Support for permission requests.

## Differences from the zoompilot source

- `op_long_cruise_jerk` is a local copy of zoompilot's `smart_cruise_control/limits.py` table
  (`[0, 10, 25, 40] m/s -> [1.6, 1.2, 0.8, 0.6] m/s^3`), the same numbers as this tree's `J_CRUISE_VALS`.
- Both planners publish a local `longitudinalPlan.setSpeedAssist` struct while SSA owns the model candidate. See [Telemetry](README.md).
- The enable flag is the param `SetSpeedAssist` (default off), re-read every second by the controller itself.
- `hook.py` is new: one helper both longitudinal planners call at the Accel Boost site.
- After the planner releases a stop, a positive acceleration request enables launch assist. When the immediate request is zero, a position plan that runs ahead can supply the Accel Boost personality bias within the assist's existing limits.
- The three-second speed-plan fade is supplemented by a sustained-loss check out to ten seconds. An active stop request clears the lift at any speed.
- The lift uses a lower approach ceiling at launch and tapers near set speed. A stronger model request passes through the assist unchanged.
- After stop release, a short-term speed prediction can bring the first eligible request to 0.35 m/s² within personality and planner limits. On the CR-V, this also works with a vision-only or fused lead when each present track has high vision confidence and is pulling away. The Honda stop hold remains in control.
- At standstill, the end of the position plan alone cannot trigger a launch. A position-only bias requires early displacement on a clear road. Assistance at all speeds requires fresh, healthy inputs and active longitudinal control. At standstill, the initial forecast speed must agree with vehicle speed within 1 m/s. Driver pedal input clears the lift.
- The assist respects the lower of current and previous cruise limits, the MPC and the approach pace even when a previous lift is fading out. The planner still applies its final minimum to stronger model requests.
- The curve fade uses the stock Curve Speed look-ahead and eases off on sharper bends. The lead time-to-contact fade starts at 8 seconds, with the separate Honda close-lead gate still active.
- On a clear, steady road with sustained weak acceleration and a large speed deficit, the assist can return to its existing floor faster using Add Extra Boost’s recovery thresholds. It adds no second acceleration command.
- The curve fade uses the larger of measured and predicted lateral acceleration, retaining full curve allowance through 1.65 m/s² and tapering to zero at 1.8 m/s². An active stock Curve Speed reduction clears the lift.
- On the fifth-generation CR-V, a gently closing radar lead can retain up to 0.30 m/s² of lift. The allowance ramps in from 0.25 to 0.75 seconds of headway beyond the active MPC target. Both lead slots must permit it, and the planner still applies its MPC and cruise limits. The planner uses the greater of this allowance and the ordinary lift.
- A radar-confirmed lead pulling away can restore lift while the normal lead gate is recovering. The allowance uses the same headway and acceleration limits, ramps in from 0.5 to 1.0 m/s of opening speed, and tapers with curve and cruise limits. Every present lead must qualify.
- After the lead gate clears, the CR-V can restore its normal lift on a 0.5 s gate ramp when fresh radar confirms adequate headway and all leads qualify. The ordinary gate ramp is 2 s, and the faster recovery uses the same jerk limit as the pulling-away lift. The planner still applies its MPC and cruise limits.
- On the fifth-generation CR-V, once the ordinary lift reaches its approach limit between 0.7 and 8 m/s, that limit can rise by up to 0.25 m/s² for a sustained departure. This requires a positive model request, a rising forecast, and every lead track to be radar-confirmed, high-confidence and pulling away beyond the active following gap. The increase ramps at 0.60 m/s³ and clears independently of the ordinary lift. The same set-speed taper, MPC and cruise limits apply.
- PBM adds an optional fifth-generation CR-V profile that limits low-speed Set Speed Assist additions and their rate of increase using two manual departures. See README.md for calibration and scope.
