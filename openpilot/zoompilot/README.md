# Zoompilot longitudinal planner for the Bosch CR-V

The source is [zoompilot/zoompilot develop, 79413326](https://github.com/zoompilot/zoompilot/tree/794133263d3970635501d1dddc547385960d9ff7). The curve planning limits use the [opendbc revision pinned by that commit](https://github.com/zoompilot/opendbc/tree/f232a9ef4444c63cb379bd509ea23cb952df5d7d), `f232a9ef`. Original source notices and the repository MIT licenses apply.

## Integration

- The Honda startup policy snapshots `PbmLongMode=4` into `PBM_ZOOMPILOT`. Both car and planner processes use the same eligibility check. The supported CR-V must already have openpilot longitudinal control and a non-PCM setpoint. Changing the preference during a drive cannot replace the running planner.
- `longitudinal_planner.py` uses the upstream update and publish methods. Its only source change is the import path for `planner_ext.py`. The latter carries Zoompilot's planner hooks for the CR-V. The shared SSA controller receives the independent `PbmZoompilotSetSpeedAssist` key. The CR-V passes its own 8–16 m/s approach breakpoints to the shared formula. Zoompilot keeps its upstream stop-hold ordering. See the [calibration and replay notes](../../docs/HONDA_LONGITUDINAL.md#zoompilot-planner).
- The common lead MPC accepts Zoompilot's optional following time and per-lead stop offsets. Without those inputs it keeps the personality and zero offsets. The upstream tables do not grant Honda any closer stopping distance. Roll-in remains telemetry only.
- The card process uses the non-PCM hooks in `cruise.py` and Zoompilot's cruise arbiter. The planner reads the resulting Speed Limit Assist session at `carStateSP.zoompilot.cruiseSession`. PBM appends this field at ordinal 3 because ordinals 1 and 2 already carry radar data. Use PBM's schema for PBM logs. The longitudinal plan's Zoompilot fields retain their upstream ordinals.
- PBM supplies the vehicle interface, model, radar fusion, driver overrides and actuators. The port does not activate a stock ACC button sender or import Mazda vehicle code. No steering firmware or safety configuration changes are required.

## Checks

After building the native dependencies and parameter registry, run the following from the repository root.

```sh
python -m pytest openpilot/nrdr/tests/test_zoompilot.py openpilot/nrdr/tests/test_staging_set_speed.py
```

Regression cases cover controller selection, approach pace, switch handoff, the order of launch and hold, override transitions, the curve budget, map target confirmation, loss of GPS and cruise-button confirmations. Compare the same input messages and saved settings when checking against upstream. These are offline checks. They do not validate CR-V response or stopping distance on the road.
