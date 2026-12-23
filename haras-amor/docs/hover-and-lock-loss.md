# Hover thrust and camera lock loss on Haras Amor

**Keep the installed service on the secured stand.** The service can request 100% collective with a centred lock and settle to 20% after loss. It has no height controller. The flight setting is separate. The options below are a design review and an offline diagnostic. No flight mode, motor setting or boot configuration has been changed by this review.

## What the recordings establish

The 12 local ULogs reviewed on 23 December 2026 contain armed Acro, Stabilized and Offboard segments. None contains a valid hover estimate. The only recorded estimator sample, in `log_63.ulg`, is flagged invalid. These recordings do not cover the pilot's reported Position-mode hover. The two groups of logs have different controller identifiers, so do not combine their measurements.

| December run | Valid horizontal position | Valid height | PX4 reports with invalid global position |
|---|---:|---:|---:|
| run_56.ulg | 82 / 251 | 251 / 251 | 31 / 48 |
| run_62.ulg | 54 / 359 | 359 / 359 | 57 / 67 |
| run_79.ulg | 0 / 229 | 229 / 229 | 44 / 44 |

These are historical validity flags from different topics and rates. A valid height flag alone cannot establish that the craft held height or that the reading was accurate. A satellite fix alone cannot establish that the estimator accepted it. The files do not diagnose the cause of the intermittent position data.

The [saved parameters](../px4/new-drone.params) and latest run have `MPC_THR_HOVER=0.5` and `MPC_USE_HTE=1`. [PX4 uses the first as the initial estimate and enables the estimator with the second](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#MPC_THR_HOVER). Neither reading establishes this aircraft's hover percentage. The Pi's [existing flight controller](../ch8_takeover.py) seeds its own height loop from the handover thrust. Its handover checks require an airborne aircraft and an earlier Stabilized or Altitude mode. It does not handle takeoff or a Position-mode handover.

## Ways to determine hover thrust

| Evidence | What it gives | Limitation |
|---|---|---|
| An existing, unrestrained hover on this build | The [valid PX4 hover estimate](https://github.com/PX4/PX4-Autopilot/blob/v1.15.4/msg/HoverThrustEstimate.msg) during a steady interval. Best evidence if the aircraft and payload match. | Battery condition, payload and flight conditions matter. A recorded value is specific to that interval. |
| Logged thrust commands during the same hover | A cross-check or an approximate historical demand when the estimator topic is missing. | A [normalized thrust command](https://github.com/PX4/PX4-Autopilot/blob/v1.15.4/msg/VehicleThrustSetpoint.msg) is different from measured force and individual motor speed. Commands alone do not establish hover. |
| A scale plus measured propulsion data | For a stationary level hover, total upward force balances [weight](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/thrust-to-weight-ratio/), about 9.81 N per kilogram including battery and payload. A calibrated force curve relates that force to command. | Mass alone cannot give the percentage. Published curves must match motors, propellers, ESCs and supply voltage. |
| Calibrated bench force measurement | A load cell or professionally instrumented thrust stand can measure force versus command independently of the camera. [PX4 describes thrust curve measurements](https://docs.px4.io/v1.15/en/config_mc/pid_tuning_guide_multicopter#thrust-curve). | The current tilt jig records angles. It cannot infer free hover from the absence of vertical motion. |
| Simulation | [PX4 software-in-the-loop](https://docs.px4.io/v1.15/en/simulation/) can exercise mode changes and loss handling before hardware trials. | Its simulated force and mass cannot calibrate this frame. |

The hardware list names Avenger 2507 V2 motors. [BrotherHobby lists several KV variants](https://www.brotherhobbystore.com/avenger-2507-v2-motor-p0082-p0082.html). That model name alone cannot identify the installed propulsion curve.

### Read a saved ULog offline

Use the existing recording from the successful Position-mode hover if available. PX4 can store [ULogs on the flight controller's SD card](https://docs.px4.io/v1.15/en/dev_log/logging). [QGroundControl's Analyze → Log Download](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/analyze_view/log_download.html) is another way to retrieve a saved recording. Keep the original file. There is no need for a new flight to read existing data.

From `haras-amor`, pass one file or one or more directories to the [read-only checker](../check_hover.py).

```sh
venv/bin/python -B check_hover.py logs ~/drone-setup/logs
```

The checker never opens a vehicle connection. It reports each log separately. Confirm the run was actually unrestrained, since land detection cannot identify a restraint. An excluded interval means there is insufficient evidence for this review.

The screening choices are conservative analysis filters. They do not change any PX4 setting.

- Require at least three continuous seconds in an armed Position, Position Slow, Hold or Altitude segment without a failsafe, ground contact, freefall or ground effect flags.
- Require valid horizontal and vertical position and velocity, horizontal speed at most 0.5 m/s, absolute vertical speed at most 0.2 m/s and tilt at most 5°. Check additional estimator warnings when logged.
- Split at a mode change, a failed check or a gap larger than the topic's allowed sampling interval. Evaluate each source using its own timestamps.
- Report medians and 10th–90th percentiles separately for valid estimator readings and each available command stream. The spread describes the samples. It is not a confidence score or a throttle recommendation.

## Options for a future flight design

| Option | What it can do | What must be verified |
|---|---|---|
| **Independent camera tracking while PX4 holds position** | The lowest-risk way to keep an object in view is to move the framing with a gimbal or a software crop and leave altitude and position to PX4. | A digital crop has limited travel and cannot see beyond the sensor. The installed upward camera is fixed. |
| **Pilot-authorized [Takeoff](https://docs.px4.io/v1.15/en/flight_modes_mc/takeoff)** | PX4 controls ascent to a defined height. Keep authorization separate from the camera and CH8 lock. | PX4 requires a valid local position estimate. The present boot service does not provide this sequence. |
| **[Hold mode](https://docs.px4.io/v1.15/en/flight_modes_mc/hold)** | PX4 brakes and hovers independently of the object. | Requires a valid global 3D position. Check the minimum loiter altitude, which can cause a climb. Confirm the actual mode report before claiming a hold. |
| **Pilot [Position mode](https://docs.px4.io/v1.15/en/flight_modes_mc/position)** | With centred controls, PX4 brakes and holds location and height. | Requires an acceptable position estimate and manual input. The saved mode slots 1 and 4 are Stabilized. Verify the actual radio mapping independently. |
| **Pilot [Altitude mode](https://docs.px4.io/v1.15/en/flight_modes_mc/altitude)** | With centred controls and usable height data, PX4 levels and maintains altitude. | Horizontal drift remains possible. [Stabilized](https://docs.px4.io/v1.15/en/flight_modes_mc/manual_stabilized) alone leaves height to the pilot. |
| **Improve the position source** | Options include reliable GNSS, [downward optical flow with a rangefinder](https://docs.px4.io/v1.15/en/sensor/optical_flow) or [external vision and motion capture](https://docs.px4.io/v1.15/en/ros/external_position_estimation). | Verify the estimator actually accepts the data and meets the selected mode's requirements. An upward object tracker cannot replace ground-relative velocity sensing. |

### Separate faults to test in simulation

[Open the offline walkthrough](recovery-scenarios.html) to step through six examples. It uses a snapshot of run 79 and five illustrative scenarios. It has no connection to the aircraft and does not simulate flight dynamics.

- **Camera loss with a healthy Pi link.** Stop object-driven corrections. Keep the flight controller responsible for altitude. Require confirmation of the selected recovery mode. A reappearing object should require a new pilot decision before following resumes.
- **Mode request denied or position estimate invalid.** Show that hold is unavailable. Preserve pilot override and PX4's configured safety handling. Test loss of altitude data separately.
- **Offboard stream stops.** PX4's [Offboard failsafe](https://docs.px4.io/v1.15/en/flight_modes/offboard) monitors the external command stream. The stream can remain healthy when a camera loses its object. The saved timeout and action cannot substitute for camera-loss handling.
- **Camera lock is accurate but the object is close.** The current 3° threshold measures alignment. The upward camera does not measure distance or clearance. Camera confidence should never trigger launch, an automatic climb or full thrust.

The existing stand can demonstrate levelling and withdrawal of extra collective. It cannot validate any airborne recovery mode.
