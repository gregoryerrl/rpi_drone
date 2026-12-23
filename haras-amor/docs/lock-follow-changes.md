# Haras Amor: lock-follow and supporting changes

Branch `pi-lock-follow`, compared with `main`. Paths are relative to `haras-amor/`.

## What works

- **CH8 lock-follow on the jig.** CH8 middle locks the object in the camera's centre box. CH8 high hands
  the motors to the Pi in PX4 Offboard mode. The Pi then tilts the drone (roll and pitch) to keep the
  object centred. CH8 low gives control back.
- **Boot service.** The Pi starts the lock-follow and the camera preview at power-up, with no login or
  SSH needed.
- **PX4 motor layout and tuning.** These were corrected so PX4's roll, pitch and yaw act in the right
  direction without oscillating.

## Lock-follow (core)

| File | Role |
|---|---|
| `ch8_takeover.py` | Sends roll, pitch and collective thrust to PX4 at 50 Hz in Offboard mode. The stand service requests 50% while steering and ramps to 100% within 3° of centre on a confirmed lock. Without a lock it settles to 20% at level. PX4 controls each motor. Flight mode uses height hold. |
| `follow_camera/camera.py` | Camera at 60 fps with −2 EV compensation and a 2 ms initial exposure. The shutter adapts to sky and shade from 30 µs (subject to the sensor minimum) to 16 ms. At 2× it crops the centre 640 × 360 pixels from 1280 × 720 and scales the 1× mount calibration for tracking, steering and the centring check. It looks up attitude at mid-exposure. |
| `follow_camera/object_lock.py` | The tracker: optical flow on every frame, checked by a small neural network (`follow_camera/models/`, Apache 2.0) that pulls the lock back if it slips and finds a lost object again. |
| `follow_camera/index.html` | Camera preview on port 8004. The video badge distinguishes tracker zoom from browser-only magnification. |
| `ch8-takeover.service` | Runs `ch8_takeover.py --max-tilt 30 --max-thrust 50 --centre-thrust 100 --zoom 2` at boot. The stand must restrain the aircraft at full thrust. |

## Calibration and diagnostics

After one second of continuous stand control, the service logs a `Stand first second` line.
Timing starts at the first setpoint after the Pi confirms CH8 high. The Offboard delay measures
when the Pi received a fresh mode report. PX4 may have switched earlier. The roll and pitch
figures are the largest absolute differences between each command including boost and the
latest measured attitude during that second. The camera's object offset is a separate measure.

To read the latest handovers since boot, run `journalctl --user -u ch8-takeover.service -b -g 'Stand first second'`.

| File | Role |
|---|---|
| `calibrate_camera.py` | Measures the camera mount on the jig: how the picture shifts as the drone tilts. |
| `check_layout.py` | Spins PX4's motor pairs to check its motor layout. It found front/back mirrored. |
| `check_vibration.py` | Counts gyro vibration peaks in a PX4 log. |
| `px4_log.py` | Downloads PX4 logs. Reports how closely and how late the drone followed the Pi's lean. |
| `px4_params.py` | Saves, compares and restores all PX4 parameters. |

## Flight controller (PX4 1.15.4)

Full parameter set: `px4/haras-amor.params`. Settings changed on purpose:

| Parameter | Value | Why |
|---|---|---|
| `RC_MAP_OFFB_SW` | 8 | CH8 is PX4's Offboard switch. |
| `COM_FLTMODE1` | 8 | CH6 low selects Stabilized. |
| `CA_ROTOR0-3_PX` / `_PY` | −1/+1/−1/+1 and −1/+1/+1/−1 | The motor layout was mirrored: left/right was fixed first, then front/back. It is now a standard quad X. |
| `MC_YAWRATE_K` | 0.6 | Stopped a 34 Hz yaw buzz that saturated the motors. |
| `MC_ROLLRATE_K`, `MC_PITCHRATE_K` | 0.8 | At 0.6 the drone reached only 42% of the Pi's roll and 25% of its pitch. At 1.0 roll and pitch oscillated at 19 Hz. |
| `COM_DISARM_LAND` | −1 | PX4 no longer disarms by itself a few seconds after CH8 low. Disarm with CH5. |

Restore points: `checkpoints/checkpoint-1/` (with instructions), and `checkpoints/log-357/` as the
vibration baseline.

## Supporting changes

| File | Role |
|---|---|
| `ch8_bench.py` | Bench CH8 test: no 20 s cutoff, radio data at 20 Hz. |
| `README.md` | Usage, and the PX4 settings with reasons. |
| `requirements.txt`, `.gitignore` | `pyulog` for log analysis; downloaded logs kept out of git. |
| `test_*.py` | Tests for the takeover, camera, calibration, layout and vibration checks, the parameter tool and the bench test. |

Outside the repository, on the Pi:

- `~/.config/autostart/drone-website.desktop` and `~/.local/bin/open-drone-website` open the preview
  full screen at boot.
- `~/.config/rpi_drone/haras-amor/camera-mount.json` holds the camera calibration.

## Problems found and fixed

1. **Roll and pitch reversed.** PX4's motor layout was mirrored. `check_layout.py` and PX4 logs showed
   that commanded torque turned the drone the wrong way.
2. **Yaw buzz at 34 Hz.** The yaw gain was too high and used most of the motor range.
3. **Slow, short leaning.** Roll and pitch gains were too low, and the jig resists leaning. Fixed with
   higher gains, a stand thrust that rises with the lean, and the lean boost.
4. **Lock lost on fast moves.** Fixed with a short exposure, faster tracker prediction, and a
   whole-picture search after a loss.
5. **Hardware.** A loose FC USB cable and a loose camera ribbon each caused dropouts. The camera is
   only detected while the Pi starts up.
