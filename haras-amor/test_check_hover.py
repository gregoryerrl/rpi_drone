import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from check_hover import hover_windows, main, observations


def fixture():
    """Five seconds of synthetic, level Position mode at different sensor rates."""
    def topic(period_ms, **values):
        t = np.arange(0, 5001, period_ms) * 1000 + 11_000_000
        return dict(timestamp=t, **{key: np.full(len(t), value) for key, value in values.items()})

    return {
        "vehicle_status": topic(500, arming_state=2, nav_state=2, failsafe=0),
        "failsafe_flags": topic(500, local_position_invalid=0, local_altitude_invalid=0,
                                local_velocity_invalid=0, attitude_invalid=0, global_position_invalid=0),
        "vehicle_land_detected": topic(1000, landed=0, ground_contact=0, maybe_landed=0,
                                       freefall=0, in_ground_effect=0),
        "vehicle_local_position": topic(100, xy_valid=1, z_valid=1, v_xy_valid=1, v_z_valid=1,
                                        vx=0.1, vy=0.0, vz=0.0),
        "vehicle_attitude": topic(20, **{"q[0]": 1.0, "q[1]": 0.0, "q[2]": 0.0, "q[3]": 0.0}),
        "hover_thrust_estimate": topic(100, hover_thrust=0.34, valid=1),
        "vehicle_thrust_setpoint": topic(20, **{"xyz[2]": -0.36}),
        "vehicle_attitude_setpoint": topic(20, **{"thrust_body[2]": -0.37}),
    }


class HoverCheckTests(unittest.TestCase):
    def test_separate_estimates_and_commands(self):
        data = fixture()
        windows, reason = hover_windows(data)
        self.assertFalse(reason)
        self.assertEqual(windows, [(11.0, 16.0, 2)])
        data["hover_thrust_estimate"]["hover_thrust"][5] = 0.77
        rows = list(observations(data, windows))
        self.assertEqual([row[4] for row in rows], [0.34, 0.36, 0.37])
        self.assertEqual(rows[0][:2], ("PX4 hover estimate", "Position"))

    def test_rejects_bench_manual_disarmed_failsafe_and_mode_change(self):
        for key, value in (("nav_state", 14), ("nav_state", 15), ("nav_state", 10),
                           ("arming_state", 1), ("failsafe", 1)):
            data = fixture()
            data["vehicle_status"][key][:] = value
            self.assertFalse(hover_windows(data)[0])
        data = fixture()
        data["vehicle_status"]["nav_state"][5:] = 4  # neither side lasts 3 seconds
        self.assertFalse(hover_windows(data)[0])

    def test_rejects_land_flags_invalid_position_and_motion(self):
        for key in ("ground_contact", "landed", "maybe_landed", "in_ground_effect", "freefall"):
            data = fixture()
            data["vehicle_land_detected"][key][2] = 1
            self.assertFalse(hover_windows(data)[0], key)
        for key, value in (("xy_valid", 0), ("v_xy_valid", 0), ("z_valid", 0), ("v_z_valid", 0),
                           ("vx", 0.7), ("vy", np.nan), ("vz", -0.4)):
            data = fixture()
            data["vehicle_local_position"][key][25] = value
            self.assertFalse(hover_windows(data)[0], key)

    def test_excludes_tilt_but_allows_yaw(self):
        data = fixture()
        q = data["vehicle_attitude"]
        q["q[0]"][:] = np.cos(0.3)
        q["q[3]"][:] = np.sin(0.3)
        self.assertTrue(hover_windows(data)[0])
        q["q[3]"][:], q["q[2]"][:] = 0.0, np.sin(0.3)
        self.assertFalse(hover_windows(data)[0])

    def test_position_warning_splits_an_otherwise_steady_window(self):
        data = fixture()
        data["failsafe_flags"]["local_position_invalid"][5] = 1
        self.assertFalse(hover_windows(data)[0])

    def test_cannot_bridge_an_interruption_or_extrapolate_a_short_reading(self):
        data = fixture()
        pos = data["vehicle_local_position"]
        data["vehicle_local_position"] = {k: np.delete(v, [24, 25, 26]) for k, v in pos.items()}
        self.assertFalse(hover_windows(data)[0])
        data = fixture()
        windows, _ = hover_windows(data)
        data["hover_thrust_estimate"]["valid"][25] = 0
        data["vehicle_thrust_setpoint"]["xyz[2]"][:] = np.nan
        data["vehicle_attitude_setpoint"]["thrust_body[2]"][:] = 0.4
        self.assertEqual(list(observations(data, windows)), [])

    def test_no_fake_estimate_from_commands_or_missing_topics(self):
        data = fixture()
        windows, _ = hover_windows(data)
        del data["hover_thrust_estimate"]
        del data["vehicle_thrust_setpoint"]
        command, = observations(data, windows)
        self.assertEqual(command[0], "attitude thrust command")
        self.assertAlmostEqual(command[4], 0.37)

    def test_bad_log_does_not_skip_other_files(self):
        with TemporaryDirectory() as tmp:
            paths = [Path(tmp) / name for name in ("a.ulg", "b.ULG")]
            for path in paths:
                path.touch()
            with patch("check_hover.report", side_effect=[ValueError("broken"), None]) as report, \
                    patch("sys.stdout", new=io.StringIO()), patch("sys.stderr", new=io.StringIO()) as errors:
                self.assertEqual(main([tmp]), 1)
                self.assertEqual(report.call_count, 2)
                self.assertIn("broken", errors.getvalue())


if __name__ == "__main__":
    unittest.main()
