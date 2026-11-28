import unittest

import numpy as np

from check_vibration import armed_samples, axis_peaks


class VibrationTests(unittest.TestCase):
    def test_gyro_samples_follow_the_preceding_status_through_disarm_and_rearm(self):
        status = {"timestamp": np.array([10, 20, 30, 40]), "arming_state": np.array([1, 2, 1, 2])}
        stamps = np.array([5, 10, 19, 20, 29, 30, 41])
        np.testing.assert_array_equal(armed_samples(stamps, status),
                                      [False, False, False, True, True, False, True])

    def test_multiple_peaks_count_once_and_missing_peaks_are_visible(self):
        data = {"peak_frequencies_x[0]": np.array([39, 30, np.nan, np.inf, 90]),
                "peak_frequencies_x[1]": np.array([38, 40, 0, 0, 45])}
        armed = np.array([False, True, True, True, True])
        self.assertEqual(axis_peaks(data, armed, "x", 30, 40), (1, 2, (30, 40)))
        self.assertEqual(axis_peaks(data, armed, "x", 55, 60), (0, 2, None))


if __name__ == "__main__":
    unittest.main()
