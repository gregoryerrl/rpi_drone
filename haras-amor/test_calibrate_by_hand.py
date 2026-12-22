import unittest

import cv2
import numpy as np

from calibrate_by_hand import check_mount, fit_mount

NOSE_TOP = np.array([[440.0, 0.0], [0.0, -440.0]])
NOSE_BOTTOM = -NOSE_TOP
NOSE_RIGHT = np.array([[0.0, 440.0], [440.0, 0.0]])


def filmed(mount, seconds=16):
    """Frames and attitudes for slow hand tilts of a drone with this camera mount."""
    scene = cv2.GaussianBlur(np.random.default_rng(1).random((1100, 1500)).astype(np.float32) * 255, (0, 0), 3)
    frames, attitudes = [], []
    for k in range(seconds * 20):
        t = k / 20
        tilt = np.array([0.3 * np.sin(t * 0.9), 0.28 * np.sin(t * 0.7 + 1)])
        x, y = mount @ tilt
        attitudes.append((t, *tilt))
        frames.append((t, cv2.warpAffine(scene, np.float32([[1, 0, x - 430], [0, 1, y - 370]]), (640, 360))))
    return frames, attitudes


class HandCalibrationTests(unittest.TestCase):
    def test_recovers_the_mount_whichever_way_the_camera_is_turned(self):
        for mount in (NOSE_TOP, NOSE_BOTTOM, NOSE_RIGHT):
            np.testing.assert_allclose(check_mount(*fit_mount(*filmed(mount))), mount, atol=12)

    def test_refuses_results_that_cannot_be_an_upward_camera(self):
        enough = (200.0, 200.0)
        with self.assertRaisesRegex(ValueError, "looked down"):
            check_mount(np.diag([440.0, 440.0]), 0.99, enough)
        with self.assertRaisesRegex(ValueError, "deg in pitch"):
            check_mount(NOSE_TOP, 0.99, (200.0, 10.0))
        with self.assertRaisesRegex(ValueError, "explains only"):
            check_mount(NOSE_TOP, 0.4, enough)
        with self.assertRaisesRegex(ValueError, "disagree"):
            check_mount(np.array([[440.0, 0.0], [0.0, -200.0]]), 0.99, enough)

    def test_refuses_a_drone_that_was_not_moved(self):
        frames, attitudes = filmed(NOSE_TOP, seconds=3)
        with self.assertRaisesRegex(ValueError, "too little"):
            fit_mount([(t, frames[0][1]) for t, _ in frames], [(t, 0.0, 0.0) for t, _, _ in attitudes])


if __name__ == "__main__":
    unittest.main()
