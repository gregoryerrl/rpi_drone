"""Exercise the disarmed camera display without a camera, radio, or motor connection."""
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from follow_camera.camera import BOX, CENTER, DEFAULT_MOUNT, FollowCamera, app
from rc_camera.research import MAX_GAP


def scene(*rects):
    image = np.full((360, 640, 3), 65, np.uint8)
    for x, y, w, h in rects:
        image[y:y + h, x:x + w] = (55, 205, 235)
    return image


LOW, MIDDLE, HIGH = 1000, 1500, 2000
SMALL = (291, 151, 7, 7)
STAND = dict(armed=False, setting="stand", control=None)


class BoxPreviewTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        mocked = patch("follow_camera.camera.time.monotonic", side_effect=lambda: self.now)
        mocked.start()
        self.addCleanup(mocked.stop)
        self.cam = FollowCamera(mount=DEFAULT_MOUNT, zoom=2, say=lambda _: None)
        self.cam.vehicle(STAND)
        self.step(LOW)

    def step(self, pulse, image=None, frames=1):
        image = scene(SMALL) if image is None else image
        self.cam.radio(pulse)
        for _ in range(frames):
            previous = self.now
            self.now += 1 / 30
            self.cam.attitude(0, 0, self.now)
            self.cam.process(image, self.now, previous)
        return self.cam.state()

    def lock(self, image=None):
        self.step(LOW)
        state = self.step(MIDDLE, image, 12)
        self.assertEqual(state["mode"], "Locked", state)
        self.assertTrue(state["preview_only"])
        return state["preview_rect"]

    def assert_no_guidance(self):
        self.assertIsNone(self.cam.steering(confirmed=True))
        self.assertIsNone(self.cam.steering())
        self.assertIsNone(self.cam.target())
        self.assertIsNone(self.cam.motion())
        self.assertIsNone(self.cam.offset())
        self.assertIsNone(self.cam.lock_error(0, 0))
        self.assertIsNone(self.cam.state()["point"])
        self.assertIsNone(self.cam.state()["offset"])

    def test_center_corners_and_partial_overlap(self):
        for rect in ((315, 175, 10, 10), SMALL, (340, 198, 9, 9),
                     (351, 161, 16, 12), (278, 139, 11, 10), (301, 211, 6, 9)):
            with self.subTest(rect=rect):
                self.assertEqual(self.lock(scene(rect)), rect)
                self.assert_no_guidance()

    def test_empty_noise_line_outside_and_ambiguous_box_wait(self):
        line = scene()
        cv2.line(line, (298, 0), (308, 359), (255, 255, 255), 6)
        noise = np.random.default_rng(2).integers(60, 75, line.shape, dtype=np.uint8)
        for image in (scene(), line, noise, scene((318, 178, 2, 2)),
                      scene((352, 169, 24, 16)), scene(SMALL, (333, 189, 12, 12))):
            state = self.step(MIDDLE, image, 13)
            self.assertEqual(state["mode"], "Locking")
            self.assertIsNone(state["preview_rect"])
        self.assertIn("Several", state["message"])
        # No need to cycle the switch when a single object eventually enters.
        self.assertEqual(self.step(MIDDLE, frames=12)["mode"], "Locked")

    def test_high_keeps_the_original_outline_when_another_object_enters(self):
        self.assertEqual(self.lock(), SMALL)
        for i in range(1, 9):
            moved = (291 - i * 4, 151 + i, 7, 7)
            state = self.step(HIGH, scene(moved, (331, 177, 14, 14)))
            self.assertEqual(state["mode"], "Following")
            self.assertEqual(state["preview_rect"], moved)
            self.assert_no_guidance()
        self.assertEqual(self.step(HIGH, scene())["mode"], "Lost")
        self.assertEqual(self.step(HIGH, frames=12)["mode"], "Lost")
        self.assertIsNone(self.cam.state()["preview_rect"])
        self.assertEqual(self.step(LOW)["mode"], "Unlocked")

    def test_high_cannot_acquire_or_finish_a_pending_lock(self):
        self.assertEqual(self.step(HIGH, frames=12)["mode"], "Unlocked")
        self.step(LOW)
        self.assertEqual(self.step(MIDDLE, frames=3)["mode"], "Locking")
        self.assertEqual(self.step(HIGH, frames=12)["mode"], "Unlocked")
        self.assert_no_guidance()

    def test_preview_clears_on_arming_or_loss_of_telemetry(self):
        for status in (dict(STAND, armed=True), None, dict(STAND, setting="flight")):
            self.cam.vehicle(STAND)
            self.lock()
            self.step(HIGH)
            self.cam.vehicle(status)
            self.assertIsNone(self.cam.jpeg())
            state = self.step(HIGH, frames=14)
            self.assertEqual(state["mode"], "Unlocked")
            self.assertNotIn("preview_rect", state)
            self.assert_no_guidance()

    def test_in_flight_preview_frame_is_discarded_if_arm_state_changes(self):
        self.lock()
        preview = self.cam.preview
        original = preview.frame

        def transition(*args):
            result = original(*args)
            self.cam.vehicle(dict(STAND, armed=True))
            return result

        with patch.object(preview, "frame", side_effect=transition):
            self.step(HIGH)
        self.assertIsNone(self.cam.jpeg())
        self.assert_no_guidance()

    def test_camera_or_radio_gap_invalidates_the_selection(self):
        self.lock()
        self.cam.radio(None)
        self.assertEqual(self.step(HIGH)["mode"], "Unlocked")
        self.lock()
        self.now += MAX_GAP + 0.01
        self.assertEqual(self.cam.state()["mode"], "Lost")
        self.assertIsNone(self.cam.state()["preview_rect"])
        self.assertEqual(self.step(HIGH)["mode"], "Unlocked")
        self.assert_no_guidance()

    def test_website_marks_preview_and_draws_small_outline(self):
        self.lock()
        client = app(self.cam).test_client()
        page = client.get("/")
        self.addCleanup(page.close)
        self.assertIn(b"Visual only", page.data)
        self.assertEqual(client.get("/api/state").get_json()["preview_rect"], list(SMALL))
        frame = client.get("/frame.jpg")
        state = json.loads(frame.headers["X-Camera"])
        self.assertTrue(state["preview_only"])
        image = cv2.imdecode(np.frombuffer(frame.data, np.uint8), 1)
        x, y, w, h = SMALL
        self.assertGreater(int(image[y + h // 2, x + w + 1, 1]), 170)
        self.assertLess(int(image[int(CENTER[1]), int(CENTER[0]), 1]), 100)
        self.assertEqual(state["box"], BOX)
