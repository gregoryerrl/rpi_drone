import unittest

import cv2
import numpy as np

from follow_camera.object_lock import Network, ObjectLock

STEP = 1 / 60


class InStep:
    """Runs the network in step with the test; each result arrives 25 ms later, as on the Pi."""
    network = None

    def __init__(self):
        InStep.network = InStep.network or Network()
        self.waiting, self.now = None, 0.0

    def submit(self, job, done):
        if self.waiting:
            return False
        self.waiting = (self.now + 0.025, done, job(self.network))
        return True

    def tick(self, now):
        self.now = now
        if self.waiting and self.waiting[0] <= now:
            (_, done, result), self.waiting = self.waiting, None
            done(result)


def star(turn=0.0, scale=1.0):
    """A plain white four-pointed star, like the test object, and its mask."""
    angles = np.radians(turn) + np.arange(8) * np.pi / 4
    radii = np.where(np.arange(8) % 2, 16, 44) * scale
    return np.stack([np.cos(angles) * radii, np.sin(angles) * radii], 1)


def picture(x, y, turn=0.0, scale=1.0, shown=True, background=np.random.default_rng(3).integers(0, 60, (12, 20, 3), np.uint8)):
    image = cv2.resize(background, (640, 360), interpolation=cv2.INTER_CUBIC)
    cv2.line(image, (150, 0), (120, 360), (110, 110, 110), 3)
    cv2.circle(image, (520, 60), 30, (255, 255, 255), -1)  # a lamp
    if shown:
        cv2.fillPoly(image, [np.rint((star(turn, scale) + (x, y)) * 16).astype(np.int32)], (205, 215, 220), cv2.LINE_AA, 4)
        cv2.circle(image, (round(x), round(y)), round(9 * scale), (120, 130, 140), 2, cv2.LINE_AA)
    return image


class ObjectLockTests(unittest.TestCase):
    def setUp(self):
        self.checker, self.time = InStep(), 10.0
        self.lock = ObjectLock(self.checker)
        self.assertTrue(self.lock.start(picture(320, 180), np.zeros(2), np.array([320.0, 180.0]), 64, self.time))
        self.play([(320, 180)] * 25)
        self.assertEqual(self.lock.state, "Following")

    def play(self, places, origin=(0, 0), **look):
        """Show the object at each place in turn; returns the distance of the lock from it each time."""
        errors = []
        for k, (x, y) in enumerate(places):
            self.time += STEP
            self.checker.tick(self.time)
            now = {name: value(k) if callable(value) else value for name, value in look.items()}
            self.lock.update(picture(x, y, **now), np.array(origin, float), np.array([320.0, 180.0]), self.time)
            errors.append(float(np.hypot(*(self.lock.point - origin - (x, y)))))
        return errors

    def test_it_follows_a_fast_object(self):
        t = np.arange(120) * STEP
        errors = self.play([(320 + 200 * np.sin(4.5 * s), 180 + 60 * np.sin(3 * s)) for s in t])  # up to 900 px/s
        self.assertEqual(self.lock.state, "Following")
        self.assertLess(np.median(errors), 12)
        self.assertLess(max(errors), 40)

    def test_turning_and_growing_does_not_slide_the_lock_off(self):
        errors = self.play([(320, 180)] * 150, turn=lambda k: k * 1.0, scale=lambda k: 1 + 0.4 * k / 150)
        self.assertEqual(self.lock.state, "Following")
        self.assertLess(max(errors), 20)

    def test_an_object_out_of_the_picture_is_not_reported_and_is_found_again(self):
        self.play([(320 - 14 * k, 180) for k in range(30)])  # out over the left edge
        states = set()
        for _ in range(50):
            self.play([(-200, 180)], shown=False)
            states.add(self.lock.state)
        self.assertEqual(self.lock.state, "Lost")
        self.assertIn("Holding", states)
        errors = self.play([(200, 240)] * 40)
        self.assertEqual(self.lock.state, "Following")
        self.assertLess(errors[-1], 20)

    def test_a_blank_box_is_refused(self):
        blank = np.full((360, 640, 3), 90, np.uint8)
        self.assertFalse(ObjectLock(self.checker).start(blank, np.zeros(2), np.array([320.0, 180.0]), 64, 1.0))

    def test_a_failing_network_counts_as_no_agreement(self):
        def broken(job, done):
            done(RuntimeError("no network"))
            return True
        self.checker.submit = broken
        self.play([(320, 180)] * 60)
        self.assertEqual(self.lock.state, "Lost")
        self.assertIn("no network", self.lock.message)


if __name__ == "__main__":
    unittest.main()
