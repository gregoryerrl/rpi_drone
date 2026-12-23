"""Tracks the locked object: optical flow on every frame, checked by a small neural tracker.

Flow (a few ms) measures precisely how the object moved since the previous frame, but by itself it can
slip onto the background. The network (VitTrack, about 20 ms) knows what the locked object looks like
from any size or angle; it runs in a background thread on every NET_EVERY-th frame and pulls the
position back. Without its agreement the lock is uncertain, and it then searches the whole picture.
Positions are in the caller's scene-fixed pixels: the picture position plus the picture's origin.
"""
from collections import deque
from pathlib import Path
from threading import Condition, Thread

import cv2
import numpy as np

# OpenCV model zoo, Apache 2.0: github.com/opencv/opencv_zoo/tree/main/models/object_tracking_vittrack
MODEL = Path(__file__).resolve().parent / "models" / "object_tracking_vittrack_2023sep.onnx"
OBJECT = 1.25               # side of the object given to the network, relative to the centre box
SIZE_RANGE = (0.6, 1.7)     # how far the object may shrink or grow, relative to the start
NET_EVERY = 3               # frames between network checks: 20 a second, which keeps the Pi cooler...
FAST = 500.0                # px/s: ...but as often as it can above this speed, or while the lock is uncertain
ACQUIRE_S = 0.30            # the object must hold still in the box this long to lock
AGREE, FIND = 0.24, 0.48    # network score that confirms the object near its place; and that finds it again,
                            # twice in a row at the same place
GLARE = 0.4                 # a lamp: this much more of its middle is pure white than of the locked object
COAST_S = 0.10              # s the object may be reported from its speed alone
HOLD_S, LOSS_S = 0.20, 0.60  # s without agreement until the lock is uncertain, and until it is lost
GIVE_UP_S = 10.0            # s the whole picture is searched for a lost object
CORRECTION = 0.35           # share of the network's small disagreements applied at once
MAX_SPEED = 2500.0          # px/s
MAX_JERK = 700.0            # px/s between two frames: a larger change of speed is the flow slipping off the object
SIZE_SCORE = 0.42           # network score from which its size estimate is used
FLOW = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 15, 0.03))
MEAN, STD = np.float32([0.485, 0.456, 0.406]), np.float32([0.229, 0.224, 0.225])
WINDOW = np.outer(np.hanning(18)[1:-1], np.hanning(18)[1:-1]).astype(np.float32)


def crop(image, centre, side):
    """A square of the picture around a point, black outside the picture."""
    side = int(round(side))
    x, y = (int(round(c - side / 2)) for c in centre)
    h, w = image.shape[:2]
    out = np.zeros((side, side, 3), np.uint8)
    x0, y0, x1, y1 = max(0, x), max(0, y), min(w, x + side), min(h, y + side)
    if x1 > x0 and y1 > y0:
        out[y0 - y:y1 - y, x0 - x:x1 - x] = image[y0:y1, x0:x1]
    return out, np.array([x, y], float)


class Network:
    """The VitTrack network with a bounded search area."""

    def __init__(self):
        self.net = cv2.dnn.readNet(str(MODEL))

    @staticmethod
    def blob(image, size):
        image = cv2.cvtColor(cv2.resize(image, (size, size)), cv2.COLOR_BGR2RGB)
        return ((image.astype(np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1)[None]

    def learn(self, image, centre, side):
        self.net.setInput(self.blob(crop(image, centre, 2 * side)[0], 128), "template")

    def find(self, image, centre, side, near=True):
        """(score, position, object side) of the best match within 2 sides of centre."""
        view, corner = crop(image, centre, 4 * side)
        self.net.setInput(self.blob(view, 256), "search")
        score, size, shift = self.net.forward(["output1", "output2", "output3"])
        score = score.reshape(16, 16)
        ranked = score * WINDOW if near else score
        y, x = np.unravel_index(int(ranked.argmax()), ranked.shape)
        size, shift = size.reshape(2, 16, 16)[:, y, x], shift.reshape(2, 16, 16)[:, y, x]
        scale = view.shape[0]
        return float(score[y, x]), corner + (np.array([x, y]) + shift) / 16 * scale, float(np.sqrt(max(size[0] * size[1], 1e-6))) * scale


class Checker:
    """Runs network jobs one at a time, always the newest, in a thread shared by every lock."""
    shared = None

    def __init__(self):
        cv2.setNumThreads(2)  # more threads make the network no faster, only the Pi hotter
        self.network, self.ready = Network(), Condition()
        blank = np.zeros((360, 640, 3), np.uint8)  # the first run is slow: do it before the first lock
        self.network.learn(blank, (320, 180), 80)
        self.network.find(blank, (320, 180), 80)
        self.job = None
        self.busy = False
        Thread(target=self.run, name="object-lock", daemon=True).start()

    @classmethod
    def get(cls):
        if cls.shared is None:
            cls.shared = cls()
        return cls.shared

    @classmethod
    def settle(cls, timeout=1.0):
        """Wait for a running job: leaving Python in the middle of one aborts the program."""
        if cls.shared is not None:
            with cls.shared.ready:
                cls.shared.ready.wait_for(lambda: not cls.shared.busy, timeout)

    def submit(self, job, done):
        with self.ready:
            if self.busy:
                return False
            self.busy, self.job = True, (job, done)
            self.ready.notify()
            return True

    def run(self):
        while True:
            with self.ready:
                while self.job is None:
                    self.ready.wait()
                (job, done), self.job = self.job, None
            try:
                done(job(self.network))
            except Exception as exc:  # reported as no agreement, so the lock turns uncertain
                done(exc)
            finally:
                with self.ready:
                    self.busy = False
                    self.ready.notify_all()


class ObjectLock:
    def __init__(self, checker=None):
        self.checker = checker
        self.state, self.point, self.size = "Manual", None, 64
        self.confirmed, self.progress = False, 0.0
        self.message = "Place the object in the box."

    def start(self, frame, origin, point, size, stamp):
        origin, point = np.array(origin, float), np.array(point, float)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        x, y = np.rint(point - origin).astype(int)
        r = size // 2
        patch = gray[max(0, y - r):y + r, max(0, x - r):x + r]
        if patch.size == 0 or patch.std() < 3:
            self.message = "Too little detail here. Put the object in the box."
            return False
        self.checker = self.checker or Checker.get()
        self.size, self.first_side = size, size * OBJECT
        self.side = self.first_side
        self.point, self.velocity = point, np.zeros(2)
        self.started = self.last_frame = self.agreed = stamp
        self.gray, self.origin = gray, origin
        self.points = self.features(gray, point - origin)
        self.trail = deque(maxlen=60)  # (stamp, point) of recent frames, to compare late network results
        self.trail.append((stamp, point.copy()))
        self.frames = deque([(stamp, gray, origin)], maxlen=8)  # recent pictures, to catch up from
        self.results = deque()
        self.count = self.scan = self.checks = self.waited = 0
        self.candidate = None  # (stamp, scene position) of a possible find, to be checked again
        self.first_white = self.white(gray, point - origin)
        self.sure = True   # the flow points are known to be on the object
        self.confirmed_at = None  # (stamp, scene position) of the latest agreed network result
        self.taught = False
        self.template = (frame, point - origin, self.side)
        self.state, self.confirmed, self.progress = "Acquiring", False, 0.0
        self.message = "Keep the object in the box until the lock turns green."
        return True

    def features(self, gray, centre):
        mask = np.zeros(gray.shape, np.uint8)
        x, y = np.rint(centre).astype(int)
        cv2.circle(mask, (int(x), int(y)), int(self.side * 0.36), 255, -1)
        found = cv2.goodFeaturesToTrack(gray, 40, 0.02, 4, mask=mask)
        return np.zeros((0, 2), np.float32) if found is None else found.reshape(-1, 2)

    @staticmethod
    def flow(before, after, points, shift, place):
        """Follow points from one picture to a later one, starting the search `shift` pixels away.
        Returns (how far `place`, in the first picture, moved; the points now), or None."""
        if len(points) < 5:
            return None
        ahead, ok, _ = cv2.calcOpticalFlowPyrLK(before, after, points, (points + shift).astype(np.float32),
                                                flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **FLOW)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(after, before, ahead, points.copy(),
                                                flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **FLOW)
        good = (ok.ravel() == 1) & (ok2.ravel() == 1) & (np.hypot(*(back - points).T) < 1.5)
        if good.sum() < 5:
            return None
        turn, inliers = cv2.estimateAffinePartial2D(points[good], ahead[good], ransacReprojThreshold=3.0)
        if turn is None or inliers.sum() < 5 or not 0.7 < np.hypot(turn[0, 0], turn[1, 0]) < 1.4:
            return None
        return turn @ np.append(place, 1.0) - place, ahead[good][inliers.ravel() == 1]

    def catch_up(self, stamp, place, now):
        """The network found the object at this place in an earlier frame, where the flow had lost
        it. Start again from there, and follow it through to the present frame."""
        old, gray, origin = min(self.frames, key=lambda item: abs(item[0] - stamp))
        seen, last = place + origin, self.confirmed_at
        if last is not None and 0 < stamp - last[0] < 0.2:
            self.velocity = np.clip((seen - last[1]) / (stamp - last[0]), -MAX_SPEED, MAX_SPEED)
        else:
            self.velocity = np.zeros(2)
        self.point, self.points, self.sure = seen, np.zeros((0, 2), np.float32), False
        points, slide, late = self.features(gray, place), origin - self.origin, now - old
        found = None
        if late > 0:
            found = self.flow(gray, self.gray, points, slide + self.velocity * min(late, 0.1), place)
        if found is not None and (last is None or np.hypot(*((found[0] - slide) / late - self.velocity)) < 2 * MAX_JERK):
            moved = found[0] - slide
            self.point, self.points, self.sure = seen + moved, found[1], True
            self.velocity = np.clip(moved / late, -MAX_SPEED, MAX_SPEED)
        elif late > 0:
            self.point = seen + self.velocity * min(late, 0.05)
        self.trail.clear()
        self.trail.extend([(stamp, seen.copy()), (now, self.point.copy())])

    def check(self, frame, origin, stamp):
        """Give the network this frame, unless it is still busy with an earlier one."""
        place, near, side = self.point - origin, self.state != "Lost", self.side
        if stamp - self.agreed > HOLD_S:  # uncertain: look near the last place and across the picture in turn
            h, w = frame.shape[:2]
            places = [place, *(np.array([k * w / 4, h / 2]) for k in (1, 2, 3))]
            self.scan += 1
            place, near = places[self.scan % 4], False
            side = self.first_side if self.scan % 8 > 3 else self.side
            if self.candidate is not None:
                place = self.candidate[1] - origin
        template, taught, results = self.template, self.taught, self.results
        def job(network):
            if not taught:
                network.learn(*template)
            return network.find(frame, place, side, near)
        if self.checker.submit(job, lambda result: results.append((stamp, origin, near, result))):
            self.taught, self.waited = True, 0

    def white(self, gray, place):
        """Share of overexposed pixels in the middle of the object."""
        x, y = np.rint(place).astype(int)
        r = max(3, int(self.first_side * 0.2))
        middle = gray[max(0, y - r):y + r, max(0, x - r):x + r]
        return float((middle > 247).mean()) if middle.size else 1.0

    @staticmethod
    def inside(place, picture):
        return 0 <= place[0] < picture.shape[1] and 0 <= place[1] < picture.shape[0]

    def judge(self, gray, now):
        """Use the network results that have arrived."""
        while self.results:
            stamp, origin, near, result = self.results.popleft()
            if isinstance(result, Exception):
                self.message = f"Object check failed: {result}"
                continue
            score, place, side = result
            then = min(self.trail, key=lambda item: abs(item[0] - stamp))[1]
            error = place + origin - then
            far = np.hypot(*error)
            if not self.inside(place, gray):
                continue
            if not (near and far < self.side and score >= AGREE):
                first, self.candidate = self.candidate, None
                old = min(self.frames, key=lambda item: abs(item[0] - stamp))[1]
                if score < FIND or self.white(old, place) > self.first_white + GLARE:
                    continue
                if first is None or stamp - first[0] > 0.3 or np.hypot(*(place + origin - first[1])) > 0.6 * self.side:
                    self.candidate = (stamp, place + origin)  # look there once more before believing it
                    continue
            self.candidate = None
            self.checks += 1
            jump = far > 0.3 * self.side
            if jump and self.sure and score < FIND and np.hypot(*self.velocity) > FAST / 2 and error @ self.velocity < 0:
                # A weak match that trails a fast-moving flow is the network seeing motion blur:
                # it must not pull a healthy flow back. (A flow stuck on the background stands
                # still, and then even a weak match is believed.) Without agreement the lock
                # turns uncertain and the picture is searched.
                continue
            self.agreed = max(self.agreed, stamp)
            step, seen = CORRECTION * error, place + origin
            low, high = (k * self.first_side for k in SIZE_RANGE)
            if score >= SIZE_SCORE:
                self.side += 0.1 * (min(max(side, low), high) - self.side)
            if jump or not self.sure:
                self.catch_up(stamp, place, now)
                self.confirmed_at = (stamp, seen)
                continue
            self.confirmed_at = (stamp, seen)
            self.point = self.point + step
            for item in self.trail:
                item[1][:] += step

    def update(self, frame, origin, aim, stamp):
        """The object's position now, or None while it is uncertain or lost."""
        if self.state == "Manual" or stamp <= self.last_frame:
            return None
        origin, gray = np.array(origin, float), cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        dt, self.last_frame = stamp - self.last_frame, stamp
        slide = self.origin - origin  # how the drone's turning moved the picture of the scene
        found = self.flow(self.gray, gray, self.points, slide + self.velocity * min(dt, 0.1), self.point - self.origin)
        if found is not None and np.hypot(*((found[0] - slide) / dt - self.velocity)) < MAX_JERK * max(1.0, 60 * dt):
            moved, self.points = found[0] - slide, found[1]
            self.velocity = 0.5 * self.velocity + 0.5 * np.clip(moved / dt, -MAX_SPEED, MAX_SPEED)
        else:  # coast briefly; the network catches up
            self.velocity = self.velocity * 0.95
            moved = self.velocity * dt
            self.points, self.sure = self.points[:0], False
        self.point = self.point + moved
        self.gray, self.origin = gray, origin
        self.trail.append((stamp, self.point.copy()))
        self.frames.append((stamp, gray, origin))
        self.judge(gray, stamp)
        self.count += 1
        if self.sure and (len(self.points) < 15 or self.count % 6 == 0):
            fresh = self.features(gray, self.point - origin)
            near = self.points[np.hypot(*(self.points - (self.point - origin)).T) < 0.6 * self.side]
            if len(near) and len(fresh):
                gap = np.hypot(*(fresh[:, None] - near[None]).transpose(2, 0, 1)).min(axis=1)
                fresh = np.concatenate([near, fresh[gap > 4]])[:50]
            self.points = (fresh if len(fresh) else near).astype(np.float32)
        silent = stamp - self.agreed
        self.waited += 1
        hurry = not self.sure or silent > HOLD_S or np.hypot(*self.velocity) > FAST
        if (hurry or self.waited >= NET_EVERY or not self.taught) and silent < GIVE_UP_S:
            self.check(frame, origin, stamp)
        if not self.confirmed:
            if np.hypot(*(self.point - aim)) > max(24, 0.85 * self.size):
                self.started = stamp
            self.progress = min(1.0, (stamp - self.started) / ACQUIRE_S)
            if self.progress < 1 or not self.checks or silent > HOLD_S:
                if silent > 2 * LOSS_S:
                    self.state = "Lost"
                return None
            self.confirmed = True
        seen = silent <= (HOLD_S if self.sure else COAST_S) and self.inside(self.point - origin, gray)
        self.state = "Following" if seen else "Holding" if silent <= LOSS_S else "Lost"
        return self.point if self.state == "Following" else None
