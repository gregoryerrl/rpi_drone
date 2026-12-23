"""Aircraft camera with a centre box for the CH8 handover in ch8_takeover.py.

With the stand disarmed, a separate visual preview selects a distinct patch anywhere touching
the box. Its rectangle is never sent to the controller. In the regular tracker, CH8 low
leaves the camera unlocked. Moving CH8 from low to the middle locks the object inside
the centre box with the tracker in object_lock.py. CH8 high keeps the lock, and while the Pi has
the motors, ch8_takeover.py tilts the drone (roll and pitch) to keep the object in the middle.
The camera keeps a short history of the drone's roll and pitch and looks up the attitude at the
middle of each frame's exposure. The exact rotation geometry predicts where the drone's own
turning moves the object, so tilting does not lose the lock. The same geometry turns the object's
place in the picture into the attitude that centres it, at any tilt. On an uncertain match,
the stand levels while flight can briefly hold the last target. A radio or camera interruption
unlocks it. Lower CH8 and move it to the middle to lock again. The camera website on port 8004
shows the live view and the camera, lock, CH8 and drone status.
"""
import bisect
from collections import deque
from functools import partial
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from follow_camera.box_preview import BoxPreview
from follow_camera.object_lock import HOLD_S, Checker, ObjectLock
from rc_camera.research import CENTER, MAX_GAP, SIZE

HERE = Path(__file__).resolve().parent
BOX = 64                     # centre box side in image pixels
FRAME_RATE = 60              # the global-shutter sensor's top rate: least delay and motion blur
EXPOSURE_EV = -2.0           # aim two stops below the default to preserve detail in bright scenes
EXPOSURE_RANGE_US = (30, 16000)  # the camera driver may specify a higher minimum
TRACKING_EXPOSURE_US = 2000  # start at 2 ms and lengthen only if gain runs high
DAYLIGHT_GAIN = 1.5          # near minimum gain, the shutter must shorten to avoid clipping
GAIN_HIGH, GAIN_LOW = 12.0, 5.0  # open the shutter above this gain, shorten it below that one
EXPOSURE_STEP = 1.25         # change per step, small enough for the automatic gain to hide
EXPOSURE_EVERY = 15          # frames between steps, so the gain has settled
SKY_EVERY = 5                # react faster when the camera swings into or out of bright sky
TIMING_SMOOTHING = 0.05      # weight of each new frame in the processing and delay averages
LOW, SWITCH_ON = 1250, 1750  # CH8 thresholds shared with ch8_takeover.py
ATTITUDE_AGE = 0.25          # s; older roll and pitch count as unknown (treated as level)
ATTITUDE_HISTORY = 1.0       # s of roll and pitch kept to look up the attitude at each frame
LOCK_MAX_AGE = 0.10          # s since the last camera frame to allow extra thrust on the stand
# With software zoom the tracker's picture is a window on a larger capture. While the locked object
# stays within this share of the way from the optical centre to the window's edge, the window is
# centred. Beyond it the window slides after the object, up to the edge of the capture, so a gust
# that tilts the drone does not push the object out of the picture.
WINDOW_INNER = 0.5
# How the fixed camera's picture slides when the drone tilts: a 2x2 matrix whose columns are the
# picture shift in pixels (x right, y down) per unit tan(roll) and per unit tan(pitch). For the
# pinhole lens the same matrix places any direction above the camera in the picture (see ray).
# calibrate_camera.py measures it on the roll jig and saves it to MOUNT_FILE. Until then the
# camera is assumed to look straight up, nose at the top of the picture, through a ~100 degree
# lens: rolling right slides the scene right and pitching nose-up slides it up.
MOUNT_FILE = Path.home() / ".config" / "rpi_drone" / "haras-amor" / "camera-mount.json"
DEFAULT_FOCAL = (SIZE[0] / 2) / math.tan(math.radians(100 / 2))
DEFAULT_MOUNT = np.array([[DEFAULT_FOCAL, 0.0], [0.0, -DEFAULT_FOCAL]])
MOTION_SMOOTHING = 0.15      # s; smoothing of how fast the object's angle changes
MODES = {"Manual": "Unlocked", "Acquiring": "Locking", "Following": "Locked", "Holding": "Holding",
         "Lost": "Lost"}
MESSAGES = {
    "Unlocked": "Put the object in the box, then move CH8 to the middle to lock it.",
    "Locking": "Keep the object in the box until its frame turns green.",
    "Locked": "Locked. With the Pi in control, CH8 high tilts the drone to keep it in the middle.",
    "Following": "Following. While the Pi has the motors it tilts the drone to keep the object in the middle.",
    "Holding": "Match uncertain. The Pi holds its tilt until the object is found again.",
    "Lost": "Object lost. Searching the whole picture for it; or lower CH8, then middle, to lock again.",
}


def washed_out(image):
    """Meter the tracking crop. Ignore small highlights such as a single lamp."""
    sample = cv2.cvtColor(image[4::8, 4::8], cv2.COLOR_BGR2GRAY)
    return np.count_nonzero(sample >= 245) >= 0.05 * sample.size


def next_exposure(exposure, gain, clipped=False, minimum=EXPOSURE_RANGE_US[0]):
    """Shorten the shutter in daylight and return to the normal range as the scene darkens."""
    if clipped or gain < DAYLIGHT_GAIN:
        return max(minimum, exposure // 2)
    if exposure < TRACKING_EXPOSURE_US:
        # Separate thresholds keep auto gain from making the shutter alternate between two steps.
        return min(TRACKING_EXPOSURE_US, exposure * 2) if gain > GAIN_LOW else exposure
    if gain > GAIN_HIGH:
        exposure *= EXPOSURE_STEP
    elif gain < GAIN_LOW:
        exposure /= EXPOSURE_STEP
    return int(min(max(exposure, TRACKING_EXPOSURE_US), EXPOSURE_RANGE_US[1]))


def window_shift(offset, room, inner=WINDOW_INNER):
    """How far, in whole pixels (x right, y down), to slide the tracking window from the middle
    of the capture for an object at this offset from the optical centre. `room` is the furthest
    the window can slide each way. Zero while the object is inside the inner part of a centred
    window, or without an object."""
    if offset is None:
        return np.zeros(2, int)
    offset, room = np.asarray(offset, float), np.asarray(room, float)
    edge = inner * CENTER
    return np.rint(np.clip(offset - np.clip(offset, -edge, edge), -room, room)).astype(int)


def camera_frames(stop, zoom=1, window=None):
    """Return a window of a 16:9 capture at the tracking resolution and its mid-exposure time.
    The window is the centre, moved by the (x, y) pixels `window()` returns for each frame."""
    from picamera2 import MappedArray, Picamera2
    width, height = SIZE
    capture = (width * zoom, height * zoom)
    left, top = (capture[0] - width) // 2, (capture[1] - height) // 2
    with Picamera2() as camera:
        exposure = TRACKING_EXPOSURE_US
        controls = {"FrameRate": FRAME_RATE, "ExposureTimeMode": 1, "ExposureTime": exposure,
                    "AnalogueGainMode": 0, "ExposureValue": EXPOSURE_EV}
        if "AeConstraintMode" in camera.camera_controls:
            controls["AeConstraintMode"] = 1  # libcamera Highlight, to protect bright clouds
        camera.configure(camera.create_video_configuration(
            main={"size": capture, "format": "RGB888"},
            controls=controls, buffer_count=3, queue=False))
        minimum = max(EXPOSURE_RANGE_US[0], camera.camera_controls["ExposureTime"][0])
        camera.start()
        count = 0
        while not stop.is_set():
            request = camera.wait(camera.capture_request(wait=False), timeout=2)
            try:
                # Copy only the centre pixels before releasing the sensor buffer. At 2× this
                # preserves detail that would be lost if the full frame were reduced to 640×360.
                with MappedArray(request, "main", write=False) as frame:
                    if frame.array.shape[:2] != capture[::-1]:
                        raise RuntimeError(f"Expected a {capture[0]}×{capture[1]} camera frame")
                    dx, dy = (0, 0) if window is None else window()
                    x, y = min(max(left + dx, 0), 2 * left), min(max(top + dy, 0), 2 * top)
                    image = frame.array[y:y + height, x:x + width].copy()
                metadata = request.get_metadata()
            finally:
                request.release()
            count += 1
            if count % SKY_EVERY == 0:
                gain = metadata.get("AnalogueGain", GAIN_LOW)
                clipped = washed_out(image)
                back_in_shade = exposure < TRACKING_EXPOSURE_US and gain > GAIN_HIGH
                if clipped or back_in_shade or count >= EXPOSURE_EVERY:
                    count = 0
                    wanted = next_exposure(exposure, gain, clipped, minimum)
                    if wanted != exposure:
                        exposure = wanted
                        camera.set_controls({"ExposureTime": exposure})
            # libcamera stamps the end of this global-shutter exposure (the start of the readout:
            # the delay to here does not grow with the exposure time) on CLOCK_BOOTTIME; the
            # attitude history and the radio checks use monotonic time.
            stamp = (metadata["SensorTimestamp"] / 1e9 - metadata.get("ExposureTime", 0) / 2e6
                     + time.monotonic() - time.clock_gettime(time.CLOCK_BOOTTIME))
            yield image, stamp


def position(ch8):
    """CH8 as "low", "middle" or "high", or None without fresh radio data."""
    if ch8 is None:
        return None
    return "low" if ch8 < LOW else "middle" if ch8 <= SWITCH_ON else "high"


def load_mount(path=MOUNT_FILE):
    """The calibrated camera mount matrix, or DEFAULT_MOUNT without a usable calibration."""
    try:
        data = json.loads(Path(path).read_text())
        mount = np.array([data["roll"], data["pitch"]], dtype=float).T
        if mount.shape == (2, 2) and np.all(np.isfinite(mount)) and abs(np.linalg.det(mount)) > 1:
            return mount
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return DEFAULT_MOUNT.copy()


def ray(mount, offset):
    """Body-frame unit vector (x forward, y right, z down) toward the point seen at this offset,
    in pixels, from the centre of the picture. The camera looks up the body's -z axis, and the
    mount matrix maps a direction's tangents to pixels, so this is exact at any angle."""
    across, along = np.linalg.solve(mount, np.asarray(offset, float))
    direction = np.array([along, -across, -1.0])
    return direction / np.linalg.norm(direction)


def picture_offset(mount, direction):
    """Where, in pixels from the centre of the picture, a body-frame direction appears, or None
    when it is not above the camera's horizon. The inverse of ray."""
    x, y, z = direction
    if z > -0.05:
        return None
    return mount @ np.array([y / z, x / -z])


def level_from_body(roll, pitch):
    """Rotation from body axes to level axes that keep the drone's heading (yaw left out)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])


def centring_attitude(mount, offset, roll=0.0, pitch=0.0):
    """The (roll, pitch) that puts the point seen at this offset from the centre of the picture,
    taken with the drone at this roll and pitch, in the middle of the picture. Exact at any tilt."""
    x, y, z = level_from_body(roll, pitch) @ ray(mount, offset)
    return math.asin(max(-1.0, min(1.0, y))), math.atan2(-x, -z)


def rotation_shift(mount, offset, before, after):
    """How far, in pixels, the drone turning from attitude `before` to `after` (each roll, pitch)
    moves a still point seen at this offset from the centre of the picture."""
    direction = level_from_body(*after).T @ level_from_body(*before) @ ray(mount, offset)
    moved = picture_offset(mount, direction)
    return np.zeros(2) if moved is None else moved - np.asarray(offset, float)


def attitude_at(history, stamp):
    """Roll and pitch at a monotonic time from (time, roll, pitch) samples, oldest first:
    interpolated between neighbours, else the nearest sample within ATTITUDE_AGE, else None."""
    if not history:
        return None
    i = bisect.bisect_left([sample[0] for sample in history], stamp)
    if 0 < i < len(history):
        (t0, r0, p0), (t1, r1, p1) = history[i - 1], history[i]
        k = (stamp - t0) / (t1 - t0)
        return r0 + k * (r1 - r0), p0 + k * (p1 - p0)
    nearest = history[0] if i == 0 else history[-1]
    return tuple(nearest[1:]) if abs(stamp - nearest[0]) <= ATTITUDE_AGE else None


class FollowCamera:
    def __init__(self, frames=None, say=print, mount=None, zoom=1):
        if zoom not in (1, 2):
            raise ValueError("Camera zoom must be 1 or 2")
        self.zoom = int(zoom)
        self.frames = (partial(camera_frames, zoom=self.zoom, window=self._window)
                       if frames is None else frames)
        # The tracking window on the capture: where the next frame is cut, and where this one was.
        self.room = np.array(SIZE) * (self.zoom - 1) // 2
        self.next_shift = self.shift = np.zeros(2, int)
        self.say = say
        if mount is None:
            self.mount = load_mount()
            measured = self.calibrated = not np.array_equal(self.mount, DEFAULT_MOUNT)
            say(f"Camera mount: {'measured, from ' + str(MOUNT_FILE) if measured else 'not calibrated; run calibrate_by_hand.py'}")
        else:
            self.mount, self.calibrated = np.asarray(mount, float), True
        # Calibration is always measured at 1×. Scaling both pixel axes keeps rotation
        # compensation, steering and the centring check in the same physical angles.
        self.mount = self.mount * self.zoom
        self.guard = Lock()
        self.ch8 = self.drone = None
        self.preview = None  # only while the stand reports disarmed
        self.reset_pending = False
        self.attitudes = deque()  # (monotonic time, roll, pitch) from the flight controller
        self.origin = np.zeros(2)  # where this picture sits in the tracker's scene-fixed coordinates
        self.last_attitude = None  # (roll, pitch) when the previous frame was taken
        self.last_seen = None     # where the tracked object was in the previous picture
        self.switch = None        # CH8 position at the previous frame
        self.tracker = ObjectLock()
        self.notice = None
        self.view = None    # (number, image, state, stamp) of the latest frame
        self.cached = None  # JPEG keyed by frame number and current lock indication
        self.followed = None      # (offset, target, motion, stamp) of the locked object
        self.confirmed_at = None  # last neural agreement for a visible, actively tracked object
        self.frame_high = False   # CH8 when this frame was processed
        self.last_target = None   # (target, stamp) from the previous followed frame
        self.rate = (0.0, 0.0)
        self.stamps = deque(maxlen=FRAME_RATE)
        self.proc_ms = self.delay_ms = 0.0  # smoothed per-frame processing time and result delay
        self.mode = "Unlocked"
        self.number = 0
        self.error = "Opening camera…"
        self.stop = Event()
        self.worker = Thread(target=self.run, name="follow-camera", daemon=True)

    def start(self):
        self.worker.start()

    def _window(self):
        """Called by the camera, in the worker thread, as it cuts each frame from the capture."""
        self.shift = self.next_shift
        return self.shift

    def close(self):
        self.stop.set()
        self.worker.join(timeout=3)
        Checker.settle()

    def radio(self, ch8):
        """The latest CH8 pulse, or None while the radio data is stale."""
        with self.guard:
            if self.preview is not None and ch8 is None and self.ch8 is not None:
                self._change_preview(True)
            self.ch8 = ch8

    def vehicle(self, drone):
        """Flight-controller status from ch8_takeover.py for the website, or None without it."""
        with self.guard:
            self.drone = drone
            disarmed = (drone is not None and drone.get("setting") == "stand"
                        and drone.get("armed") is False)
            if disarmed != (self.preview is not None):
                self._change_preview(disarmed)

    def _change_preview(self, enabled):
        """Invalidate both the display and guidance on a transition. Guard held."""
        self.preview = BoxPreview(BOX) if enabled else None
        self.reset_pending = True
        self.view = self.cached = self.followed = self.confirmed_at = None
        self.frame_high = False

    def attitude(self, roll, pitch, stamp=None):
        """The drone's roll and pitch in radians, measured at this monotonic time (now by default),
        or None when unknown."""
        with self.guard:
            if roll is None:
                self.attitudes.clear()
                return
            stamp = time.monotonic() if stamp is None else stamp
            if self.attitudes and stamp <= self.attitudes[-1][0]:
                if stamp == self.attitudes[-1][0]:
                    self.attitudes[-1] = (stamp, roll, pitch)
                return
            self.attitudes.append((stamp, roll, pitch))
            while stamp - self.attitudes[0][0] > ATTITUDE_HISTORY:
                self.attitudes.popleft()

    def _fresh(self, confirmed=False):
        with self.guard:
            now = time.monotonic()
            if confirmed and not self._confirmed(now):
                return None
            followed = self.followed
        if followed is None or now - followed[3] > MAX_GAP:
            return None
        return followed

    def offset(self):
        """The locked object's (x, y) offset from the centre of the picture, each -1 at the left
        or top edge to 1 at the right or bottom edge, or None."""
        followed = self._fresh()
        return None if followed is None else followed[0]

    def target(self):
        """The (roll, pitch) in radians that would put the locked object in the centre, or None."""
        followed = self._fresh()
        return None if followed is None else followed[1]

    def _confirmed(self, now):
        """A recent, measured lock with attitude at exposure. Call with the guard held."""
        return (self.followed is not None and self.confirmed_at is not None
                and 0 <= now - self.followed[3] <= LOCK_MAX_AGE
                and 0 <= now - self.confirmed_at <= HOLD_S)

    def steering(self, confirmed=False):
        """Read one frame's target and motion. The stand only uses confirmed observations."""
        followed = self._fresh(confirmed=confirmed)
        return None if followed is None else followed[1:3]

    def lock_error(self, roll, pitch):
        """Angular error for stand thrust from a fresh confirmed frame processed with CH8 high."""
        with self.guard:
            if not self.frame_high or position(self.ch8) != "high" or not self._confirmed(time.monotonic()):
                return None
            offset, target, _, _ = self.followed
        # Require both the image and the latest attitude to agree that the object is centred.
        seen = math.atan(math.hypot(*np.linalg.solve(self.mount, offset * CENTER)))
        return max(seen, math.hypot(target[0] - roll, target[1] - pitch))

    def motion(self):
        """How fast that centring (roll, pitch) is changing, in rad/s, smoothed, or None."""
        followed = self._fresh()
        return None if followed is None else followed[2]

    def _motion(self, target, stamp):
        if self.last_target is None or stamp <= self.last_target[1]:
            self.rate = (0.0, 0.0)
        else:
            dt = stamp - self.last_target[1]
            k = min(1.0, dt / MOTION_SMOOTHING)
            self.rate = tuple(rate + k * ((now - before) / dt - rate)
                              for rate, now, before in zip(self.rate, target, self.last_target[0]))
        self.last_target = (target, stamp)
        return self.rate

    def _live(self):
        """The latest state with its frame age and the drone status. Call with the guard held."""
        if self.error or self.view is None:
            state = dict(mode="Camera off", message=self.error or "Opening camera…", ch8=self.ch8,
                         point=None, offset=None, box=BOX, fps=None, size=list(SIZE), age_ms=None)
        else:
            state = dict(self.view[2], age_ms=round((time.monotonic() - self.view[3]) * 1000))
            if state.get("preview_only") and state["age_ms"] > MAX_GAP * 1000:
                state.update(mode="Lost", preview_rect=None, message="Preview stalled. Waiting for video.")
            if self.drone and self.drone.get("stand_levelling") and state["mode"] in ("Following", "Holding"):
                state.update(mode="Holding", offset=None,
                             message="Lock uncertain. The stand is levelling until the object is confirmed again.")
        state["drone"] = self.drone
        state["zoom"] = self.zoom
        state["exposure_ev"] = EXPOSURE_EV
        return state

    def state(self):
        with self.guard:
            return self._live()

    def summary(self):
        state = self.state()
        offset = state["offset"]
        timing = f" ({state['proc_ms']:.1f} ms, {state['delay_ms']} ms old)" if state.get("proc_ms") else ""
        return state["mode"] + ("" if offset is None else " {:+.2f},{:+.2f}".format(*offset)) + timing

    def run(self):
        while not self.stop.is_set():
            try:
                Checker.get()  # load the network before the first lock
                previous = None
                for image, stamp in self.frames(self.stop):
                    self.process(image, stamp, previous)
                    previous = stamp
            except Exception as exc:  # libcamera can be busy or disappear; keep retrying
                self.unlock(None)
                self.stamps.clear()
                with self.guard:
                    if self.preview is not None:
                        self._change_preview(True)
                    self.error, self.view, self.followed = f"Camera unavailable: {exc}", None, None
                self.announce("Camera off")
                self.stop.wait(2)

    def unlock(self, notice):
        if self.tracker.state != "Manual":
            self.tracker = ObjectLock()
        self.notice = notice
        self.origin = np.zeros(2)  # only meaningful while locked
        self.next_shift = np.zeros(2, int)

    def process(self, image, stamp, previous):
        started = time.perf_counter()
        with self.guard:
            ch8, history, preview = self.ch8, list(self.attitudes), self.preview
            reset, self.reset_pending = self.reset_pending, False
        if reset:
            self.unlock(None)
            self.switch = self.last_seen = self.last_attitude = self.last_target = None
        if preview is not None:
            mode, message, rect = preview.frame(image, position(ch8), stamp)
            state = dict(mode=mode, message=message, ch8=ch8, point=None, offset=None,
                         preview_only=True, preview_rect=rect)
            self._publish(image, stamp, started, state, preview=preview)
            return
        attitude = attitude_at(history, stamp)  # when this frame was taken, not now
        shift = self.shift  # this picture is the capture's centre moved by this much
        if self.tracker.state == "Manual" and np.any(shift):
            return  # cut before the window was centred again: a new lock starts on a centred picture
        # Tracker coordinates stay fixed to the scene: move each picture's origin by how far the
        # drone's own turning since the previous frame moved the tracked point, so tilting does
        # not look like the object moving. last_seen is measured from the optical centre.
        if attitude is not None and self.last_attitude is not None:
            spot = np.zeros(2) if self.last_seen is None else self.last_seen
            self.origin = self.origin - rotation_shift(self.mount, spot, self.last_attitude, attitude)
        self.last_attitude = attitude
        middle = CENTER - shift          # the optical centre, and the centre box, in this picture
        origin = self.origin + shift     # the sliding window moves the picture, not the scene
        switch = position(ch8)
        if switch is None:
            self.unlock("No fresh radio data. Lower CH8, then move it to the middle to lock.")
        elif previous is not None and stamp - previous > MAX_GAP:
            self.unlock("The camera stalled. Lower CH8, then move it to the middle to lock again.")
        elif switch == "low":
            self.unlock(None)
        elif self.switch == "low" and self.tracker.state == "Manual":
            # CH8 has just left low: lock whatever is inside the centre box.
            if not self.tracker.start(image, origin, origin + middle, BOX, stamp):
                self.notice = f"{self.tracker.message} Lower CH8 to try again."
        elif self.tracker.state != "Manual":
            self.tracker.update(image, origin, origin + middle, stamp)
        self.switch = switch
        tracker = self.tracker
        mode = MODES[tracker.state]
        if mode == "Locked" and switch == "high":
            mode = "Following"
        followed = tracker.state == "Following"
        shown = tracker.point is not None and tracker.state not in ("Manual", "Lost")
        seen = tracker.point - origin if shown else None  # where it is in this picture
        self.last_seen = seen - middle if shown else None
        # Slide the next picture after the object, as far as it has moved since: an uncertain
        # match keeps the window where it is, and a lost one searches from the middle again.
        if tracker.state in ("Acquiring", "Following"):
            self.next_shift = window_shift(self.last_seen, self.room)
        elif tracker.state != "Holding":
            self.next_shift = np.zeros(2, int)
        offset = target = motion = None
        held = None
        if tracker.state == "Holding" and self.followed is not None:
            # An uncertain match keeps the last target, without extrapolating its motion.
            held = (*self.followed[:2], (0.0, 0.0), self.followed[3])
        if tracker.state not in ("Following", "Holding"):
            self.last_target = None
        if followed:
            offset = tuple(round(float(v), 3) for v in (seen - middle) / CENTER)
            # Where it is in this picture, with the attitude when the picture was taken, gives
            # the attitude that centres it.
            target = centring_attitude(self.mount, seen - middle, *(attitude or (0.0, 0.0)))
            motion = self._motion(target, stamp)
        message = self.notice or MESSAGES[mode]
        if mode == "Unlocked" and switch in ("middle", "high") and not self.notice:
            message = "Lower CH8, then move it to the middle to lock the object in the box."
        state = dict(mode=mode, message=message, ch8=ch8, window=[int(v) for v in shift],
                     point=seen.tolist() if shown else None, offset=offset and list(offset))
        self._publish(image, stamp, started, state,
                      followed=(offset, target, motion, stamp) if followed else held,
                      frame_high=switch == "high",
                      confirmed_at=tracker.agreed if followed and tracker.sure and attitude is not None else None)

    def _publish(self, image, stamp, started, state, *, preview=None, followed=None,
                 frame_high=False, confirmed_at=None):
        self.stamps.append(stamp)
        span = self.stamps[-1] - self.stamps[0]
        state.update(box=BOX, size=list(SIZE),
                     fps=round((len(self.stamps) - 1) / span, 1) if span > 0 else None)
        # How long this frame took here, and how old its result is (from mid-exposure) when ready.
        k = TIMING_SMOOTHING
        self.proc_ms += k * ((time.perf_counter() - started) * 1000 - self.proc_ms)
        self.delay_ms += k * ((time.monotonic() - stamp) * 1000 - self.delay_ms)
        state.update(proc_ms=round(self.proc_ms, 1), delay_ms=round(self.delay_ms))
        with self.guard:
            if self.reset_pending or preview is not self.preview:
                return  # vehicle state changed while processing this frame
            self.number += 1
            self.error = None
            self.view = (self.number, image, state, stamp)
            self.followed, self.frame_high, self.confirmed_at = followed, frame_high, confirmed_at
        self.announce(("Disarmed preview · " if preview is not None else "") + state["mode"])

    def announce(self, mode):
        if mode != self.mode:
            self.mode = mode
            self.say(f"Camera: {mode}")

    def jpeg(self):
        """The latest frame with the centre box and the tracked box drawn on it, and its state."""
        with self.guard:
            if self.view is None:
                return None
            number, image, _, _ = self.view
            state = self._live()
            key = (number, state["mode"])  # a stalled frame may become uncertain while on screen
            if self.cached is None or self.cached[0] != key:
                picture = image.copy()
                # The centre box marks the optical centre, which leaves the middle of the picture
                # while the window is following an object near the edge of the camera's view.
                slid = state.get("window") or (0, 0)
                x, y, r = int(CENTER[0]) - slid[0], int(CENTER[1]) - slid[1], BOX // 2
                cv2.rectangle(picture, (x - r, y - r), (x + r, y + r), (235, 235, 235), 1)
                colour = (90, 230, 120) if state["mode"] in ("Locked", "Following") else (40, 180, 255)
                if state.get("preview_rect") is not None:
                    px, py, width, height = state["preview_rect"]
                    cv2.rectangle(picture, (px - 2, py - 2), (px + width + 1, py + height + 1), colour, 2)
                elif state["point"] is not None:
                    px, py = (round(v) for v in state["point"])
                    cv2.rectangle(picture, (px - r, py - r), (px + r, py + r), colour, 2)
                ok, data = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 78])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                self.cached = (key, data.tobytes())
            return self.cached[1], state


def app(camera):
    from flask import Flask, Response, jsonify, send_from_directory
    web = Flask(__name__, static_folder=None)

    @web.get("/")
    def page():
        return send_from_directory(HERE, "index.html", max_age=0)

    @web.get("/api/state")
    def state():
        return jsonify(camera.state())

    @web.get("/frame.jpg")
    def frame():
        result = camera.jpeg()
        if result is None:
            return jsonify(error=camera.state()["message"]), 503
        data, info = result
        return Response(data, mimetype="image/jpeg", headers={
            "Cache-Control": "no-store", "X-Camera": json.dumps(info, separators=(",", ":"))})

    return web


def serve(camera, host="0.0.0.0", port=8004):
    """Serve the read-only camera website from a background thread. Returns the server."""
    import logging
    from werkzeug.serving import make_server
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    server = make_server(host, port, app(camera), threaded=True)
    Thread(target=server.serve_forever, name="follow-camera-web", daemon=True).start()
    return server
