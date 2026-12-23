"""Visual selection for the disarmed stand preview. Only produces a display rectangle."""
import cv2
import numpy as np

from follow_camera.object_lock import ACQUIRE_S
from rc_camera.research import MAX_GAP


def _candidates(image, box):
    """Find distinct patches touching the square, including parts that extend past it."""
    h, w = image.shape[:2]
    x, y = (w - 3 * box) // 2, (h - 3 * box) // 2
    region = image[y:y + 3 * box, x:x + 3 * box]
    border = np.concatenate((region[0], region[-1], region[:, 0], region[:, -1]))
    background = tuple(map(float, np.median(border, axis=0)))
    # Measure colour contrast even for objects with similar brightness to the backdrop.
    delta = cv2.absdiff(region, background)
    contrast = cv2.cvtColor(delta, cv2.COLOR_BGR2GRAY)
    square = np.s_[box:2 * box, box:2 * box]
    threshold = max(25, 0.65 * np.percentile(contrast[square], 99.7))
    mask = (contrast > threshold).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    # Bridge small breaks in one outline, for example a shadow on the test object.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    # Require actual overlap, not just a bounding rectangle spanning the white box.
    for label in np.unique(labels[square]):
        if not label:
            continue
        left, top, width, height, area = map(int, stats[label])
        if min(width, height) < 5 or area < 25:
            continue
        if min(left, top, 3 * box - left - width, 3 * box - top - height) <= 0:
            continue  # Open edges and shapes running out of the inspection area.
        yield x + left, y + top, width, height


class BoxPreview:
    """One disarmed interval. CH8 high can only follow a confirmed middle selection."""

    PAD = 4

    def __init__(self, box):
        self.box = box
        self.state = "idle"
        self.rect = self.template = self.started = self.previous = None

    def _match(self, image):
        """Check the original appearance locally. Never learn a replacement on high."""
        x, y, w, h = self.rect
        radius = self.PAD + 20
        left, top = max(0, x - radius), max(0, y - radius)
        patch = image[top:y + h + radius, left:x + w + radius]
        scores = cv2.matchTemplate(patch, self.template, cv2.TM_CCOEFF_NORMED)
        _, score, _, (u, v) = cv2.minMaxLoc(scores)
        if score < 0.72:
            return None
        # If two separate places look equally good, don't jump to a different object.
        scores[max(0, v - h // 2):v + h // 2 + 1, max(0, u - w // 2):u + w // 2 + 1] = -1
        if scores.max() >= score - 0.06:
            return None
        return left + u + self.PAD, top + v + self.PAD, w, h

    def frame(self, image, switch, stamp):
        """Return the caption and outline for the website, without a steering target."""
        gap = self.previous is not None and not 0 < stamp - self.previous <= MAX_GAP
        self.previous = stamp
        if switch in (None, "low") or gap:
            self.state = "ready" if switch == "low" else "idle"
            self.rect = self.template = None
        if switch is None:
            return "Unlocked", "Waiting for radio data. Return CH8 to low when it reconnects.", None
        if switch == "low":
            return "Unlocked", "Move CH8 to middle to select one object touching the white box.", None
        if self.state == "locked":
            self.rect = self._match(image)
            if self.rect is None:
                self.state = "lost"
        if self.state == "lost":
            return "Lost", "Match lost. Return CH8 to low before selecting again.", None
        if self.state == "idle" or (switch == "high" and self.state != "locked"):
            self.state = "idle"
            self.rect = self.template = None
            return "Unlocked", "Return CH8 to low, then middle. Wait for a green outline.", None
        if self.state == "ready":
            self._select(image, stamp)
        if self.state == "locked":
            if switch == "high":
                return "Following", "The outline follows the selected object on screen only.", self.rect
            return "Locked", "CH8 high follows this object on screen only.", self.rect
        return "Locking", self.message, self.rect

    def _select(self, image, stamp):
        choices = list(_candidates(image, self.box))
        if len(choices) != 1:
            self.rect = self.template = None
            self.message = ("Several objects overlap the box. Show only one." if choices else
                            "Waiting for a distinct object anywhere in the white box.")
            return
        self.message = "Keep this object in the box until the outline turns green."
        x, y, w, h = choices[0]
        match = self._match(image) if self.rect is not None else None
        # The segment edges vary slightly as exposure changes. Check the appearance
        # and allow proportional edge movement while the original patch is visible.
        if match is None or any(abs(a - b) > max(3, size / 4)
                                for a, b, size in zip(match, choices[0], (w, h, w, h))):
            self.rect, self.started = choices[0], stamp
            p = self.PAD
            self.template = image[y - p:y + h + p, x - p:x + w + p].copy()
        else:
            self.rect = match
            if stamp - self.started >= ACQUIRE_S:
                self.state = "locked"
