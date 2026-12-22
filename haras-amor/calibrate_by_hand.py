"""Measure the camera mount from slow hand tilts, motors off: how the picture slides per roll and pitch.

Stop the ch8-takeover service first (it holds the camera and the FC port). Keep the drone disarmed
and the camera on a still, detailed scene a couple of metres away. While it records, slowly roll
the drone left and right, then pitch it nose up and down, about 20 degrees each way. Nothing is
saved unless the drone moved enough on both axes and the result is a camera that looks up.
"""
import argparse
from datetime import datetime
import json
import math
import threading
import time

import cv2
import numpy as np
from pymavlink.dialects.v20 import common as mav
from serial import Serial

from follow_camera.camera import MOUNT_FILE, SIZE, camera_frames

DEVICE = "/dev/serial/by-id/usb-MicoAir_MicoAir743v2_0-if00"
EVERY = 3                      # use every third 60 fps frame
MIN_STEP, MAX_STEP = math.radians(1.0), math.radians(6.0)  # tilt between two compared frames
MIN_TRAVEL = 60.0              # degrees of movement needed on each axis, back and forth added up
MIN_FIT = 0.85                 # share of the picture's movement the mount must explain
WINDOW = cv2.createHanningWindow(SIZE, cv2.CV_32F)


def fit_mount(frames, attitudes):
    """(mount matrix, fit R2, degrees travelled per axis) from (stamp, gray float32) frames and
    (stamp, roll, pitch) samples. The matrix columns are pixels per radian of roll and of pitch."""
    samples = np.array(attitudes, float)
    tilts, shifts, reference = [], [], None
    for stamp, image in frames:
        if len(samples) < 2 or not samples[0, 0] <= stamp <= samples[-1, 0]:
            continue
        tilt = np.array([np.interp(stamp, samples[:, 0], samples[:, i]) for i in (1, 2)])
        if reference is None:
            reference = (tilt, image)
            continue
        step = tilt - reference[0]
        if np.hypot(*step) < MIN_STEP:
            continue
        if np.hypot(*step) < MAX_STEP:
            shift, confidence = cv2.phaseCorrelate(reference[1], image, WINDOW)
            if confidence > 0.08:
                tilts.append(step)
                shifts.append(shift)
        reference = (tilt, image)
    if len(tilts) < 12:
        raise ValueError("too little usable movement; tilt more, slowly, with a detailed scene in view")
    tilts, shifts = np.array(tilts), np.array(shifts)
    keep = np.ones(len(tilts), bool)
    for _ in range(4):  # drop steps where something in view moved by itself
        solution = np.linalg.lstsq(tilts[keep], shifts[keep], rcond=None)[0]
        miss = np.hypot(*(shifts - tilts @ solution).T)
        keep = miss < max(3.0, 2.5 * float(np.median(miss[keep])))
    fit = 1 - ((shifts[keep] - tilts[keep] @ solution) ** 2).sum() / (shifts[keep] ** 2).sum()
    return solution.T, float(fit), np.degrees(np.abs(tilts[keep]).sum(axis=0))


def check_mount(mount, fit, travel):
    """The mount as a pure upward camera (one focal length, square axes), or ValueError."""
    if min(travel) < MIN_TRAVEL:
        raise ValueError(f"moved only {travel[0]:.0f} deg in roll and {travel[1]:.0f} deg in pitch; "
                         f"{MIN_TRAVEL:.0f} of each is needed")
    if fit < MIN_FIT:
        raise ValueError(f"tilting explains only {fit:.0%} of the picture's movement; tilt more slowly, "
                         "without carrying the drone sideways")
    roll, pitch = mount.T
    if np.linalg.det(mount) >= 0:
        raise ValueError("the picture moves as if the camera looked down, or roll or pitch is reversed")
    a, b = np.hypot(*roll), np.hypot(*pitch)
    if max(a, b) > 1.3 * min(a, b) or abs(roll @ pitch) > 0.2 * a * b:
        raise ValueError(f"roll and pitch disagree ({a:.0f} and {b:.0f} px/rad)")
    # Seen from an upward camera, pitch moves the picture a quarter turn from where roll does.
    x, y = (roll + np.array([-pitch[1], pitch[0]])) / 2
    return np.array([[x, y], [y, -x]])


def record(seconds):
    frames, attitudes, stop, failure = [], [], threading.Event(), []

    def grab():
        try:
            for k, (image, stamp) in enumerate(camera_frames(stop)):
                if k % EVERY == 0:
                    frames.append((stamp, cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)))
        except Exception as exc:
            failure.append(exc)

    grabber = threading.Thread(target=grab, daemon=True)
    grabber.start()
    port = Serial(DEVICE, 57600, timeout=0.005, exclusive=True)
    try:
        wire = mav.MAVLink(port, srcSystem=255, srcComponent=190)
        wire.robust_parsing = True
        wire.command_long_send(1, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                               mav.MAVLINK_MSG_ID_ATTITUDE, 10000, 0, 0, 0, 0, 0)
        end = time.monotonic() + seconds
        while time.monotonic() < end and not failure:
            for msg in wire.parse_buffer(port.read(4096)) or ():
                if msg.get_type() == "ATTITUDE":
                    attitudes.append((time.monotonic(), msg.roll, msg.pitch))
                elif (msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() == 1
                      and msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED):
                    raise SystemExit("The drone is armed. Disarm it with CH5 low first.")
    finally:
        port.close()
        stop.set()
        grabber.join(timeout=5)
    if failure:
        raise SystemExit(f"No camera: {failure[0]}")
    return [(stamp, image.astype(np.float32)) for stamp, image in frames], attitudes


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=40)
    parser.add_argument("--dry-run", action="store_true", help="show the result without saving it")
    args = parser.parse_args()
    print(f"Recording for {args.seconds:g} s: roll left and right, then nose up and down, slowly.", flush=True)
    frames, attitudes = record(args.seconds)
    try:
        raw, fit, travel = fit_mount(frames, attitudes)
        print(f"roll {raw[:, 0].round(0).tolist()}, pitch {raw[:, 1].round(0).tolist()} px/rad, fit {fit:.2f}, "
              f"travel {travel[0]:.0f} and {travel[1]:.0f} deg")
        mount = check_mount(raw, fit, travel)
    except ValueError as exc:
        raise SystemExit(f"Nothing saved: {exc}.")
    focal = float(np.hypot(*mount[:, 0]))
    data = dict(roll=mount[:, 0].round(1).tolist(), pitch=mount[:, 1].round(1).tolist(), focal_px=round(focal, 1),
                lens_hfov_deg=round(2 * math.degrees(math.atan(SIZE[0] / 2 / focal)), 1),
                measured=datetime.now().isoformat(timespec="seconds"), method="hand tilts")
    print(json.dumps(data, indent=2))
    if not args.dry_run:
        MOUNT_FILE.parent.mkdir(parents=True, exist_ok=True)
        MOUNT_FILE.write_text(json.dumps(data, indent=2) + "\n")
        print(f"Saved to {MOUNT_FILE}")


if __name__ == "__main__":
    main()
