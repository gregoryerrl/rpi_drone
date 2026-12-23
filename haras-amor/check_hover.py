"""Review PX4 1.15 multicopter ULogs for hover evidence, entirely offline.

Use only logs of known, unrestrained flights for estimates. A rig can fool land detection.
Each observation belongs to one log and one steady interval. Never writes vehicle settings.
"""
import argparse
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog


# PX4 vehicle_status.nav_state, not MAVLink custom mode numbers.
MODES = {1: "Altitude", 2: "Position", 4: "Hold", 6: "Position Slow"}
TOPICS = ("vehicle_status", "vehicle_local_position", "vehicle_land_detected", "failsafe_flags",
          "vehicle_attitude", "hover_thrust_estimate", "vehicle_thrust_setpoint",
          "vehicle_attitude_setpoint")
MIN_SECONDS = 3.0  # conservative screening choices for this report, not flight thresholds


def seconds(topic):
    t = np.asarray(topic["timestamp"], dtype=float) / 1e6
    if not np.isfinite(t).all() or np.any(np.diff(t) < 0):
        raise ValueError("invalid or unsorted timestamps")
    return t


def runs(t, labels, gap):
    """Continuous runs of one nonzero label. Never extend a run beyond its last sample."""
    split = np.flatnonzero((labels[1:] != labels[:-1]) | (np.diff(t) > gap)) + 1
    edges = np.r_[0, split, len(t)]
    return [(t[a], t[b-1], int(labels[a])) for a, b in zip(edges, edges[1:])
            if b > a and labels[a] and t[b-1] - t[a] >= MIN_SECONDS]


def overlap(left, right):
    """Intersect sorted, disjoint intervals while retaining the flight mode on the left."""
    result = []
    i = j = 0
    while i < len(left) and j < len(right):
        a, b, mode = left[i]
        c, d, _ = right[j]
        start, end = max(a, c), min(b, d)
        if end - start >= MIN_SECONDS:
            result.append((start, end, mode))
        if b <= d:
            i += 1
        else:
            j += 1
    return result


def hover_windows(data):
    """Filter each topic at its native rate so a short dropout cannot disappear in resampling."""
    s = data["vehicle_status"]
    armed = s["arming_state"] == 2
    eligible = armed & np.isin(s["nav_state"], list(MODES)) & (s["failsafe"] == 0)
    windows = runs(seconds(s), np.where(eligible, s["nav_state"], 0), 1.1)
    if not windows:
        return [], "no sustained armed Position, Hold or Altitude interval without failsafe"

    land = data["vehicle_land_detected"]
    air = np.logical_and.reduce([land[key] == 0 for key in
                                 ("landed", "maybe_landed", "ground_contact", "freefall", "in_ground_effect")])
    windows = overlap(windows, runs(seconds(land), air, 1.25))
    if not windows:
        return [], "no continuous airborne interval clear of ground effects"

    p = data["vehicle_local_position"]
    steady = ((p["xy_valid"] == 1) & (p["z_valid"] == 1) &
              (p["v_xy_valid"] == 1) & (p["v_z_valid"] == 1) &
              (np.hypot(p["vx"], p["vy"]) <= 0.5) & (np.abs(p["vz"]) <= 0.2))
    windows = overlap(windows, runs(seconds(p), steady, 0.25))
    if not windows:
        return [], "no steady interval with valid position and velocity"

    flags = data.get("failsafe_flags")
    if flags is not None:
        ok = np.logical_and.reduce([flags[key] == 0 for key in
                                    ("attitude_invalid", "local_position_invalid",
                                     "local_velocity_invalid", "local_altitude_invalid")])
        windows = overlap(windows, runs(seconds(flags), ok, 1.1))
        if not windows:
            return [], "PX4 flagged unreliable attitude, position, velocity or altitude"

    att = data["vehicle_attitude"]
    w, x, y, z = (att[f"q[{i}]"].astype(float) for i in range(4))
    norm2 = w*w + x*x + y*y + z*z
    # The vertical component of the rotated body z-axis measures tilt regardless of yaw.
    level = (np.abs(norm2 - 1) < 0.01) & (norm2 - 2*(x*x + y*y) >= norm2*np.cos(np.deg2rad(5)))
    windows = overlap(windows, runs(seconds(att), level, 0.2))
    return windows, "" if windows else "no sustained near-level attitude"


def observations(data, windows):
    """Keep estimator readings and logged commands separate, even when both are present."""
    sources = (("hover_thrust_estimate", "hover_thrust", "PX4 hover estimate"),
               ("vehicle_thrust_setpoint", "xyz[2]", "body thrust command"),
               ("vehicle_attitude_setpoint", "thrust_body[2]", "attitude thrust command"))
    for topic, key, name in sources:
        if topic not in data or key not in data[topic]:
            continue
        sample = data[topic]
        t = seconds(sample)
        if topic == "hover_thrust_estimate":
            values = sample[key]
            valid = (sample["valid"] == 1) & (values >= 0.1) & (values <= 0.9)
        else:
            values = -sample[key]  # upward thrust is negative in body FRD
            valid = (values > 0) & (values < 1)
        for a, b, mode in overlap(windows, runs(t, valid, 0.25)):
            left, right = np.searchsorted(t, a), np.searchsorted(t, b, side="right")
            if right > left and t[right-1] - t[left] >= MIN_SECONDS:
                low, median, high = np.percentile(values[left:right], [10, 50, 90])
                yield name, MODES[mode], t[left], t[right-1], median, low, high


def report(path):
    log = ULog(str(path), list(TOPICS))
    if log.file_corruption:
        raise ValueError("ULog reports data corruption")
    data = {topic.name: topic.data for topic in log.data_list if topic.multi_id == 0}
    p = data.get("vehicle_local_position", {})
    xy, z = p.get("xy_valid", []), p.get("z_valid", [])
    hte = data.get("hover_thrust_estimate", {})
    print(f"  Valid horizontal position {np.count_nonzero(xy)}/{len(xy)}, "
          f"height {np.count_nonzero(z)}/{len(z)}, "
          f"hover estimator flags {np.count_nonzero(hte.get('valid', []))}/{len(hte.get('timestamp', []))}")
    flags = data.get("failsafe_flags", {})
    if "global_position_invalid" in flags:
        invalid = flags["global_position_invalid"]
        print(f"  PX4 flagged global position invalid in {np.count_nonzero(invalid)}/{len(invalid)} reports.")
    windows, reason = hover_windows(data)
    if not windows:
        print(f"  No result — {reason}.")
        return
    rows = list(observations(data, windows))
    if not rows:
        print("  No result — insufficient continuous valid estimates or commands.")
    for name, mode, start, end, median, low, high in rows:
        t0 = log.start_timestamp / 1e6
        print(f"  {mode} {start-t0:.1f}–{end-t0:.1f} s | {name} {median:.1%} "
              f"(10th–90th percentile {low:.1%}–{high:.1%})")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="existing .ulg file or directory of logs")
    args = parser.parse_args(argv)
    files = set()
    for path in args.paths:
        if path.is_dir():
            files.update(p.resolve() for p in path.rglob("*") if p.suffix.lower() == ".ulg" and p.is_file())
        elif path.is_file() and path.suffix.lower() == ".ulg":
            files.add(path.resolve())
        else:
            parser.error(f"expected a .ulg file or a log directory, got {path}")
    if not files:
        parser.error("no .ulg files found")
    print("Offline review only. Confirm free flight and matching hardware before interpreting any number.")
    print("Percentages are normalized estimates or commands. They do not measure force or specify a throttle setting.")
    failed = False
    for path in sorted(files):
        print(path)
        try:
            report(path)
        except Exception as exc:  # pyulog raises several error types for incomplete files
            print(f"  Could not analyse log — {exc}", file=sys.stderr)
            failed = True
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
