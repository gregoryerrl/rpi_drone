"""Download PX4 flight logs and see how the drone followed the Pi's lean.

  px4_log.py list                 the newest logs on the flight controller
  px4_log.py get ID [ID...]       download them to logs/log_ID.ulg
  px4_log.py follow LOG [LOG...]  for each period the Pi had the motors (Offboard): how closely and
                                  how late roll and pitch followed the Pi's setpoint, and body-rate
                                  oscillations

Stop the ch8-takeover service first for list and get: it holds the FC port.
"""
import argparse
import math
from pathlib import Path
import time

import numpy as np
from pymavlink.dialects.v20 import common as mav
from serial import Serial

DEVICE = "/dev/serial/by-id/usb-MicoAir_MicoAir743v2_0-if00"
CHUNK = 90
OFFBOARD = 14  # PX4 nav_state


def connect():
    port = Serial(DEVICE, 57600, timeout=0.02, exclusive=True)
    wire = mav.MAVLink(port, srcSystem=255, srcComponent=190)
    wire.robust_parsing = True
    return port, wire


def entries(port, wire):
    wire.log_request_list_send(1, 1, 0, 0xFFFF)
    found, end = {}, time.monotonic() + 4
    while time.monotonic() < end:
        for msg in wire.parse_buffer(port.read(4096)) or ():
            if msg.get_type() == "LOG_ENTRY":
                found[msg.id] = msg.size
                end = time.monotonic() + 1
    return found


def download(port, wire, log_id, size, path):
    chunks = math.ceil(size / CHUNK)
    data, got = bytearray(size), bytearray(chunks)
    wire.log_request_data_send(1, 1, log_id, 0, 0xFFFFFFFF)
    last = time.monotonic()
    while sum(got) < chunks:
        for msg in wire.parse_buffer(port.read(8192)) or ():
            if msg.get_type() == "LOG_DATA" and msg.id == log_id and msg.count:
                data[msg.ofs:msg.ofs + msg.count] = bytes(msg.data[:msg.count])
                got[msg.ofs // CHUNK] = 1
                last = time.monotonic()
        if time.monotonic() - last > 0.5:  # the stream stalled: ask again from the first gap
            first = got.index(0)
            wire.log_request_data_send(1, 1, log_id, first * CHUNK, 0xFFFFFFFF)
            last = time.monotonic()
    wire.log_request_end_send(1, 1)
    Path(path).write_bytes(data)


def euler(w, x, y, z):
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return roll, pitch


def best_lag(t, setpoint, actual_at):
    """(delay in s, correlation) at which the actual angle best matches the setpoint."""
    best = (0.0, -1.0)
    for delay in np.arange(0.0, 0.6, 0.01):
        actual = actual_at(t + delay)
        if np.std(actual) > 0 and np.std(setpoint) > 0:
            c = float(np.corrcoef(setpoint, actual)[0, 1])
            if c > best[1]:
                best = (float(delay), c)
    return best


def peak(t, x, rate=400.0):
    grid = np.arange(t[0], t[-1], 1 / rate)
    y = np.interp(grid, t, x)
    y = y - y.mean()
    spectrum = np.abs(np.fft.rfft(y * np.hanning(len(y))))
    freqs = np.fft.rfftfreq(len(y), 1 / rate)
    band = freqs > 1.0
    return float(freqs[band][np.argmax(spectrum[band])]), float(np.sqrt(np.mean(y ** 2)))


def follow(path):
    from pyulog import ULog
    log = ULog(str(path), ["vehicle_status", "vehicle_attitude", "vehicle_attitude_setpoint",
                           "vehicle_angular_velocity", "actuator_motors"])
    data = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    ts = data["vehicle_status"]["timestamp"] / 1e6
    on = (data["vehicle_status"]["nav_state"] == OFFBOARD) & (data["vehicle_status"]["arming_state"] == 2)
    att, sp = data["vehicle_attitude"], data["vehicle_attitude_setpoint"]
    ta, tsp = att["timestamp"] / 1e6, sp["timestamp"] / 1e6
    roll, pitch = euler(*(att[f"q[{i}]"] for i in range(4)))
    roll_sp, pitch_sp = euler(*(sp[f"q_d[{i}]"] for i in range(4)))
    rates = data["vehicle_angular_velocity"]
    tw = rates["timestamp"] / 1e6
    print(f"=== {Path(path).name}")
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(int), 0]))
    for a, b in zip(edges[::2], edges[1::2]):
        start, end = ts[a], ts[min(b, len(ts) - 1)]
        if end - start < 1.0:
            continue
        grid = np.arange(start + 0.2, end, 0.01)
        print(f"-- Pi in control {start - ts[0]:.1f}-{end - ts[0]:.1f} s ({end - start:.1f} s)")
        for name, s, actual in (("roll", roll_sp, roll), ("pitch", pitch_sp, pitch)):
            setpoint = np.interp(grid, tsp, s)
            delay, corr = best_lag(grid, setpoint, lambda t, a=actual: np.interp(t, ta, a))
            shifted = np.interp(grid + delay, ta, actual)
            gain = float(np.polyfit(setpoint, shifted, 1)[0]) if np.std(setpoint) > 0 else float("nan")
            error = np.interp(grid, ta, actual) - setpoint
            print(f"   {name:5}: setpoint {setpoint.min():+.0f}..{setpoint.max():+.0f} deg, follows {delay * 1000:.0f} ms "
                  f"late (match {corr:.2f}), reaches {gain:.0%} of it, error rms {np.sqrt(np.mean(error ** 2)):.1f} deg")
        sel = (tw >= start) & (tw <= end)
        if sel.sum() > 400:
            parts = []
            for i, axis in enumerate(("roll", "pitch", "yaw")):
                f, rms = peak(tw[sel], np.degrees(rates[f"xyz[{i}]"][sel]))
                parts.append(f"{axis} {rms:.0f} deg/s rms, peak {f:.0f} Hz")
            print("   rates: " + "; ".join(parts))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("action", choices=("list", "get", "follow"))
    parser.add_argument("items", nargs="*")
    args = parser.parse_args()
    if args.action == "follow":
        for path in args.items:
            follow(path)
        return
    port, wire = connect()
    try:
        found = entries(port, wire)
        if args.action == "list":
            for log_id in sorted(found)[-8:]:
                print(f"{log_id}: {found[log_id] / 1e6:.1f} MB")
            return
        Path("logs").mkdir(exist_ok=True)
        for item in args.items:
            log_id = int(item)
            path = Path("logs") / f"log_{log_id}.ulg"
            started = time.monotonic()
            download(port, wire, log_id, found[log_id], path)
            print(f"{path}: {found[log_id] / 1e6:.1f} MB in {time.monotonic() - started:.0f} s")
    finally:
        port.close()


if __name__ == "__main__":
    main()
