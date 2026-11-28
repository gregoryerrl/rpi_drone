"""Count PX4's recorded gyro FFT peaks in a frequency band during armed intervals."""
import argparse
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog


def armed_samples(stamps, status):
    """Match each gyro sample to the arming state most recently reported by PX4."""
    times = status["timestamp"]
    if not len(times) or np.any(times[1:] < times[:-1]):
        raise ValueError("missing or unordered vehicle status timestamps")
    indices = np.searchsorted(times, stamps, side="right") - 1
    return (indices >= 0) & (status["arming_state"][indices] == 2)


def axis_peaks(data, armed, axis, low, high):
    fields = [v for k, v in data.items() if k.startswith(f"peak_frequencies_{axis}[")]
    if not fields:
        raise ValueError(f"missing gyro {axis.upper()} peak frequencies")
    peaks = np.column_stack(fields)[armed]
    valid = np.isfinite(peaks) & (peaks > 0)
    matches = valid & (peaks >= low) & (peaks <= high)
    hits = int(matches.any(axis=1).sum())
    bounds = (peaks[matches].min(), peaks[matches].max()) if hits else None
    return hits, int(valid.any(axis=1).sum()), bounds


def report(path, low, high):
    log = ULog(str(path), ["vehicle_status", "sensor_gyro_fft"])
    if log.file_corruption:
        raise ValueError("ULog reports file corruption")
    sensors = [ds for ds in log.data_list if ds.name == "sensor_gyro_fft"]
    if not sensors:
        raise ValueError("log has no sensor_gyro_fft records")
    try:
        status = log.get_dataset("vehicle_status").data
    except IndexError as exc:
        raise ValueError("log has no vehicle_status records") from exc
    print(f"{path.name} | {low:g}–{high:g} Hz | {len(log.dropouts)} logger dropouts in file")
    minimum = log.initial_parameters.get("IMU_GYRO_FFT_MIN")
    maximum = log.initial_parameters.get("IMU_GYRO_FFT_MAX")
    if minimum is not None and maximum is not None:
        print(f"  PX4 detector range at log start {minimum:g}–{maximum:g} Hz")
    has_armed_data = False
    for sensor in sensors:
        data = sensor.data
        armed = armed_samples(data["timestamp_sample"], status)
        total = int(armed.sum())
        print(f"  gyro FFT instance {sensor.multi_id}, {total} armed updates")
        if total == 0:
            continue
        has_armed_data = True
        for axis in "xyz":
            hits, valid, bounds = axis_peaks(data, armed, axis, low, high)
            observed = f", observed {bounds[0]:.1f}–{bounds[1]:.1f} Hz" if bounds else ""
            print(f"    {axis.upper()}  {hits}/{total} updates in band, {valid} with any peak{observed}")
    if not has_armed_data:
        raise ValueError("no gyro FFT updates overlap a reported armed state")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path, metavar="LOG.ulg")
    parser.add_argument("--band", nargs=2, type=float, default=(30.0, 40.0),
                        metavar=("LOW", "HIGH"), help="frequency band in Hz (default 30–40)")
    args = parser.parse_args()
    low, high = args.band
    if not 0 < low < high or not np.isfinite(high):
        parser.error("the band needs two increasing, positive, finite frequencies")
    result = 0
    for path in args.logs:
        try:
            report(path, low, high)
        except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
            print(f"{path}: {exc}", file=sys.stderr)
            result = 1
    return result


if __name__ == "__main__":
    sys.exit(main())
