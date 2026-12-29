"""Fit the vehicle's hydrodynamic coefficients to recorded bags.

  python3 src/hsr_ekf/scripts/fit_bag.py BAG
  python3 src/hsr_ekf/scripts/fit_bag.py BAG:10:35 BAG:50:80 OTHER_BAG --dvl-delay 0.1

BAG:FROM:TO uses only those seconds of a bag. Needs /thrusts, /velocity, /imu/orientation and
/imu/angular_velocity, from runs that move on every axis at several speeds. Leave out any time
someone is touching the vehicle: a push is a force the fit cannot see.

The result depends strongly on the DVL's delay and position. If they are not known, try several
values and keep those with the smallest misfit. Uses the raw DVL and gyro, not a filter's output, so
no filter's assumptions leak in. Compare each value with its standard error before copying it to
config/vehicle_model.yaml.
"""
import argparse
import os

import numpy as np
import yaml
from bag import read

from hsr_ekf.dynamics import load_params, load_thrusters
from hsr_ekf.identify import NAMES, fit
from hsr_ekf.node import seconds, xyz

CONFIG = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "config")
VEHICLE = os.path.join(CONFIG, "vehicle_model.yaml")
MAX_DVL_GAP = 0.5  # s; longer gaps are left out, not interpolated


def load(path):
    """Each topic as an array of [time, values...]."""
    get = {"/thrusts": lambda m: m.thrusts, "/velocity": lambda m: xyz(m.twist.twist.linear),
           "/imu/angular_velocity": lambda m: xyz(m.vector),
           "/imu/orientation": lambda m: [m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w]}
    rows = {topic: [] for topic in get}
    for topic, _, msg in read(path, get):
        rows[topic].append([seconds(msg.header.stamp), *get[topic](msg)])
    missing = [topic for topic, r in rows.items() if not r]
    if missing:
        raise SystemExit("bag has no messages on: " + ", ".join(missing))
    return [np.array(rows[topic]) for topic in get]


def held(t, samples):
    """The latest sample at each time in t."""
    return samples[np.searchsorted(samples[:, 0], t, side="right") - 1, 1:]


def segments(spec, dvl_delay, B, limits, offset):
    """Uniform 100 Hz samples of one BAG[:FROM:TO], split wherever the DVL has a gap."""
    path, start, end = spec.rsplit(":", 2) if spec.count(":") >= 2 else (spec, 0, np.inf)
    thrusts, dvl, gyro, attitude = load(path)
    dvl[:, 0] -= dvl_delay
    first = max(r[0, 0] for r in (thrusts, dvl, gyro, attitude))
    last = min(first + float(end), *(r[-1, 0] for r in (thrusts, dvl, gyro, attitude)))
    first += float(start)
    gaps = np.flatnonzero(np.diff(dvl[:, 0]) > MAX_DVL_GAP)
    for a, b in zip(np.append(first, dvl[gaps + 1, 0]), np.append(dvl[gaps, 0], last)):
        t = np.arange(max(a, first), min(b, last), 0.01)
        if len(t) < 200:
            continue
        w = np.column_stack([np.interp(t, gyro[:, 0], gyro[:, i]) for i in (1, 2, 3)])
        v = np.column_stack([np.interp(t, dvl[:, 0], dvl[:, i]) for i in (1, 2, 3)]) - np.cross(w, offset)
        yield t, held(t, attitude), np.hstack([v, w]), np.clip(held(t, thrusts), *limits) @ B.T


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bags", nargs="+", metavar="BAG[:FROM:TO]")
    parser.add_argument("--dvl-delay", type=float, default=0.0, help="age of a DVL reading at its stamp, s")
    parser.add_argument("--dvl-offset", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="DVL position from base_link, m; default from filter.yaml")
    parser.add_argument("--window", type=float, default=1.0, help="integration window, s")
    args = parser.parse_args()

    params = load_params(VEHICLE)
    with open(os.path.join(CONFIG, "filter.yaml")) as f:
        offset = args.dvl_offset or yaml.safe_load(f)["/**"]["ros__parameters"]["dvl_offset"]
    data = [s for spec in args.bags for s in segments(spec, args.dvl_delay, *load_thrusters(VEHICLE), offset)]
    result = fit(params, data, args.window)
    current = np.concatenate([params.added_mass, params.linear_drag, params.quadratic_drag,
                              [params.net_weight], params.righting])
    print(f"{sum(s[0][-1] - s[0][0] for s in data):.0f} s of data, condition number {result.condition:.0f}")
    print(f"{'':22s}{'in yaml':>10s}{'fitted':>10s}{'std error':>11s}")
    for name, old, new, std in zip(NAMES, current, result.values, result.std):
        print(f"{name:22s}{old:10.3f}{new:10.3f}{std:11.3f}")
    print("misfit per axis (N, N m):", np.round(result.residual, 3))


if __name__ == "__main__":
    main()
