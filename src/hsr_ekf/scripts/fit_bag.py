"""Fit the vehicle's hydrodynamic coefficients to a recorded bag.

  python3 src/hsr_ekf/scripts/fit_bag.py BAG [--from 10 --to 90]

Needs /thrusts, /velocity, /imu/orientation and /imu/angular_velocity, from a run that
moves on every axis at several speeds. Uses the raw DVL and gyro, not a filter's output, so
no filter's assumptions leak into the result. Compare each value with its standard error
before copying it to config/vehicle_model.yaml.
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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--from", dest="start", type=float, default=0.0, help="s after the start of the bag")
    parser.add_argument("--to", dest="end", type=float, default=np.inf)
    parser.add_argument("--window", type=float, default=1.0, help="integration window, s")
    args = parser.parse_args()

    thrusts, dvl, gyro, attitude = load(args.bag)
    first = max(r[0, 0] for r in (thrusts, dvl, gyro, attitude))
    last = min(r[-1, 0] for r in (dvl, gyro, attitude))
    t = np.arange(first + args.start, min(last, first + args.end), 0.01)

    B, limits = load_thrusters(VEHICLE)
    with open(os.path.join(CONFIG, "filter.yaml")) as f:
        offset = yaml.safe_load(f)["/**"]["ros__parameters"]["dvl_offset"]
    w = np.column_stack([np.interp(t, gyro[:, 0], gyro[:, i]) for i in (1, 2, 3)])
    v = np.column_stack([np.interp(t, dvl[:, 0], dvl[:, i]) for i in (1, 2, 3)]) - np.cross(w, offset)
    tau = np.clip(held(t, thrusts), *limits) @ B.T

    params = load_params(VEHICLE)
    result = fit(params, t, held(t, attitude), np.hstack([v, w]), tau, args.window)
    current = np.concatenate([params.added_mass, params.linear_drag, params.quadratic_drag,
                              [params.net_weight], params.righting])
    print(f"{t[-1] - t[0]:.0f} s of data, condition number {result.condition:.0f}")
    print(f"{'':22s}{'in yaml':>10s}{'fitted':>10s}{'std error':>11s}")
    for name, old, new, std in zip(NAMES, current, result.values, result.std):
        print(f"{name:22s}{old:10.3f}{new:10.3f}{std:11.3f}")
    print("misfit per axis (N, N m):", np.round(result.residual, 3))


if __name__ == "__main__":
    main()
