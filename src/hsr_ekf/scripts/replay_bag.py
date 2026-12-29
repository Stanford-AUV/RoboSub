"""Run the filter on a recorded bag and compare it with the filter that ran live.

  python3 src/hsr_ekf/scripts/replay_bag.py BAG
  python3 src/hsr_ekf/scripts/replay_bag.py BAG --set process_model=constant_velocity
  python3 src/hsr_ekf/scripts/replay_bag.py BAG --set "dvl_offset=[-0.125, 0.0, -0.13]"    # simulator's DVL
  python3 src/hsr_ekf/scripts/replay_bag.py BAG --drop /velocity 20 30    # DVL lost from 20 s to 30 s

Feeds the messages to the node's own callbacks, so it tests what runs on the vehicle.
Errors are against /odometry/ground_truth (simulator only). Without it, only the final
positions are printed. Writes nothing and publishes nothing.
The node's timer, which publishes when the IMU is silent, is not replayed.
"""
import argparse
import os

import numpy as np
import rclpy
import yaml
from bag import read
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation

from hsr_ekf.node import EkfNode, seconds

FILTER_YAML = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "config", "filter.yaml")
TRUTH, STOCK, LIVE = "/odometry/ground_truth", "/odometry/filtered", "/hsr_ekf/odometry/filtered"


def row(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    return [seconds(msg.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z]


def replay(path, overrides=None, drop=None):
    """Returns name -> array of rows for each odometry source, and the NIS list of each sensor."""
    with open(FILTER_YAML) as f:
        settings = yaml.safe_load(f)["/**"]["ros__parameters"]
    settings.update(overrides or {})
    node = EkfNode(parameter_overrides=[Parameter(k, value=v) for k, v in settings.items()])
    rows, nis = {TRUTH: [], STOCK: [], LIVE: [], "replay": []}, {name: [] for name in node.estimator.sensors}
    node.odom_pub.publish = lambda msg: rows["replay"].append(row(msg))
    node.accel_pub.publish = lambda msg: None
    start = None
    for topic, t, msg in read(path, [*node.inputs, TRUTH, STOCK, LIVE]):
        if topic in rows:
            rows[topic].append(row(msg))
            continue
        t = seconds(msg.header.stamp)
        start = t if start is None else start
        if drop and topic == drop[0] and drop[1] <= t - start < drop[2]:
            continue
        node.now = lambda: t
        node.estimator.nis.clear()
        node.inputs[topic][1](msg)
        for name, value in node.estimator.nis.items():
            nis[name].append(value)
    node.destroy_node()
    return {name: np.array(r) for name, r in rows.items() if r}, nis


def errors(truth, estimate):
    """RMS and final errors of an estimate against the truth, at the estimate's times."""
    t = estimate[:, 0]
    estimate = estimate[(t > truth[0, 0]) & (t < truth[-1, 0])]
    i = np.searchsorted(truth[:, 0], estimate[:, 0])
    f = ((estimate[:, 0] - truth[i - 1, 0]) / (truth[i, 0] - truth[i - 1, 0]))[:, None]
    near = np.where(f < 0.5, truth[i - 1], truth[i])
    position = estimate[:, 1:4] - ((1 - f) * truth[i - 1, 1:4] + f * truth[i, 1:4])
    turn = Rotation.from_quat(near[:, 4:8]).inv() * Rotation.from_quat(estimate[:, 4:8])

    def rms(e):
        return np.sqrt(np.mean(np.sum(e ** 2, axis=1)))

    return {"xy m": rms(position[:, :2]), "z m": rms(position[:, 2:]),
            "end xy m": np.linalg.norm(position[-1, :2]), "max xy m": np.linalg.norm(position[:, :2], axis=1).max(),
            "attitude deg": np.degrees(rms(turn.as_rotvec())),
            "v m/s": rms(estimate[:, 8:11] - near[:, 8:11]), "w rad/s": rms(estimate[:, 11:] - near[:, 11:])}


def value(text):
    try:
        return float(text)
    except ValueError:
        return yaml.safe_load(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="override filter.yaml")
    parser.add_argument("--drop", nargs=3, metavar=("TOPIC", "FROM", "TO"), help="ignore a topic for a while, s")
    args = parser.parse_args()
    drop = args.drop and (args.drop[0], float(args.drop[1]), float(args.drop[2]))
    overrides = {k: value(v) for k, v in (item.split("=", 1) for item in args.set)}

    rclpy.init()
    rows, nis = replay(args.bag, overrides, drop)
    truth = rows.pop(TRUTH, None)
    for name, r in rows.items():
        if truth is None:
            print(f"{name:28s} end position {np.round(r[-1, 1:4], 3)} m")
        else:
            print(f"{name:28s} " + "  ".join(f"{k} {v:.4f}" for k, v in errors(truth, r).items()))
    for name, values in nis.items():
        dim = 1 if name == "depth" else 3
        if values:
            print(f"NIS {name:9s} mean {np.mean(values):6.2f} (ideal {dim}), "
                  f"above the gate {100 * np.mean(np.array(values) > 25):.2f} %")


if __name__ == "__main__":
    main()
