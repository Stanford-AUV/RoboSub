"""The ROS side: real messages in, odometry out. Skipped where ROS is not installed."""
import os

import numpy as np
import pytest
import yaml
from conftest import HERE

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("msgs.msg")

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped  # noqa: E402
from msgs.msg import ThrustsStamped  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

from hsr_ekf.node import EkfNode, seconds  # noqa: E402
from hsr_ekf.quaternions import quat_exp  # noqa: E402

T0 = 100.0


@pytest.fixture
def node():
    rclpy.init()
    with open(os.path.join(HERE, "..", "config", "filter.yaml")) as f:
        settings = yaml.safe_load(f)["/**"]["ros__parameters"]
    settings["publish_tf"] = True
    node = EkfNode(parameter_overrides=[Parameter(k, value=v) for k, v in settings.items()])
    node.sent = []
    node.odom_pub.publish = node.sent.append
    node.now = lambda: T0
    yield node
    node.destroy_node()
    rclpy.shutdown()


def stamped(msg, t):
    msg.header.stamp = Time(nanoseconds=round(t * 1e9)).to_msg()
    return msg


def attitude(t, rotvec=(0, 0, 0)):
    msg = stamped(Imu(), t)
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = quat_exp(rotvec).tolist()
    msg.orientation_covariance = [1e-5, 0.0, 0.0, 0.0, 1e-5, 0.0, 0.0, 0.0, 0.05]
    return msg


def test_starts_at_the_first_attitude_and_keeps_its_time_stamp(node):
    node.on_dvl(stamped(TwistWithCovarianceStamped(), T0))
    node.on_thrusts(stamped(ThrustsStamped(thrusts=[0.0] * 8), T0))
    assert not node.sent
    node.on_attitude(attitude(T0, (0, 0, 1.0)))
    odom = node.sent[-1]
    assert (odom.header.frame_id, odom.child_frame_id) == ("odom", "base_link")
    assert np.isclose(seconds(odom.header.stamp), T0)
    assert np.isclose(2 * np.arctan2(odom.pose.pose.orientation.z, odom.pose.pose.orientation.w), 1.0)


def test_depth_and_dvl_move_the_estimate(node):
    depth, dvl = PoseWithCovarianceStamped(), TwistWithCovarianceStamped()
    depth.pose.pose.position.z = -1.0
    depth.pose.covariance[14] = 0.001
    dvl.twist.twist.linear.x = 0.3
    dvl.twist.covariance[0] = dvl.twist.covariance[7] = dvl.twist.covariance[14] = 0.0  # as if err = 0
    node.on_attitude(attitude(T0))
    for i in range(1, 100):
        t = T0 + 0.01 * i
        node.on_depth(stamped(depth, t))
        node.on_dvl(stamped(dvl, t))
        node.on_attitude(attitude(t))
    pose, twist = node.sent[-1].pose.pose, node.sent[-1].twist.twist
    assert abs(pose.position.z + 1.0) < 0.05 and abs(twist.linear.x - 0.3) < 0.05
    assert abs(pose.position.x - 0.3 * 0.99) < 0.1


def test_attitude_covariance_is_published_about_world_axes(node):
    """Heading is the loose direction, also when the nose points down."""
    for i in range(50):
        node.on_attitude(attitude(T0 + 0.01 * i, (0, np.pi / 2, 0)))
    variance = np.array(node.sent[-1].pose.covariance).reshape(6, 6).diagonal()
    assert variance[5] > 10 * max(variance[3], variance[4])


def test_set_pose_moves_the_filter_there_at_rest(node):
    node.on_attitude(attitude(T0))
    msg = stamped(PoseWithCovarianceStamped(), T0)
    msg.pose.pose.position.x, msg.pose.pose.orientation.w = 5.0, 1.0
    node.on_set_pose(msg)
    node.on_attitude(attitude(T0 + 0.01))
    assert abs(node.sent[-1].pose.pose.position.x - 5.0) < 0.01


def test_malformed_messages_are_ignored(node):
    node.on_attitude(attitude(T0))
    node.on_set_pose(stamped(PoseWithCovarianceStamped(), T0))  # zero quaternion
    msg = stamped(PoseWithCovarianceStamped(), T0)
    msg.pose.pose.orientation.w, msg.pose.pose.position.x = 1.0, float("nan")
    node.on_set_pose(msg)
    node.on_thrusts(stamped(ThrustsStamped(thrusts=[1.0, 2.0]), T0))
    node.on_attitude(attitude(T0 + 0.01))
    assert np.all(np.isfinite(node.sent[-1].pose.covariance)) and node.sent[-1].pose.pose.position.x == 0


def test_keeps_publishing_when_the_imu_stops(node):
    node.on_attitude(attitude(T0))
    node.on_timer()
    assert len(node.sent) == 1
    node.now = lambda: T0 + 0.2
    node.on_timer()
    assert len(node.sent) == 2 and np.isclose(seconds(node.sent[-1].header.stamp), T0 + 0.2)
