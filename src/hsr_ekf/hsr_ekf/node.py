"""ROS 2 node: sensor topics and /thrusts in, odometry out.

Publishes right after each IMU attitude (about 100 Hz), which keeps the latency to one
filter update. If the IMU goes quiet, a timer keeps publishing the prediction.
"""
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (AccelWithCovarianceStamped, PoseWithCovarianceStamped, TransformStamped,
                               TwistWithCovarianceStamped, Vector3Stamped)
from msgs.msg import ThrustsStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from .dynamics import load_params, load_thrusters
from .estimator import Estimator
from .measurements import Depth, Dvl, Gyro, ImuAttitude
from .process import ConstantVelocityModel, HydroModel
from .quaternions import quat_to_R

IMU_SILENCE = 0.1    # s without an attitude before the timer publishes instead
GYRO_PERIOD = 0.009  # s; the driver sends 400 Hz, about 100 Hz is used


def xyz(v):
    return np.array([v.x, v.y, v.z])


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class EkfNode(Node):
    def __init__(self, **kwargs):
        super().__init__("hsr_ekf", automatically_declare_parameters_from_overrides=True, **kwargs)

        def param(name):
            return self.get_parameter(name).value

        vehicle = os.path.join(get_package_share_directory("hsr_ekf"), "vehicle_model.yaml")
        noise = param("accel_noise"), param("ang_accel_noise"), param("attitude_noise")
        process = {"hydro": lambda: HydroModel(load_params(vehicle), *noise),
                   "constant_velocity": lambda: ConstantVelocityModel(*noise)}[param("process_model")]()
        sensors = {"attitude": ImuAttitude(), "gyro": Gyro(), "dvl": Dvl(param("dvl_offset")),
                   "depth": Depth(param("depth_offset"))}
        self.estimator = Estimator(process, sensors, *load_thrusters(vehicle), param("initial_std"))

        self.min_dvl_variance = param("min_dvl_variance")
        self.min_depth_variance = param("min_depth_variance")
        self.gyro_variance = np.full(3, param("gyro_variance"))
        self.last_gyro = self.last_attitude = -np.inf

        self.odom_pub = self.create_publisher(Odometry, "odometry/filtered", 10)
        self.accel_pub = self.create_publisher(AccelWithCovarianceStamped, "accel/filtered", 10)
        self.tf = TransformBroadcaster(self) if param("publish_tf") else None

        self.inputs = {"/imu/orientation": (Imu, self.on_attitude),
                       "/imu/angular_velocity": (Vector3Stamped, self.on_gyro),
                       "/velocity": (TwistWithCovarianceStamped, self.on_dvl),
                       "/position": (PoseWithCovarianceStamped, self.on_depth),
                       "/thrusts": (ThrustsStamped, self.on_thrusts),
                       "/set_pose": (PoseWithCovarianceStamped, self.on_set_pose)}
        for topic, (msg_type, callback) in self.inputs.items():
            self.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)
        self.create_timer(0.02, self.on_timer)

    def measure(self, name, stamp, z, variance):
        if self.estimator.ekf and not self.estimator.measure(name, seconds(stamp), z, variance):
            self.get_logger().warn(f"{name} reading not used", throttle_duration_sec=2.0)

    def on_attitude(self, msg):
        q = msg.orientation
        q = np.array([q.x, q.y, q.z, q.w])
        if self.estimator.ekf is None:
            self.estimator.reset(seconds(msg.header.stamp), np.zeros(3), q)
        self.measure("attitude", msg.header.stamp, q, np.array(msg.orientation_covariance)[::4])
        self.last_attitude = self.now()
        self.publish()

    def on_gyro(self, msg):
        t = seconds(msg.header.stamp)
        if 0 <= t - self.last_gyro < GYRO_PERIOD:
            return
        self.last_gyro = t
        self.measure("gyro", msg.header.stamp, xyz(msg.vector), self.gyro_variance)

    def on_dvl(self, msg):
        variance = np.maximum(np.array(msg.twist.covariance)[[0, 7, 14]], self.min_dvl_variance)
        self.measure("dvl", msg.header.stamp, xyz(msg.twist.twist.linear), variance)

    def on_depth(self, msg):
        variance = max(msg.pose.covariance[14], self.min_depth_variance)
        self.measure("depth", msg.header.stamp, msg.pose.pose.position.z, variance)

    def on_thrusts(self, msg):
        if not self.estimator.set_thrusts(seconds(msg.header.stamp), np.array(msg.thrusts)):
            self.get_logger().warn("thrusts not used", throttle_duration_sec=2.0)

    def on_set_pose(self, msg):
        q = msg.pose.pose.orientation
        q, p = np.array([q.x, q.y, q.z, q.w]), xyz(msg.pose.pose.position)
        cov = np.array(msg.pose.covariance).reshape(6, 6)
        if not np.any(q) or not np.all(np.isfinite([*q, *p, *cov.ravel()])):
            self.get_logger().error("ignored a /set_pose without a valid pose")
            return
        T = world_axes(q)
        self.estimator.reset(self.now(), p, q, T.T @ cov @ T + 1e-6 * np.eye(6))

    def on_timer(self):
        if self.estimator.ekf and self.now() - self.last_attitude > IMU_SILENCE:
            self.get_logger().warn("no IMU attitude; publishing the prediction", throttle_duration_sec=2.0)
            self.estimator.predict_to(self.now())
            self.publish()

    def now(self):
        return 1e-9 * self.get_clock().now().nanoseconds

    def publish(self):
        x, P = self.estimator.ekf.x.tolist(), self.estimator.ekf.P
        T = world_axes(x[3:7])

        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=round(1e9 * self.estimator.time)).to_msg()
        odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
        pose, twist = odom.pose.pose, odom.twist.twist
        pose.position.x, pose.position.y, pose.position.z = x[:3]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = x[3:7]
        twist.linear.x, twist.linear.y, twist.linear.z = x[7:10]
        twist.angular.x, twist.angular.y, twist.angular.z = x[10:]
        odom.pose.covariance = (T @ P[:6, :6] @ T.T).ravel()
        odom.twist.covariance = P[6:, 6:].ravel()
        self.odom_pub.publish(odom)

        accel = AccelWithCovarianceStamped()
        accel.header.stamp, accel.header.frame_id = odom.header.stamp, "base_link"
        a = self.estimator.acceleration().tolist()
        linear, angular = accel.accel.accel.linear, accel.accel.accel.angular
        linear.x, linear.y, linear.z = a[:3]
        angular.x, angular.y, angular.z = a[3:]
        self.accel_pub.publish(accel)

        if self.tf:
            tf = TransformStamped(header=odom.header, child_frame_id="base_link")
            t = tf.transform.translation
            t.x, t.y, t.z = x[:3]
            tf.transform.rotation = pose.orientation
            self.tf.sendTransform(tf)


def world_axes(q):
    """Turns a [position, attitude] error from the filter's axes to ROS's: attitude about world axes."""
    T = np.eye(6)
    T[3:, 3:] = quat_to_R(q)
    return T


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
