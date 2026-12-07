#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Complete the simulator contract on the ROS side of Isaac Sim.

Isaac Sim publishes /scan, /imu, /clock and an EXACT chassis pose on
/isaac/odom. Three things are still missing before the autonomy stack sees
the interface it expects, and this node supplies all three:

  /ground_truth  the exact pose, for the benchmark only
  /odom + TF     the same pose with wheel-odometry error applied
  /gnss/fix      a geodetic fix derived from the pose (agriculture)

The noise matters. A simulator that hands the stack a perfect pose leaves
localization with nothing to estimate, and the health supervisor nothing to
supervise -- every run would look flawless for the wrong reason. The error
model here is the same one ira_sim applies: per-step Gaussian error on the
travelled distance and the heading change, integrated, so it accumulates as
drift rather than jitter. A slip factor can be applied on top to
over-report distance the way wheels do on a wet floor.

/gnss/fix is converted to /gnss/odom by ira_localization/gnss_to_odom.py --
the same geodetic code the Gazebo and CARLA paths use.
"""

import math
import random
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def meters_per_degree(lat_deg):
    """Metres per degree of latitude and longitude at a given latitude."""
    lat = math.radians(lat_deg)
    denom = 1.0 - WGS84_E2 * math.sin(lat) ** 2
    m_radius = WGS84_A * (1.0 - WGS84_E2) / (denom ** 1.5)
    p_radius = WGS84_A / math.sqrt(denom)
    return ((math.pi / 180.0) * m_radius,
            (math.pi / 180.0) * p_radius * math.cos(lat))


class IsaacBridge(Node):
    """Derive ground truth, noisy odometry and a GNSS fix from Isaac's pose."""

    def __init__(self):
        super().__init__('isaac_bridge')

        self.declare_parameter('odom_noise_linear', 0.03)
        self.declare_parameter('odom_noise_angular', 0.03)
        self.declare_parameter('wheel_slip', 0.0)
        self.declare_parameter('publish_gnss', False)
        self.declare_parameter('gnss_noise', 0.04)
        self.declare_parameter('gnss_rate_divisor', 2)
        self.declare_parameter('datum_latitude', 46.2276)
        self.declare_parameter('datum_longitude', 2.2137)
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', 0.0)
        self.declare_parameter('seed', 0)

        self.nl = float(self.get_parameter('odom_noise_linear').value)
        self.na = float(self.get_parameter('odom_noise_angular').value)
        self.slip = float(self.get_parameter('wheel_slip').value)
        self.do_gnss = bool(self.get_parameter('publish_gnss').value)
        self.gnss_noise = float(self.get_parameter('gnss_noise').value)
        self.gnss_div = max(1, int(self.get_parameter('gnss_rate_divisor').value))
        self.datum_lat = float(self.get_parameter('datum_latitude').value)
        self.datum_lon = float(self.get_parameter('datum_longitude').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.m_per_lat, self.m_per_lon = meters_per_degree(self.datum_lat)

        self.rng = random.Random(int(self.get_parameter('seed').value))

        # Dead-reckoned pose: starts at the truth and drifts away from it.
        self.odom_x = None
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.prev_truth = None
        self.count = 0

        reliable = QoSProfile(depth=20)
        reliable.reliability = ReliabilityPolicy.RELIABLE

        self.pub_truth = self.create_publisher(Odometry, 'ground_truth', reliable)
        self.pub_odom = self.create_publisher(Odometry, 'odom', reliable)
        self.pub_fix = self.create_publisher(NavSatFix, 'gnss/fix', 10)
        self.tf = TransformBroadcaster(self)

        self.create_subscription(Odometry, 'isaac/odom', self.on_pose, reliable)

        self.create_timer(10.0, self._report)
        self.get_logger().info(
            'isaac_bridge up: /isaac/odom -> /ground_truth, /odom (+noise '
            f'{self.nl} m, {self.na} rad) + TF'
            + (', /gnss/fix' if self.do_gnss else ''))

    def _report(self):
        if self.count == 0:
            self.get_logger().warn(
                'nothing on /isaac/odom yet -- is isaac_sim_app.py running '
                'with the same ROS_DOMAIN_ID?')

    def on_pose(self, msg):
        self.count += 1
        tx = msg.pose.pose.position.x
        ty = msg.pose.pose.position.y
        tyaw = yaw_from_quat(msg.pose.pose.orientation)

        # ---- ground truth: exact, benchmark only ----
        truth = Odometry()
        truth.header.stamp = msg.header.stamp
        truth.header.frame_id = 'map'
        truth.child_frame_id = 'base_link'
        truth.pose.pose = msg.pose.pose
        truth.twist = msg.twist
        self.pub_truth.publish(truth)

        # ---- noisy odometry ----
        if self.odom_x is None:
            self.odom_x, self.odom_y, self.odom_yaw = tx, ty, tyaw
            self.prev_truth = (tx, ty, tyaw)
        else:
            px, py, pyaw = self.prev_truth
            dist = math.hypot(tx - px, ty - py)
            dyaw = wrap(tyaw - pyaw)
            # Direction of travel, so reversing is handled correctly.
            if dist > 1e-9:
                heading = math.atan2(ty - py, tx - px)
                if abs(wrap(heading - pyaw)) > math.pi / 2.0:
                    dist = -dist

            # Slip makes the wheels over-report: odometry sees more motion
            # than happened, which is what corrupts a coverage map.
            reported = dist / max(1e-3, 1.0 - self.slip)
            reported += self.rng.gauss(0.0, self.nl * max(abs(dist), 1e-3))
            noisy_dyaw = dyaw + self.rng.gauss(
                0.0, self.na * max(abs(dyaw), 1e-3))

            self.odom_yaw = wrap(self.odom_yaw + noisy_dyaw)
            self.odom_x += reported * math.cos(self.odom_yaw)
            self.odom_y += reported * math.sin(self.odom_yaw)
            self.prev_truth = (tx, ty, tyaw)

        qx, qy, qz, qw = quat_from_yaw(self.odom_yaw)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = self.nl * self.nl
        odom.pose.covariance[7] = self.nl * self.nl
        odom.pose.covariance[35] = self.na * self.na
        odom.twist = msg.twist
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.odom_x
        t.transform.translation.y = self.odom_y
        t.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(t)

        # ---- GNSS from the true pose ----
        if self.do_gnss and self.count % self.gnss_div == 0:
            east = tx - self.origin_x + self.rng.gauss(0.0, self.gnss_noise)
            north = ty - self.origin_y + self.rng.gauss(0.0, self.gnss_noise)
            fix = NavSatFix()
            fix.header.stamp = msg.header.stamp
            fix.header.frame_id = 'gnss_link'
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS
            fix.latitude = self.datum_lat + north / self.m_per_lat
            fix.longitude = self.datum_lon + east / self.m_per_lon
            fix.altitude = 0.0
            var = self.gnss_noise * self.gnss_noise
            fix.position_covariance = [var, 0.0, 0.0,
                                       0.0, var, 0.0,
                                       0.0, 0.0, var * 4.0]
            fix.position_covariance_type = \
                NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.pub_fix.publish(fix)


def main(args=None):
    rclpy.init(args=args)
    node = IsaacBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
