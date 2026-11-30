#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Adapt carla_ros_bridge topics onto this stack's simulator contract.

CARLA is used here for one job the other two simulators cannot do: outdoor
perception degradation with real weather and lighting -- rain, fog, dusk,
sun glare -- against which the localization health supervisor is evaluated.

carla-ros-bridge publishes its own topic names and types, and a 3D LiDAR
rather than a 2D scan. This node is the only place that knows the difference:

    /carla/<role>/lidar          PointCloud2  ->  /scan        LaserScan
    /carla/<role>/imu            Imu          ->  /imu         Imu
    /carla/<role>/odometry       Odometry     ->  /odom        Odometry (+TF)
    /carla/<role>/gnss           NavSatFix    ->  /gnss/fix    NavSatFix
                                                  (gnss_to_odom does the rest)

The point-cloud reduction keeps a tight height band around the sensor plane,
which is the standard way to drive a 2D stack from a 3D sensor and matches
what pointcloud_to_laserscan does -- implemented here so the package has one
fewer hard dependency.
"""

import math
import struct
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, NavSatFix, PointCloud2
from tf2_ros import TransformBroadcaster


def read_xyz(cloud):
    """Yield (x, y, z) from a PointCloud2 without importing point_cloud2.

    Only the x/y/z float32 fields are needed, so the offsets are read
    directly. This keeps the node free of the sensor_msgs_py dependency.
    """
    offs = {f.name: f.offset for f in cloud.fields if f.name in ('x', 'y', 'z')}
    if len(offs) < 3:
        return
    step = cloud.point_step
    data = cloud.data
    fmt = '<f'
    n = len(data) // step if step else 0
    ox, oy, oz = offs['x'], offs['y'], offs['z']
    for i in range(n):
        base = i * step
        try:
            x = struct.unpack_from(fmt, data, base + ox)[0]
            y = struct.unpack_from(fmt, data, base + oy)[0]
            z = struct.unpack_from(fmt, data, base + oz)[0]
        except struct.error:
            return
        yield x, y, z


def cloud_to_scan(points, beams, angle_min, angle_increment,
                  range_min, range_max, z_min, z_max):
    """Reduce 3D points to a 2D range array, nearest return per bearing."""
    ranges = [float('inf')] * beams
    for x, y, z in points:
        if not (z_min <= z <= z_max):
            continue
        r = math.hypot(x, y)
        if r < range_min or r > range_max:
            continue
        bearing = math.atan2(y, x)
        idx = int(round((bearing - angle_min) / angle_increment))
        if 0 <= idx < beams and r < ranges[idx]:
            ranges[idx] = r
    return ranges


class CarlaBridge(Node):
    """Translate CARLA's ROS topics into the contract the stack expects."""

    def __init__(self):
        super().__init__('carla_bridge')

        self.declare_parameter('role_name', 'ego_vehicle')
        self.declare_parameter('scan_beams', 360)
        self.declare_parameter('range_min', 0.3)
        self.declare_parameter('range_max', 50.0)
        # Height band around the sensor plane kept for the 2D reduction.
        self.declare_parameter('z_min', -0.35)
        self.declare_parameter('z_max', 0.35)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('scan_frame', 'base_scan')
        self.declare_parameter('imu_frame', 'imu_link')

        role = self.get_parameter('role_name').value
        self.beams = int(self.get_parameter('scan_beams').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.z_min = float(self.get_parameter('z_min').value)
        self.z_max = float(self.get_parameter('z_max').value)
        self.publish_tf = bool(self.get_parameter('publish_odom_tf').value)
        self.scan_frame = self.get_parameter('scan_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value

        self.angle_min = -math.pi
        self.angle_increment = 2.0 * math.pi / self.beams

        sensor_qos = QoSProfile(depth=5)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.pub_scan = self.create_publisher(LaserScan, 'scan', sensor_qos)
        self.pub_imu = self.create_publisher(Imu, 'imu', 20)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 20)
        self.pub_fix = self.create_publisher(NavSatFix, 'gnss/fix', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        base = f'/carla/{role}'
        self.create_subscription(
            PointCloud2, f'{base}/lidar', self.on_cloud, sensor_qos)
        self.create_subscription(Imu, f'{base}/imu', self.on_imu, 20)
        self.create_subscription(Odometry, f'{base}/odometry', self.on_odom, 20)
        self.create_subscription(NavSatFix, f'{base}/gnss', self.on_fix, 10)

        self.clouds = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'carla_bridge up: {base}/* -> scan, imu, odom, gnss/fix '
            f'({self.beams} beams, z in [{self.z_min}, {self.z_max}] m)')

    def report(self):
        """Say plainly if CARLA is not actually sending anything."""
        if self.clouds == 0:
            self.get_logger().warn(
                'no point clouds received yet -- is carla_ros_bridge running '
                'and is role_name correct?')

    def on_cloud(self, msg):
        self.clouds += 1
        ranges = cloud_to_scan(
            read_xyz(msg), self.beams, self.angle_min, self.angle_increment,
            self.range_min, self.range_max, self.z_min, self.z_max)

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_min + self.angle_increment * (self.beams - 1)
        scan.angle_increment = self.angle_increment
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = [float(r) for r in ranges]
        self.pub_scan.publish(scan)

    def on_imu(self, msg):
        msg.header.frame_id = self.imu_frame
        self.pub_imu.publish(msg)

    def on_odom(self, msg):
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        self.pub_odom.publish(msg)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = 0.0
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)

    def on_fix(self, msg):
        self.pub_fix.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CarlaBridge()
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
