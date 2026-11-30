#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Convert a NavSatFix into the /gnss/odom the localization node consumes.

Simulators and real receivers publish geodetic coordinates; the autonomy stack
works in a local ENU map frame. This node does the conversion with an
equirectangular projection about a datum, which is accurate to well under a
centimetre over the few hundred metres a field or warehouse spans.

The datum is either given as a parameter or taken from the first fix received,
which is what you want on real hardware where the datum is wherever you
powered up.

Used by both the Gazebo and the CARLA bridge, so the geodetic conversion lives
in exactly one place.
"""

import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus

WGS84_A = 6378137.0           # semi-major axis, m
WGS84_E2 = 6.69437999014e-3   # first eccentricity squared


def meters_per_degree(lat_deg):
    """Metres per degree of latitude and longitude at a given latitude."""
    lat = math.radians(lat_deg)
    s2 = math.sin(lat) ** 2
    denom = 1.0 - WGS84_E2 * s2
    # Meridional and transverse radii of curvature.
    m_radius = WGS84_A * (1.0 - WGS84_E2) / (denom ** 1.5)
    p_radius = WGS84_A / math.sqrt(denom)
    return (math.pi / 180.0) * m_radius, (math.pi / 180.0) * p_radius * math.cos(lat)


class GnssToOdom(Node):
    """Project geodetic fixes into a local ENU frame."""

    def __init__(self):
        super().__init__('gnss_to_odom')

        self.declare_parameter('datum_latitude', 0.0)
        self.declare_parameter('datum_longitude', 0.0)
        self.declare_parameter('use_first_fix_as_datum', True)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'gnss_link')
        # Fallback covariance when the fix reports none, in m^2.
        self.declare_parameter('default_variance', 0.0025)
        # x/y offset of the datum inside the map frame, so a GNSS origin can be
        # placed anywhere in the occupancy grid.
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', 0.0)

        self.datum_lat = self.get_parameter('datum_latitude').value
        self.datum_lon = self.get_parameter('datum_longitude').value
        self.use_first = self.get_parameter('use_first_fix_as_datum').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.default_var = float(self.get_parameter('default_variance').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)

        self.have_datum = not self.use_first and (
            self.datum_lat != 0.0 or self.datum_lon != 0.0)
        self.m_per_lat = 0.0
        self.m_per_lon = 0.0
        if self.have_datum:
            self._set_scales()

        self.pub = self.create_publisher(Odometry, 'gnss/odom', 10)
        self.sub = self.create_subscription(NavSatFix, 'gnss/fix', self.on_fix, 10)
        self.dropped = 0

        self.get_logger().info(
            'gnss_to_odom up: gnss/fix -> gnss/odom in frame '
            f'"{self.frame_id}"'
            + ('' if self.have_datum else ' (datum from first fix)'))

    def _set_scales(self):
        self.m_per_lat, self.m_per_lon = meters_per_degree(self.datum_lat)

    def on_fix(self, msg):
        """Project one fix, or drop it when there is no valid solution."""
        if msg.status.status == NavSatStatus.STATUS_NO_FIX:
            # A dropout must look like silence, not like a fix at the origin:
            # publishing (0,0) here would corrupt the EKF.
            self.dropped += 1
            if self.dropped % 50 == 1:
                self.get_logger().warn('GNSS reports no fix; not publishing odom')
            return
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return

        if not self.have_datum:
            self.datum_lat = msg.latitude
            self.datum_lon = msg.longitude
            self._set_scales()
            self.have_datum = True
            self.get_logger().info(
                f'datum set from first fix: {self.datum_lat:.7f}, '
                f'{self.datum_lon:.7f}')

        east = (msg.longitude - self.datum_lon) * self.m_per_lon + self.origin_x
        north = (msg.latitude - self.datum_lat) * self.m_per_lat + self.origin_y

        var = msg.position_covariance[0] if msg.position_covariance_type else 0.0
        if var <= 0.0 or not math.isfinite(var):
            var = self.default_var

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child_frame_id
        out.pose.pose.position.x = east
        out.pose.pose.position.y = north
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.w = 1.0
        out.pose.covariance[0] = var
        out.pose.covariance[7] = var
        out.pose.covariance[14] = var * 4.0
        # GNSS says nothing about orientation: mark it unobserved.
        out.pose.covariance[21] = 1e6
        out.pose.covariance[28] = 1e6
        out.pose.covariance[35] = 1e6
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GnssToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
