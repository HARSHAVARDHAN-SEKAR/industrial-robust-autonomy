# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Collect live autonomy metrics and write them to CSV/JSON.

Subscribes to ground truth and the estimated pose to compute absolute
trajectory error, and to the mission/health topics for the operational
metrics that actually decide whether a cleaning robot is deployable:
coverage, interventions, recoveries and time spent degraded.
"""

import json
import math
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from std_msgs.msg import String, UInt32

from ira_interfaces.msg import LocalizationHealth, MissionStatus


def yaw_from_quat(q):
    """Extract the yaw angle from a quaternion message."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    """Wrap an angle into [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class MetricsCollector(Node):
    """Accumulates per-run metrics and flushes them to disk on shutdown."""

    def __init__(self):
        super().__init__('metrics_collector')

        self.declare_parameter('results_dir', os.path.join(os.getcwd(), 'results'))
        self.declare_parameter('profile', 'cleaning')
        self.declare_parameter('mode', 'adaptive')
        self.declare_parameter('run_label', '')
        self.declare_parameter('sample_period', 0.5)

        self.results_dir = self.get_parameter('results_dir').value
        self.profile = self.get_parameter('profile').value
        self.mode = self.get_parameter('mode').value
        label = self.get_parameter('run_label').value or self.profile
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
        self.run_id = f'{label}_{self.mode}_{stamp}'
        os.makedirs(self.results_dir, exist_ok=True)

        self.truth = None
        self.estimate = None
        self.errors = []
        self.heading_errors = []
        self.samples = []

        self.health_score = 1.0
        self.health_state = 0
        self.state_seconds = {}
        self.degraded_seconds = 0.0
        self.stopped_seconds = 0.0

        self.mission = None
        self.weather = ''
        self.weather_seconds = {}
        self.loop_closures = 0
        self.max_coverage = 0.0
        self.collisions = 0.0

        best_effort = QoSProfile(depth=20)
        best_effort.reliability = ReliabilityPolicy.RELIABLE

        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 20)
        self.create_subscription(
            PoseWithCovarianceStamped, 'localization/pose', self.on_pose, best_effort)
        self.create_subscription(
            LocalizationHealth, 'localization/health', self.on_health, best_effort)
        self.create_subscription(
            MissionStatus, 'mission/status', self.on_mission, best_effort)
        # Present only on the CARLA path; absent elsewhere, which is fine.
        self.create_subscription(String, 'carla/weather', self.on_weather, 10)
        # Present only when the pose-graph back end is running.
        self.create_subscription(
            UInt32, 'slam/loop_closures', self.on_loops, 10)

        self.period = float(self.get_parameter('sample_period').value)
        self.create_timer(self.period, self.sample)

        self.get_logger().info(
            f'metrics_collector recording run "{self.run_id}" into {self.results_dir}')

    # ------------------------------------------------------------ callbacks
    def on_truth(self, msg):
        self.truth = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quat(msg.pose.pose.orientation),
        )
        # The simulator piggy-backs its own bookkeeping in the covariance block.
        self.collisions = msg.pose.covariance[1]

    def on_pose(self, msg):
        self.estimate = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quat(msg.pose.pose.orientation),
        )

    def on_health(self, msg):
        self.health_score = msg.score
        self.health_state = msg.state

    def on_mission(self, msg):
        self.mission = msg
        self.max_coverage = max(self.max_coverage, msg.coverage_percent)

    def on_weather(self, msg):
        self.weather = msg.data

    def on_loops(self, msg):
        self.loop_closures = int(msg.data)

    # --------------------------------------------------------------- sample
    def sample(self):
        if self.truth is None or self.estimate is None:
            return

        dx = self.estimate[0] - self.truth[0]
        dy = self.estimate[1] - self.truth[1]
        err = math.hypot(dx, dy)
        herr = abs(wrap(self.estimate[2] - self.truth[2]))
        self.errors.append(err)
        self.heading_errors.append(herr)

        if self.weather:
            self.weather_seconds[self.weather] = (
                self.weather_seconds.get(self.weather, 0.0) + self.period)

        name = f'state_{self.health_state}'
        self.state_seconds[name] = self.state_seconds.get(name, 0.0) + self.period
        if self.health_state >= LocalizationHealth.STATE_DEGRADED:
            self.degraded_seconds += self.period
        if self.health_state >= LocalizationHealth.STATE_CRITICAL:
            self.stopped_seconds += self.period

        m = self.mission
        self.samples.append({
            't': self.get_clock().now().nanoseconds * 1e-9,
            'truth_x': self.truth[0], 'truth_y': self.truth[1],
            'est_x': self.estimate[0], 'est_y': self.estimate[1],
            'position_error': err,
            'heading_error': herr,
            'health_score': self.health_score,
            'health_state': self.health_state,
            'coverage_percent': m.coverage_percent if m else 0.0,
            'battery': m.battery if m else 0.0,
            'mission_state': m.state_name if m else '',
            'loop_closures': self.loop_closures,
            'weather': self.weather,
        })

    # -------------------------------------------------------------- summary
    def summary(self):
        n = len(self.errors)
        rmse = math.sqrt(sum(e * e for e in self.errors) / n) if n else 0.0
        mean = sum(self.errors) / n if n else 0.0
        p95 = 0.0
        if n:
            ordered = sorted(self.errors)
            p95 = ordered[min(n - 1, int(0.95 * n))]
        hrmse = (
            math.sqrt(sum(e * e for e in self.heading_errors) / n) if n else 0.0)
        m = self.mission
        return {
            'run_id': self.run_id,
            'profile': self.profile,
            'mode': self.mode,
            'samples': n,
            'ate_rmse_m': round(rmse, 4),
            'ate_mean_m': round(mean, 4),
            'ate_p95_m': round(p95, 4),
            'ate_max_m': round(max(self.errors), 4) if n else 0.0,
            'heading_rmse_rad': round(hrmse, 4),
            'final_coverage_percent': round(
                m.coverage_percent if m else self.max_coverage, 2),
            'missed_percent': round(m.missed_percent, 2) if m else 0.0,
            'overlap_percent': round(m.overlap_percent, 2) if m else 0.0,
            'distance_travelled_m': round(m.distance_travelled, 2) if m else 0.0,
            'mission_seconds': round(m.elapsed_seconds, 1) if m else 0.0,
            'relocalizations': int(m.relocalizations) if m else 0,
            'interventions': int(m.interventions) if m else 0,
            'recoveries': int(m.recoveries) if m else 0,
            'dock_cycles': int(m.dock_cycles) if m else 0,
            'lanes_blocked': int(m.lanes_blocked) if m else 0,
            'collisions': int(self.collisions),
            'loop_closures': self.loop_closures,
            'weather_seconds': {k: round(v, 1)
                                for k, v in sorted(self.weather_seconds.items())},
            'seconds_degraded': round(self.degraded_seconds, 1),
            'seconds_stopped_by_health': round(self.stopped_seconds, 1),
            'final_mission_state': m.state_name if m else 'UNKNOWN',
            'mission_completed': bool(m and m.state == MissionStatus.STATE_COMPLETE),
        }

    def flush(self):
        summary = self.summary()

        json_path = os.path.join(self.results_dir, f'{self.run_id}.json')
        with open(json_path, 'w') as handle:
            json.dump(summary, handle, indent=2)

        csv_path = os.path.join(self.results_dir, f'{self.run_id}_timeseries.csv')
        if self.samples:
            keys = list(self.samples[0].keys())
            with open(csv_path, 'w') as handle:
                handle.write(','.join(keys) + '\n')
                for row in self.samples:
                    handle.write(
                        ','.join(str(row[k]) for k in keys) + '\n')

        self.get_logger().info('=' * 62)
        self.get_logger().info(f'RUN SUMMARY  {self.run_id}')
        for key, value in summary.items():
            self.get_logger().info(f'  {key:<28} {value}')
        self.get_logger().info(f'written: {json_path}')
        self.get_logger().info('=' * 62)


def main(args=None):
    rclpy.init(args=args)
    node = MetricsCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        # rclpy can raise from spin during SIGINT teardown when a message is
        # taken as the context is being destroyed ("Unable to convert call
        # argument to Python object"). The run is over and metrics are flushed
        # in `finally`, so this is a benign shutdown race, not a failure -- it
        # should not leave the process with a non-zero exit code.
        node.get_logger().debug(f'ignored shutdown-time spin error: {exc}')
    finally:
        node.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
