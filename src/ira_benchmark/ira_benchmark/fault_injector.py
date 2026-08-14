# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Command line fault injection, and scripted fault scenarios.

Manual use:

    ros2 run ira_benchmark fault_injector lidar_dropout on
    ros2 run ira_benchmark fault_injector wheel_slip on 0.7
    ros2 run ira_benchmark fault_injector teleport --x 8 --y 11 --theta 1.2
    ros2 run ira_benchmark fault_injector --scenario kidnapped

Scenario mode plays a timed sequence so a benchmark run is reproducible.
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node

from ira_interfaces.srv import InjectFault

# name -> list of (delay_seconds, fault, enable, value, x, y, theta)
SCENARIOS = {
    'lidar_dropout': [
        (10.0, 'lidar_dropout', True, 0.0, 0, 0, 0),
        (25.0, 'lidar_dropout', False, 0.0, 0, 0, 0),
    ],
    'kidnapped': [
        (15.0, 'teleport', True, 0.0, 9.0, 11.5, 1.2),
    ],
    'gnss_outage': [
        (12.0, 'gnss_dropout', True, 0.0, 0, 0, 0),
        (45.0, 'gnss_dropout', False, 0.0, 0, 0, 0),
    ],
    'wheel_slip': [
        (10.0, 'wheel_slip', True, 0.65, 0, 0, 0),
        (35.0, 'wheel_slip', False, 0.0, 0, 0, 0),
    ],
    'crowd': [
        (10.0, 'crowd', True, 18.0, 0, 0, 0),
        (40.0, 'crowd', False, 0.0, 0, 0, 0),
    ],
    'blocked_lane': [
        (12.0, 'block_lane', True, 3.0, 0, 0, 0),
    ],
    'moved_furniture': [
        (15.0, 'move_furniture', True, 0.0, 0, 0, 0),
    ],
    'sensor_degradation': [
        (10.0, 'sensor_noise', True, 6.0, 0, 0, 0),
        (30.0, 'sensor_noise', False, 0.0, 0, 0, 0),
    ],
    'compound': [
        (10.0, 'sensor_noise', True, 3.0, 0, 0, 0),
        (20.0, 'wheel_slip', True, 0.5, 0, 0, 0),
        (30.0, 'lidar_dropout', True, 0.0, 0, 0, 0),
        (40.0, 'lidar_dropout', False, 0.0, 0, 0, 0),
        (45.0, 'teleport', True, 0.0, 6.0, 12.0, -2.0),
        (60.0, 'wheel_slip', False, 0.0, 0, 0, 0),
        (60.0, 'sensor_noise', False, 0.0, 0, 0, 0),
    ],
}


class FaultInjector(Node):
    """Thin client around the simulator's /sim/inject_fault service."""

    def __init__(self):
        super().__init__('fault_injector')
        self.client = self.create_client(InjectFault, 'sim/inject_fault')

    def wait(self, timeout=15.0):
        """Block until the simulator's fault service appears."""
        if not self.client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(
                'sim/inject_fault not available -- is world_sim running?')
            return False
        return True

    def send(self, fault, enable=True, value=0.0, x=0.0, y=0.0, theta=0.0):
        """Send one fault request and log the simulator's reply."""
        req = InjectFault.Request()
        req.fault = fault
        req.enable = enable
        req.value = float(value)
        req.x = float(x)
        req.y = float(y)
        req.theta = float(theta)
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None:
            self.get_logger().error(f'no response for fault "{fault}"')
            return False
        res = future.result()
        self.get_logger().info(f'[{fault}] {res.message}')
        return res.success


def main(args=None):
    parser = argparse.ArgumentParser(description='Inject faults into the simulator.')
    parser.add_argument('fault', nargs='?', help='fault name')
    parser.add_argument('state', nargs='?', default='on', choices=['on', 'off'])
    parser.add_argument('value', nargs='?', default=0.0, type=float)
    parser.add_argument('--x', type=float, default=0.0)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--theta', type=float, default=0.0)
    parser.add_argument('--scenario', help='play a named scenario: '
                                           + ', '.join(sorted(SCENARIOS)))
    parsed, remaining = parser.parse_known_args()

    rclpy.init(args=args)
    node = FaultInjector()
    ok = True
    try:
        if not node.wait():
            ok = False
        elif parsed.scenario:
            if parsed.scenario not in SCENARIOS:
                node.get_logger().error(
                    f'unknown scenario "{parsed.scenario}"; '
                    f'choose from {sorted(SCENARIOS)}')
                ok = False
            else:
                steps = SCENARIOS[parsed.scenario]
                node.get_logger().info(
                    f'playing scenario "{parsed.scenario}" ({len(steps)} steps)')
                start = time.time()
                for delay, fault, enable, value, x, y, theta in steps:
                    wait_for = delay - (time.time() - start)
                    if wait_for > 0:
                        time.sleep(wait_for)
                    node.send(fault, enable, value, x, y, theta)
                node.get_logger().info('scenario complete')
        elif parsed.fault:
            node.send(
                parsed.fault, parsed.state == 'on', parsed.value,
                parsed.x, parsed.y, parsed.theta)
        else:
            parser.print_help()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
