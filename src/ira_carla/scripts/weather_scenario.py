#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Drive CARLA weather and lighting, and publish what is currently applied.

This is why CARLA is in this project. Gazebo gives geometry and ira_sim gives
exact, reproducible faults, but neither can degrade perception the way real
weather does: rain scattering LiDAR returns, fog cutting range, low sun
washing out a camera.

The scenario plays a timed sequence of weather states and publishes the active
one on /carla/weather, so a benchmark run can correlate the localization
health score against the conditions that caused it rather than against a
synthetic fault flag.

    ros2 run ira_carla weather_scenario.py --ros-args -p scenario:=storm_rolls_in

Weather presets are (cloudiness, precipitation, deposits, wind, sun_azimuth,
sun_altitude, fog_density, fog_distance, wetness) -- the CARLA WeatherParameters
fields, in that order.
"""

import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# name -> CARLA WeatherParameters fields
PRESETS = {
    'clear_noon':      (10.0, 0.0, 0.0, 5.0, 0.0, 75.0, 0.0, 0.0, 0.0),
    'cloudy_noon':     (70.0, 0.0, 0.0, 10.0, 0.0, 70.0, 5.0, 60.0, 0.0),
    'light_rain':      (80.0, 30.0, 25.0, 20.0, 0.0, 60.0, 10.0, 50.0, 30.0),
    'heavy_rain':      (95.0, 90.0, 85.0, 60.0, 0.0, 40.0, 25.0, 30.0, 90.0),
    'fog':             (60.0, 0.0, 0.0, 5.0, 0.0, 35.0, 85.0, 8.0, 10.0),
    'dense_fog':       (70.0, 0.0, 0.0, 5.0, 0.0, 20.0, 100.0, 4.0, 20.0),
    'sunset_glare':    (15.0, 0.0, 0.0, 5.0, 250.0, 3.0, 5.0, 60.0, 0.0),
    'night':           (20.0, 0.0, 0.0, 5.0, 0.0, -20.0, 10.0, 40.0, 0.0),
    'wet_after_rain':  (50.0, 0.0, 60.0, 10.0, 0.0, 65.0, 5.0, 60.0, 70.0),
}

# scenario -> [(hold_seconds, preset), ...]
SCENARIOS = {
    'clear': [
        (600.0, 'clear_noon'),
    ],
    'storm_rolls_in': [
        (30.0, 'clear_noon'),
        (30.0, 'cloudy_noon'),
        (40.0, 'light_rain'),
        (60.0, 'heavy_rain'),
        (40.0, 'wet_after_rain'),
        (30.0, 'clear_noon'),
    ],
    'fog_bank': [
        (30.0, 'clear_noon'),
        (45.0, 'fog'),
        (60.0, 'dense_fog'),
        (45.0, 'fog'),
        (30.0, 'clear_noon'),
    ],
    'day_to_night': [
        (30.0, 'clear_noon'),
        (45.0, 'sunset_glare'),
        (60.0, 'night'),
    ],
    # The hard one: rain and fog together, then a low sun through the wet air.
    'worst_case': [
        (20.0, 'cloudy_noon'),
        (45.0, 'heavy_rain'),
        (45.0, 'dense_fog'),
        (45.0, 'sunset_glare'),
        (30.0, 'wet_after_rain'),
    ],
}


class WeatherScenario(Node):
    """Apply weather presets on a timer and announce the active one."""

    def __init__(self):
        super().__init__('weather_scenario')

        self.declare_parameter('scenario', 'storm_rolls_in')
        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 2000)
        self.declare_parameter('timeout', 10.0)
        self.declare_parameter('loop', False)

        name = self.get_parameter('scenario').value
        if name not in SCENARIOS:
            raise RuntimeError(
                f'unknown scenario "{name}"; choose from {sorted(SCENARIOS)}')
        self.steps = SCENARIOS[name]
        self.loop = bool(self.get_parameter('loop').value)
        self.index = 0
        self.elapsed = 0.0
        self.period = 1.0

        self.pub = self.create_publisher(String, 'carla/weather', 10)
        self.world = self._connect()
        self._apply(self.steps[0][1])
        self.create_timer(self.period, self._tick)

        total = sum(d for d, _ in self.steps)
        self.get_logger().info(
            f'weather scenario "{name}": {len(self.steps)} states over '
            f'{total:.0f} s'
            + (' (looping)' if self.loop else ''))

    def _connect(self):
        """Connect to the CARLA server, or run in announce-only mode."""
        host = self.get_parameter('host').value
        port = int(self.get_parameter('port').value)
        try:
            import carla
        except ImportError:
            self.get_logger().warn(
                'the CARLA Python API is not installed; running in '
                'announce-only mode (topic is published, weather is not set)')
            return None
        try:
            client = carla.Client(host, port)
            client.set_timeout(float(self.get_parameter('timeout').value))
            world = client.get_world()
            self.get_logger().info(f'connected to CARLA at {host}:{port}')
            self._carla = carla
            return world
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warn(
                f'could not reach CARLA at {host}:{port} ({exc}); '
                'running in announce-only mode')
            return None

    def _apply(self, preset):
        """Set one weather preset and publish its name."""
        params = PRESETS[preset]
        if self.world is not None:
            w = self._carla.WeatherParameters(
                cloudiness=params[0], precipitation=params[1],
                precipitation_deposits=params[2], wind_intensity=params[3],
                sun_azimuth_angle=params[4], sun_altitude_angle=params[5],
                fog_density=params[6], fog_distance=params[7],
                wetness=params[8])
            self.world.set_weather(w)
        msg = String()
        msg.data = preset
        self.pub.publish(msg)
        self.get_logger().info(f'weather -> {preset}')

    def _tick(self):
        self.elapsed += self.period
        hold = self.steps[self.index][0]
        if self.elapsed < hold:
            # Re-announce periodically so a late subscriber still learns the
            # current conditions.
            if int(self.elapsed) % 5 == 0:
                msg = String()
                msg.data = self.steps[self.index][1]
                self.pub.publish(msg)
            return

        self.elapsed = 0.0
        self.index += 1
        if self.index >= len(self.steps):
            if not self.loop:
                self.index = len(self.steps) - 1
                self.get_logger().info('weather scenario complete')
                return
            self.index = 0
        self._apply(self.steps[self.index][1])


def main(args=None):
    rclpy.init(args=args)
    try:
        node = WeatherScenario()
    except RuntimeError as exc:
        print(f'weather_scenario: {exc}', file=sys.stderr)
        rclpy.shutdown()
        return 1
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
