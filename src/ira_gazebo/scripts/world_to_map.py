#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Publish the a-priori occupancy grid for a Gazebo world.

The autonomy stack expects a latched /map_prior: the map the robot was given
before the mission, which is NOT necessarily the world as it stands now. In
ira_sim that grid is generated directly; here it is rasterised from the SDF.

Static geometry (walls, shelves, pillars, crop rows) is written into the grid.
Non-static models (pallets, carts) are the things that move between sessions,
so a configurable fraction of them is deliberately LEFT OUT -- that is what
gives the lifelong mapping layer real work to do rather than a synthetic demo.

Can also be run offline to inspect the result:

    python3 world_to_map.py --dump-pgm /tmp/warehouse.pgm \\
        --world src/ira_gazebo/worlds/warehouse.sdf
"""

import argparse
import math
import random
import sys
import xml.etree.ElementTree as ET

CELL_UNKNOWN = -1
CELL_FREE = 0
CELL_OCCUPIED = 100


class Grid:
    """A minimal occupancy grid with world-to-cell helpers."""

    def __init__(self, width, height, resolution, origin_x, origin_y):
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.data = [CELL_FREE] * (self.width * self.height)

    def world_to_cell(self, x, y):
        mx = int(math.floor((x - self.origin_x) / self.resolution))
        my = int(math.floor((y - self.origin_y) / self.resolution))
        return mx, my

    def set(self, mx, my, value):
        if 0 <= mx < self.width and 0 <= my < self.height:
            self.data[my * self.width + mx] = value

    def count(self, value):
        return sum(1 for v in self.data if v == value)

    def fill_box(self, cx, cy, sx, sy, value=CELL_OCCUPIED):
        """Rasterise an axis-aligned box centred at (cx, cy)."""
        x0, y0 = self.world_to_cell(cx - sx / 2.0, cy - sy / 2.0)
        x1, y1 = self.world_to_cell(cx + sx / 2.0, cy + sy / 2.0)
        for my in range(min(y0, y1), max(y0, y1) + 1):
            for mx in range(min(x0, x1), max(x0, x1) + 1):
                self.set(mx, my, value)


def parse_boxes(sdf_path):
    """Extract every box collision from an SDF as (name, static, x, y, sx, sy).

    Handles both a model whose pose carries the box (one model per object) and
    a model holding many posed collisions in one link (one model per crop row),
    because the world files use both layouts.
    """
    root = ET.parse(sdf_path).getroot()
    world = root.find('world')
    if world is None:
        return []

    out = []
    for model in world.findall('model'):
        name = model.get('name', '')
        if name == 'ground_plane':
            continue
        static_el = model.find('static')
        is_static = (static_el is not None and
                     str(static_el.text).strip().lower() in ('true', '1'))

        mp = model.find('pose')
        mx, my = 0.0, 0.0
        if mp is not None and mp.text:
            parts = mp.text.split()
            if len(parts) >= 2:
                mx, my = float(parts[0]), float(parts[1])

        for link in model.findall('link'):
            for col in link.findall('collision'):
                box = col.find('./geometry/box/size')
                if box is None or not box.text:
                    continue
                size = box.text.split()
                if len(size) < 2:
                    continue
                sx, sy = float(size[0]), float(size[1])

                cx, cy = mx, my
                cp = col.find('pose')
                if cp is not None and cp.text:
                    cparts = cp.text.split()
                    if len(cparts) >= 2:
                        cx = mx + float(cparts[0])
                        cy = my + float(cparts[1])
                out.append((name, is_static, cx, cy, sx, sy))
    return out


def build_grid(sdf_path, resolution=0.05, margin=1.0, drift=0.0, seed=0):
    """Rasterise an SDF world into an occupancy grid.

    `drift` is the fraction of non-static models omitted from the prior, which
    is how the map is made deliberately out of date.
    """
    boxes = parse_boxes(sdf_path)
    if not boxes:
        raise ValueError(f'no box collisions found in {sdf_path}')

    xs = [b[2] - b[4] / 2.0 for b in boxes] + [b[2] + b[4] / 2.0 for b in boxes]
    ys = [b[3] - b[5] / 2.0 for b in boxes] + [b[3] + b[5] / 2.0 for b in boxes]
    min_x, max_x = min(xs) - margin, max(xs) + margin
    min_y, max_y = min(ys) - margin, max(ys) + margin

    # Anchor the origin at (0,0) when the world starts there, so map
    # coordinates match the world coordinates the configs use.
    origin_x = min(0.0, min_x)
    origin_y = min(0.0, min_y)
    width = int(math.ceil((max_x - origin_x) / resolution))
    height = int(math.ceil((max_y - origin_y) / resolution))

    grid = Grid(width, height, resolution, origin_x, origin_y)

    rng = random.Random(seed)
    omitted = 0
    for name, is_static, cx, cy, sx, sy in boxes:
        if not is_static and drift > 0.0 and rng.random() < drift:
            omitted += 1
            continue
        grid.fill_box(cx, cy, sx, sy)

    return grid, {'boxes': len(boxes), 'omitted': omitted}


def write_pgm(grid, path):
    """Write the grid as a PGM, for eyeballing it outside ROS."""
    with open(path, 'wb') as fh:
        fh.write(f'P5\n{grid.width} {grid.height}\n255\n'.encode())
        # PGM rows run top-down; the grid runs bottom-up.
        for my in range(grid.height - 1, -1, -1):
            row = bytearray()
            for mx in range(grid.width):
                v = grid.data[my * grid.width + mx]
                row.append(0 if v == CELL_OCCUPIED else
                           (205 if v == CELL_UNKNOWN else 254))
            fh.write(bytes(row))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', help='path to the .sdf world')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--drift', type=float, default=0.0)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--dump-pgm', help='write a PGM and exit, no ROS')
    parsed, _ = parser.parse_known_args(argv)

    if parsed.dump_pgm:
        if not parsed.world:
            parser.error('--dump-pgm requires --world')
        grid, stats = build_grid(
            parsed.world, parsed.resolution, drift=parsed.drift, seed=parsed.seed)
        write_pgm(grid, parsed.dump_pgm)
        print(f'{parsed.world}: {grid.width}x{grid.height} @ '
              f'{grid.resolution} m, origin ({grid.origin_x}, {grid.origin_y}), '
              f'{stats["boxes"]} boxes, {stats["omitted"]} omitted, '
              f'{grid.count(CELL_OCCUPIED)} occupied cells')
        print(f'wrote {parsed.dump_pgm}')
        return 0

    # ---- ROS mode -------------------------------------------------------
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid

    class MapPriorPublisher(Node):
        """Rasterise the world once and publish it latched."""

        def __init__(self):
            super().__init__('map_prior_publisher')
            self.declare_parameter('world_file', parsed.world or '')
            self.declare_parameter('resolution', 0.05)
            self.declare_parameter('prior_map_drift', 0.0)
            self.declare_parameter('seed', 0)
            self.declare_parameter('frame_id', 'map')

            world = self.get_parameter('world_file').value
            if not world:
                raise RuntimeError('parameter "world_file" is required')

            grid, stats = build_grid(
                world,
                float(self.get_parameter('resolution').value),
                drift=float(self.get_parameter('prior_map_drift').value),
                seed=int(self.get_parameter('seed').value))

            msg = OccupancyGrid()
            msg.header.frame_id = self.get_parameter('frame_id').value
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.info.resolution = grid.resolution
            msg.info.width = grid.width
            msg.info.height = grid.height
            msg.info.origin.position.x = grid.origin_x
            msg.info.origin.position.y = grid.origin_y
            msg.info.origin.orientation.w = 1.0
            msg.data = [int(v) for v in grid.data]

            qos = QoSProfile(depth=1)
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            qos.reliability = ReliabilityPolicy.RELIABLE
            self.pub = self.create_publisher(OccupancyGrid, 'map_prior', qos)
            self.pub.publish(msg)

            self.get_logger().info(
                f'map_prior published: {grid.width}x{grid.height} @ '
                f'{grid.resolution} m, {grid.count(CELL_OCCUPIED)} occupied '
                f'cells from {stats["boxes"]} boxes '
                f'({stats["omitted"]} movable models omitted from the prior)')

    rclpy.init(args=None)
    node = MapPriorPublisher()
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
