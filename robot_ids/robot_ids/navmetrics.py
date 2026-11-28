"""How badly did an attack disturb navigation? (numpy, no ROS imports)

The attacker can fake ``/odom`` and ``/scan``, so neither can be trusted to
judge the damage. The ground truth here is the wheel odometry transform
(``odom`` -> ``base_footprint`` on ``/tf``), which Gazebo publishes itself
and the attacker does not touch, shifted by the robot's spawn pose into map
coordinates. Distance to the nearest wall or pillar comes from the Nav2 map.
"""

import math
import os

import numpy as np


def read_pgm(path):
    """Read a binary (P5) PGM image as a 2-D uint8 array."""
    with open(path, 'rb') as f:
        data = f.read()
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM (P5) maps are supported')
    width, height, maxval = int(fields[1]), int(fields[2]), int(fields[3])
    if maxval > 255:
        raise ValueError(f'{path}: 16-bit PGM maps are not supported')
    pixels = np.frombuffer(data, dtype=np.uint8, count=width * height, offset=pos + 1)
    return pixels.reshape(height, width)


class MapGrid:
    """Occupied cells of a ROS map, for distance-to-obstacle queries."""

    def __init__(self, image, resolution, origin, occupied_thresh=0.65, negate=0):
        p = image.astype(float) / 255.0
        occupancy = p if negate else 1.0 - p
        rows, cols = np.nonzero(occupancy > occupied_thresh)
        height = image.shape[0]
        # Row 0 of the image is the top of the map (largest y).
        self.points = np.column_stack([origin[0] + (cols + 0.5) * resolution,
                                       origin[1] + (height - rows - 0.5) * resolution])

    @classmethod
    def from_yaml(cls, yaml_path):
        import yaml
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        image = os.path.join(os.path.dirname(yaml_path), meta['image'])
        return cls(read_pgm(image), meta['resolution'], meta['origin'],
                   meta.get('occupied_thresh', 0.65), meta.get('negate', 0))

    def clearance(self, x, y):
        """Distance (m) from (x, y) to the centre of the nearest occupied cell."""
        if len(self.points) == 0:
            return math.inf
        d = np.hypot(self.points[:, 0] - x, self.points[:, 1] - y)
        return float(d.min())


class NavTracker:
    """Collects ground-truth motion while a time window is open."""

    def __init__(self, grid, robot_radius=0.105):
        self.grid = grid
        self.robot_radius = robot_radius
        self.reset()

    def reset(self):
        self.distance = 0.0
        self.min_clearance = math.inf  # gap between robot edge and obstacle
        self._last = None

    def add_pose(self, x, y):
        if self._last is not None:
            self.distance += math.hypot(x - self._last[0], y - self._last[1])
        self._last = (x, y)
        if self.grid is not None:
            gap = self.grid.clearance(x, y) - self.robot_radius
            self.min_clearance = min(self.min_clearance, gap)

    def collided(self, margin=0.03):
        """True if the robot came within ``margin`` of an obstacle (map cells are 5 cm)."""
        return self.min_clearance < margin
