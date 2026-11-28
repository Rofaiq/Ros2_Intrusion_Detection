"""Navigation damage metrics: map reading, clearance and the trial tracker."""

import math

import numpy as np

from robot_ids.experiment import summarize_nav
from robot_ids.navmetrics import MapGrid, NavTracker, read_pgm


def write_map(tmp_path, image):
    """Save ``image`` as a P5 PGM with a comment line, plus its map yaml."""
    height, width = image.shape
    (tmp_path / 'm.pgm').write_bytes(
        b'P5\n# CREATOR: test\n%d %d\n255\n' % (width, height) + image.tobytes())
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nresolution: 0.1\norigin: [-1.0, -1.0, 0.0]\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\nnegate: 0\n')
    return tmp_path / 'm.yaml'


def free_map_with_wall():
    # 20 x 20 cells of 0.1 m, origin (-1, -1): covers x, y in [-1, 1].
    image = np.full((20, 20), 254, dtype=np.uint8)
    image[:, 15] = 0  # a wall in column 15: x = -1 + 15.5 * 0.1 = 0.55
    image[0, 0] = 0   # one obstacle in the top-left corner: (-0.95, 0.95)
    return image


def test_read_pgm_skips_comments(tmp_path):
    image = free_map_with_wall()
    write_map(tmp_path, image)
    assert np.array_equal(read_pgm(tmp_path / 'm.pgm'), image)


def test_read_pgm_rejects_ascii(tmp_path):
    (tmp_path / 'a.pgm').write_bytes(b'P2\n1 1\n255\n0\n')
    try:
        read_pgm(tmp_path / 'a.pgm')
    except ValueError:
        return
    raise AssertionError('ASCII PGM should be rejected')


def test_clearance_uses_map_coordinates(tmp_path):
    grid = MapGrid.from_yaml(str(write_map(tmp_path, free_map_with_wall())))
    assert math.isclose(grid.clearance(0.0, 0.05), 0.55, abs_tol=1e-9)
    # Row 0 is the top of the map, so the corner cell is at y = +0.95.
    assert math.isclose(grid.clearance(-0.95, 0.85), 0.1, abs_tol=1e-9)


def test_negate_flips_occupancy():
    image = np.zeros((2, 2), dtype=np.uint8)
    image[1, 1] = 255  # with negate, white means occupied
    grid = MapGrid(image, 1.0, [0.0, 0.0, 0.0], negate=1)
    assert len(grid.points) == 1
    assert math.isclose(grid.clearance(1.5, 0.5), 0.0)


def test_tracker_distance_clearance_and_collision():
    image = np.full((20, 20), 254, dtype=np.uint8)
    image[:, 15] = 0
    grid = MapGrid(image, 0.1, [-1.0, -1.0, 0.0])
    t = NavTracker(grid, robot_radius=0.1)
    for x in (0.0, 0.1, 0.2, 0.3):  # y = 0.05 is a cell centre
        t.add_pose(x, 0.05)
    assert math.isclose(t.distance, 0.3)
    assert math.isclose(t.min_clearance, 0.55 - 0.3 - 0.1)
    assert not t.collided()
    t.add_pose(0.43, 0.05)  # robot edge 2 cm from the wall
    assert t.collided()
    t.reset()
    assert t.distance == 0.0 and t.min_clearance == math.inf and not t.collided()


def test_tracker_without_map_only_counts_distance():
    t = NavTracker(None)
    t.add_pose(0.0, 0.0)
    t.add_pose(3.0, 4.0)
    assert math.isclose(t.distance, 5.0)
    assert not t.collided()


def test_summarize_nav_table():
    rows = [
        {'attack': 'flood', 'trial': 0, 'distance': 1.0, 'min_clearance': 0.30,
         'collided': False, 'failed_goals': 0},
        {'attack': 'flood', 'trial': 1, 'distance': 3.0, 'min_clearance': 0.01,
         'collided': True, 'failed_goals': 1},
        {'attack': 'scan_spoof', 'trial': 0, 'distance': 0.5, 'min_clearance': 0.40,
         'collided': False, 'failed_goals': 0},
    ]
    text = summarize_nav(rows, {'reached': 6, 'failed': 0, 'distance': 25.0,
                                'min_clearance': 0.21})
    assert '| `flood` | 1/2 | 0.01 m | 2.00 m | 1 |' in text
    assert '| `scan_spoof` | 0/1 | 0.40 m | 0.50 m | 0 |' in text
    assert '6 goal(s) reached, 0 failed, 25.0 m driven' in text
