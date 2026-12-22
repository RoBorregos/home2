"""How well a laser scan matches the map at a candidate robot pose.

ROS-free so it is unit-testable (test/test_scan_match.py). Built for validating a
relocalize() pose after a restart: nobody places the robot exactly on the tagged
start pose, so best_pose() does a small local search around the guess instead of
trusting it outright.

The grid here is the raw SLAM map (nav_msgs/OccupancyGrid values: -1 unknown,
0-100 occupancy probability), not an inflated nav2 costmap — unlike
approach_planner.Grid, which scores footprints against costmap cost. Unknown
cells are never treated as occupied, so a ray landing on one simply does not
count as a match (it is not penalized beyond that).
"""

import math

import numpy as np

# nav_msgs/OccupancyGrid convention: a cell is "occupied" at/above this probability.
OCCUPIED_THRESHOLD = 65

# A ray counts as matched when it lands within this many metres of an occupied
# cell. Provisional until tried against the real lidar/map.
OCCUPIED_RADIUS = 0.15
# A pose is accepted when at least this fraction of rays match. Provisional.
MIN_MATCH_SCORE = 0.6

# Local search around the guessed pose: nobody places the robot exactly there.
SEARCH_XY = 0.5  # +/- metres
SEARCH_YAW = math.radians(20.0)  # +/- radians
SEARCH_XY_STEP = 0.1
SEARCH_YAW_STEP = math.radians(5.0)


class Grid:
    """A raw nav_msgs/OccupancyGrid, decoded for nearest-occupied-cell lookups."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.cells = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self._occupied_xy = None

    @classmethod
    def from_occupancy_grid(cls, msg):
        """nav_msgs/OccupancyGrid -> Grid, straight from its raw values."""
        info = msg.info
        return cls(msg.data, info.width, info.height, info.resolution,
                   info.origin.position.x, info.origin.position.y)

    def occupied_xy(self):
        """World (xs, ys) of every occupied cell; computed once, then cached."""
        if self._occupied_xy is None:
            rows, cols = np.nonzero(self.cells >= OCCUPIED_THRESHOLD)
            xs = self.origin_x + (cols + 0.5) * self.resolution
            ys = self.origin_y + (rows + 0.5) * self.resolution
            self._occupied_xy = (xs, ys)
        return self._occupied_xy


def _valid_points(points_base_link):
    """points_base_link with any inf/nan (x, y) dropped."""
    return [(x, y) for x, y in points_base_link if math.isfinite(x) and math.isfinite(y)]


def score_pose(grid, x, y, yaw, points_base_link, occupied_radius=OCCUPIED_RADIUS):
    """Fraction of matching rays for the robot standing at map pose (x, y, yaw).

    A point (robot-frame metres) counts as matched when it lands within
    `occupied_radius` of an occupied cell. 0.0 when there are no valid points
    or the map has no occupied cells to match against.
    """
    points = _valid_points(points_base_link)
    if not points:
        return 0.0
    ox, oy = grid.occupied_xy()
    if ox.size == 0:
        return 0.0

    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    radius2 = occupied_radius * occupied_radius
    hits = 0
    for px, py in points:
        wx = x + px * cos_y - py * sin_y
        wy = y + px * sin_y + py * cos_y
        if np.min((ox - wx) ** 2 + (oy - wy) ** 2) <= radius2:
            hits += 1
    return hits / len(points)


def best_pose(grid, x, y, yaw, points_base_link,
              search_xy=SEARCH_XY, search_yaw=SEARCH_YAW,
              xy_step=SEARCH_XY_STEP, yaw_step=SEARCH_YAW_STEP):
    """Best (x, y, yaw, score) within the search window around the guess.

    Searches +/-search_xy metres and +/-search_yaw radians around (x, y, yaw);
    the guess itself is always included, so a search that finds nothing better
    never makes things worse.
    """
    best_x, best_y, best_yaw = x, y, yaw
    best_score = score_pose(grid, x, y, yaw, points_base_link)
    offsets_xy = np.arange(-search_xy, search_xy + 1e-9, xy_step)
    offsets_yaw = np.arange(-search_yaw, search_yaw + 1e-9, yaw_step)
    for dx in offsets_xy:
        for dy in offsets_xy:
            for dyaw in offsets_yaw:
                cand_score = score_pose(grid, x + dx, y + dy, yaw + dyaw, points_base_link)
                if cand_score > best_score:
                    best_x, best_y, best_yaw, best_score = x + dx, y + dy, yaw + dyaw, cand_score
    return best_x, best_y, best_yaw, best_score
