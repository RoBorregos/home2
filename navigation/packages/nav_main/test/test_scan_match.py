import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from nav_main.scan_match import Grid, MIN_MATCH_SCORE, best_pose, score_pose  # noqa: E402

RESOLUTION = 0.1
SIZE = 50  # 5 m x 5 m


def _empty_cells():
    return [0] * (SIZE * SIZE)


def _set_row(cells, row, value=100):
    """Occupy every column of `row` (a horizontal wall)."""
    for col in range(SIZE):
        cells[row * SIZE + col] = value


def _set_col(cells, col, value=100):
    """Occupy every row of `col` (a vertical wall)."""
    for row in range(SIZE):
        cells[row * SIZE + col] = value


def _grid(cells):
    return Grid(cells, SIZE, SIZE, RESOLUTION, 0.0, 0.0)


# "Room A": a horizontal wall at y ~= 3.55
HORIZONTAL_WALL_ROW = 35


def room_a_grid():
    cells = _empty_cells()
    _set_row(cells, HORIZONTAL_WALL_ROW)
    return _grid(cells)


# "Room B": a vertical wall at x ~= 3.55, no horizontal wall anywhere
VERTICAL_WALL_COL = 35


def room_b_grid():
    cells = _empty_cells()
    _set_col(cells, VERTICAL_WALL_COL)
    return _grid(cells)


def forward_scan_hitting_wall(forward_distance=1.5, spread=0.5, n=11):
    """Rays (base_link metres) that hit a wall `forward_distance` ahead, spread
    across a small lateral window — like a lidar sweep across a flat wall."""
    return [(forward_distance, lateral)
            for lateral in [spread * (2 * i / (n - 1) - 1) for i in range(n)]]


# Robot pose facing the room A wall: standing at (2, 2), yaw=90 deg (+y ahead).
TRUE_X, TRUE_Y, TRUE_YAW = 2.0, 2.0, math.pi / 2.0


def test_correct_pose_scores_high():
    grid = room_a_grid()
    scan = forward_scan_hitting_wall()
    score = score_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, scan)
    assert score >= MIN_MATCH_SCORE


def test_search_corrects_offset_guess():
    # A full-row wall only constrains y and yaw (any x along it matches equally),
    # so offset the guess on those two axes: nobody places the robot exactly on
    # the tagged pose.
    grid = room_a_grid()
    scan = forward_scan_hitting_wall()
    guess_y, guess_yaw = TRUE_Y - 0.3, TRUE_YAW + math.radians(15)
    guess_score = score_pose(grid, TRUE_X, guess_y, guess_yaw, scan)
    assert guess_score < MIN_MATCH_SCORE  # the raw guess would have been rejected

    x, y, yaw, score = best_pose(grid, TRUE_X, guess_y, guess_yaw, scan)
    assert score >= MIN_MATCH_SCORE
    assert abs(y - TRUE_Y) < 0.2
    assert abs(yaw - TRUE_YAW) < math.radians(10)


def test_wrong_room_scores_low():
    # Same pose and scan room A matches, but room B has no horizontal wall there.
    grid = room_b_grid()
    scan = forward_scan_hitting_wall()
    x, y, yaw, score = best_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, scan)
    assert score < MIN_MATCH_SCORE


def test_empty_scan_scores_zero_without_crashing():
    grid = room_a_grid()
    assert score_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, []) == 0.0
    x, y, yaw, score = best_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, [])
    assert score == 0.0
    assert (x, y, yaw) == (TRUE_X, TRUE_Y, TRUE_YAW)


def test_inf_and_nan_rays_are_ignored():
    grid = room_a_grid()
    clean_scan = forward_scan_hitting_wall()
    noisy_scan = clean_scan + [
        (float("inf"), 0.0), (float("-inf"), 1.0), (float("nan"), 0.0),
    ]
    clean_score = score_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, clean_scan)
    noisy_score = score_pose(grid, TRUE_X, TRUE_Y, TRUE_YAW, noisy_scan)
    assert noisy_score == clean_score
