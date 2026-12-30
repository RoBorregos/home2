"""Outline of a T-shirt on a table -> the two points of each fold (numpy and OpenCV only).

Four folds: hem to collar, side to side, sleeve in, in half.
"""

import cv2
import numpy as np

STEPS = 4
# Grasps land this far inside the outline (m)
INSET = 0.015
# The arm cannot grasp or release cloth farther than this from its base (m)
MAX_REACH = 0.83
# A release up to this much out of reach is pulled in (m)
REACH_SLACK = 0.05
# Letting go this fraction of the fold early keeps the cloth from sliding past the target
RELEASE_SHORT = 0.1


class FoldNotFound(Exception):
    """The outline has no fold the arm can do."""


def fold_points(outline: np.ndarray, step: int, previous=None):
    """Grasp and release (base_link x, y) of fold ``step``, 1 to 4.

    ``previous`` is the direction the fold before moved along; step 3 needs it.
    """
    if step == 1:
        a, b = hem_and_collar(outline)
    elif step == 3:
        if previous is None:
            raise FoldNotFound("step 3 follows step 2, which was not done")
        a, b = tip_and_crease(outline, previous)
    else:
        # The last fold moves the shirt away from the robot's edge of the table
        a, b = sorted(longest_ends(outline), key=np.linalg.norm)
        if step == 2 or np.linalg.norm(inset(a, b)[1]) > MAX_REACH:
            a, b = b, a
    a, b = inset(a, b)
    reach = np.linalg.norm(b)
    if MAX_REACH < reach < MAX_REACH + REACH_SLACK:
        b = b * MAX_REACH / reach
    if max(np.linalg.norm(a), np.linalg.norm(b)) > MAX_REACH + 0.01:
        raise FoldNotFound("the arm cannot reach this fold, park closer")
    return a, b


def hem_and_collar(outline: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Ends of the symmetry axis of a flat shirt; the collar is at the end with the sleeves."""
    cell, margin = 0.01, 30
    origin = outline.min(axis=0) - margin * cell
    size = np.ceil(np.ptp(outline, axis=0) / cell).astype(int) + 2 * margin
    grid = np.zeros(size[::-1], np.uint8)
    cv2.fillPoly(grid, [np.int32(np.round((outline - origin) / cell))], 1)
    cells = np.argwhere(grid)[:, ::-1].astype(float)
    best = (0.0,)
    for angle in np.radians(np.arange(0, 180, 2)):
        across = np.array([-np.sin(angle), np.cos(angle)])
        for shift in range(-6, 7):
            rel = cells - cells.mean(axis=0) - shift * across
            offset = rel @ across
            mirrored = np.round(cells - 2 * offset[:, None] * across)
            x, y = np.clip(mirrored, 0, size - 1).astype(int).T
            along = rel @ [across[1], -across[0]]
            middle = (along.min() + along.max()) / 2
            low, high = (
                np.percentile(np.abs(offset[side]), 98)
                for side in (along < middle, along >= middle)
            )
            # The body alone is symmetric both ways; only the right axis has one end wider
            score = grid[y, x].mean() * min(max(low, high) / min(low, high), 1.2)
            if score > best[0]:
                best = (score, along, offset, high > low)
    _, along, offset, collar_last = best
    axis = np.flatnonzero(np.abs(offset) < 1.0)
    ends = [
        origin + cells[axis[pick(along[axis])]] * cell
        for pick in (np.argmin, np.argmax)
    ]
    return (ends[0], ends[1]) if collar_last else (ends[1], ends[0])


def longest_ends(outline: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Middles of the outline at both ends of its longest side."""
    box = cv2.boxPoints(cv2.minAreaRect(np.float32(outline)))
    sides = [np.linalg.norm(box[j + 1] - box[j]) for j in range(2)]
    j = int(np.argmax(sides))
    along = (box[j + 1] - box[j]) / sides[j]
    across = np.array([-along[1], along[0]])
    rel = outline - box.mean(axis=0)
    ends = []
    for sign in (-1, 1):
        t = sign * rel @ along
        middle = np.median(rel[t > 0.38 * sides[j]] @ across)
        off = np.abs(rel @ across - middle)
        near = np.flatnonzero((t > 0) & (off < off[t > 0].min() + 0.01))
        ends.append(outline[near[np.argmax(t[near])]])
    return ends[0], ends[1]


def tip_and_crease(outline: np.ndarray, move: np.ndarray):
    """The point farthest from the crease that a fold along ``move`` left, and its foot there."""
    hull = cv2.convexHull(np.float32(outline))
    corners = cv2.approxPolyDP(hull, 0.015 * cv2.arcLength(hull, True), True)
    corners = corners[:, 0].astype(float)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    behind = (corners + edges / 2 - corners.mean(axis=0)) @ move < 0
    j = int(np.argmax((lengths - np.abs(edges @ move)) * behind))
    along = edges[j] / lengths[j]
    normal = np.array([-along[1], along[0]])
    tip = outline[np.abs((outline - corners[j]) @ normal).argmax()]
    return tip, corners[j] + along * ((tip - corners[j]) @ along)


def inset(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The grasp moved inside the cloth and the arm's reach, and the release short of the target."""
    along = (b - a) / np.linalg.norm(b - a)
    step = INSET
    while np.linalg.norm(a + step * along) > MAX_REACH and step < 0.2:
        step += 0.005
    return a + step * along, b - step * along - RELEASE_SHORT * (b - a)
