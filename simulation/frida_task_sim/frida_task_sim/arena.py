"""What is true about the arena: walls, rooms, furniture and where objects are kept."""

import json
import math
import os

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from frida_gz_sim.world import read_pgm

from frida_task_sim import venue as venues

NOT_PLACES = ("safe_place", "polygon", "description")


def spoken(name: str) -> str:
    return name.replace("_", " ")


class Walls:
    """Occupancy grid of the map, for free spots and lines of sight."""

    def __init__(self, map_yaml: str):
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)
        self.grid = read_pgm(os.path.join(os.path.dirname(map_yaml), meta["image"]))
        self.resolution = meta["resolution"]
        self.origin = meta["origin"][:2]

    def cells(self, x, y) -> np.ndarray:
        """Grey values of the cells under the given points."""
        col = (np.asarray(x) - self.origin[0]) / self.resolution
        row = self.grid.shape[0] - (np.asarray(y) - self.origin[1]) / self.resolution
        return self.grid[row.astype(int), col.astype(int)]

    def is_free(self, x: float, y: float, radius: float) -> bool:
        """True when a disc is on known free space."""
        steps = np.arange(-radius, radius + 1e-6, self.resolution)
        dx, dy = np.meshgrid(steps, steps)
        disc = np.hypot(dx, dy) <= radius
        return bool((self.cells(x + dx[disc], y + dy[disc]) > 250).all())

    def in_sight(self, a, b) -> bool:
        """True when no occupied cell lies between two points."""
        count = max(2, int(math.dist(a, b) / self.resolution * 2))
        x, y = np.linspace(a[0], b[0], count), np.linspace(a[1], b[1], count)
        return bool((self.cells(x, y) > 100).all())


class Arena:
    """Ground truth behind the guests' questions, from the files the robot also reads."""

    def __init__(self, venue: dict):
        map_yaml = venues.map_yaml(venue)
        self.walls = Walls(map_yaml)
        areas = os.path.join(
            os.path.dirname(map_yaml), "areas", f"areas_{venue['map_name']}.json"
        )
        with open(areas) as f:
            self.areas = json.load(f)
        data = os.path.join(
            get_package_share_directory("frida_constants"), "data", "objects.json"
        )
        with open(data) as f:
            objects = json.load(f)
        self.categories = objects["categories"]
        self.kept_at = objects["default_location"]

    def rooms(self) -> list[str]:
        return [r for r in self.areas if self.furniture(r)]

    def furniture(self, room: str) -> list[str]:
        return [p for p in self.areas[room] if p not in NOT_PLACES]

    def safe_place(self, room: str) -> tuple[float, float]:
        return tuple(self.areas[room]["safe_place"][:2])

    def nearest(self, room: str, place: str) -> str:
        """Furniture next to a place, in the same room."""
        here = self.areas[room][place][:2]
        others = [p for p in self.furniture(room) if p != place]
        return min(others, key=lambda p: math.dist(here, self.areas[room][p][:2]))

    def distance(self, room: str, other: str) -> float:
        return math.dist(self.safe_place(room), self.safe_place(other))

    def contains(self, room: str, x: float, y: float) -> bool:
        """True when a point is inside the room polygon."""
        corners = [p[:2] for p in self.areas[room]["polygon"]]
        inside = False
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
            if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
                inside = not inside
        return inside
