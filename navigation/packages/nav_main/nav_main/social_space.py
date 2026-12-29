"""Where people are and the space they need, in the map frame. No ROS here."""

import math
from collections import namedtuple
from itertools import combinations

import numpy as np

INTIMATE = 0.45  # m, Hall's zones
PLATEAU = 0.80  # the cost stops growing here, so the robot can come close to talk
PERSONAL = 1.20
# Never lethal: a group in a doorway makes the way expensive, not impossible
INTIMATE_COST, PERSONAL_COST, GROUP_COST = 250, 160, 210

GROUP_RANGE = 2.0  # m between two people who face each other
GROUP_RANGE_BLIND = 1.2  # when it is not known where one of them faces
GROUP_FACING = math.radians(50)
GROUP_MARGIN = 0.5  # m around the line between them

FORGET_SEEN = 1.5  # s without seeing someone who should be in view
FORGET_HIDDEN = 20.0  # s out of view, enough to drive around a group
SAME_PERSON = 0.6  # m between two sightings of someone without an id

Person = namedtuple("Person", "id x y yaw seated", defaults=(None, False))
Group = namedtuple("Group", "members x y yaw a b")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PeopleMemory:
    """People seen lately. Those who leave are forgotten sooner if their place is in view."""

    def __init__(self):
        self._people = {}  # key -> [Person, last seen, last seen or out of view]
        self._next = 0

    def update(self, seen, now, in_view=lambda x, y: True):
        """Merge the people of one image; in_view(x, y) tells whether the camera sees that place."""
        free = set(self._people)
        for p in seen:
            key = self._match(p, free)
            if key is None:
                key, self._next = self._next, self._next + 1
            free.discard(key)
            old = self._people.get(key)
            if p.yaw is None and old and math.dist((p.x, p.y), old[0][1:3]) < 0.3:
                p = p._replace(yaw=old[0].yaw)
            self._people[key] = [p, now, now]
        for key in free:
            if not in_view(*self._people[key][0][1:3]):
                self._people[key][2] = now
            elif now - self._people[key][2] > FORGET_SEEN:
                del self._people[key]
        self.expire(now)

    def expire(self, now):
        """Also runs without images, in case vision stops."""
        self._people = {k: v for k, v in self._people.items() if now - v[1] <= FORGET_HIDDEN}

    def _match(self, p, free):
        for key in free:
            if p.id >= 0 and self._people[key][0].id == p.id:
                return key
        near = [
            (math.dist((p.x, p.y), self._people[k][0][1:3]), k)
            for k in free
            if p.id < 0 or self._people[k][0].id < 0
        ]
        d, key = min(near, default=(math.inf, None))
        return key if d <= SAME_PERSON else None

    @property
    def people(self):
        return [v[0] for v in self._people.values()]


def _talking(p, q):
    d = math.dist((p.x, p.y), (q.x, q.y))
    for a, b in ((p, q), (q, p)):
        if a.yaw is not None:
            to_other = math.atan2(b.y - a.y, b.x - a.x)
            if abs(wrap(to_other - a.yaw)) > GROUP_FACING:
                return False
    known = p.yaw is not None and q.yaw is not None
    return d <= (GROUP_RANGE if known else GROUP_RANGE_BLIND)


def find_groups(people):
    """People who talk to each other, each group with the ellipse that holds them."""
    left, groups = list(range(len(people))), []
    while left:
        members = [left.pop(0)]
        for i in members:
            new = [j for j in left if _talking(people[i], people[j])]
            members += new
            left = [j for j in left if j not in new]
        if len(members) > 1:
            groups.append(_ellipse([people[i] for i in members]))
    return groups


def _ellipse(members):
    pts = np.array([(p.x, p.y) for p in members])
    centre = (pts.max(axis=0) + pts.min(axis=0)) / 2
    _, _, axes = np.linalg.svd(pts - pts.mean(axis=0))
    along = np.abs((pts - centre) @ axes.T).max(axis=0)
    yaw = math.atan2(axes[0][1], axes[0][0])
    a, b = along + GROUP_MARGIN
    return Group(tuple(members), float(centre[0]), float(centre[1]), yaw, float(a), float(b))


def in_group(group, xs, ys, grow=0.0):
    dx, dy = np.asarray(xs) - group.x, np.asarray(ys) - group.y
    c, s = math.cos(group.yaw), math.sin(group.yaw)
    u, v = (c * dx + s * dy) / (group.a + grow), (-s * dx + c * dy) / (group.b + grow)
    return u * u + v * v <= 1.0


def person_cost(person, xs, ys):
    """Costmap units around one person: a step at arm's length, a plateau and a slope to zero."""
    dx, dy = np.asarray(xs) - person.x, np.asarray(ys) - person.y
    d = np.hypot(dx, dy)
    if person.yaw is not None:
        # The space behind a person is shorter than the one in front
        behind = np.cos(np.arctan2(dy, dx) - person.yaw) < 0
        d = np.where(behind & (d > INTIMATE), d * 1.25, d)
    slope = PERSONAL_COST * (PERSONAL - d) / (PERSONAL - PLATEAU)
    cost = np.where(d < PLATEAU, PERSONAL_COST, np.clip(slope, 0, PERSONAL_COST))
    return np.where(d < INTIMATE, INTIMATE_COST, cost)


def social_cost(people, groups, xs, ys):
    cost = np.zeros(np.broadcast(xs, ys).shape)
    for p in people:
        cost = np.maximum(cost, person_cost(p, xs, ys))
    for g in groups:
        # If there is no other way, the middle is better than next to someone
        near = np.min([np.hypot(xs - p.x, ys - p.y) for p in g.members], axis=0)
        inside = GROUP_COST + (INTIMATE_COST - GROUP_COST) * np.clip(1 - near / PLATEAU, 0, 1)
        cost = np.maximum(cost, np.where(in_group(g, xs, ys), inside, 0))
    return cost.astype(np.uint8)


def requester(people, x, y, reach=0.8):
    """The person at the point to approach, or None."""
    near = min(people, key=lambda p: math.dist((p.x, p.y), (x, y)), default=None)
    return near if near and math.dist((near.x, near.y), (x, y)) <= reach else None


def approach_penalty(person, people, groups, robot):
    """Scores where to stand to talk to `person`: f(x, y) -> penalty, or None if it bothers others."""
    others = [p for p in people if p is not person]
    # Someone asking for attention looks at the robot
    yaw = person.yaw
    if yaw is None:
        yaw = math.atan2(robot[1] - person.y, robot[0] - person.x)

    def penalty(x, y):
        if any(math.dist((x, y), (p.x, p.y)) < PLATEAU for p in others):
            return None
        if any(in_group(g, x, y) for g in groups):
            return None
        side = math.degrees(wrap(math.atan2(y - person.y, x - person.x) - yaw))
        off = abs(side)
        # Diagonal from the front is the most comfortable, slightly better on their right
        score = 0.0 if side < 0 else 0.02
        if off < 20:
            return score + 0.1
        return score + max(0.0, off - 45) / 60

    return penalty


def _cut(p, q, a, b):
    """Whether the segments p-q and a-b cut each other."""

    def side(o, u, v):
        return (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0])

    return side(a, b, p) * side(a, b, q) < 0 and side(p, q, a) * side(p, q, b) <= 0


def crossed_group(path, groups):
    """(group, index of the path point where it starts) of the first group the path crosses."""
    # A robot at the edge of a group may leave it, but not pass between its people
    edge = [in_group(g, *path[0]) for g in groups]
    for i, p in enumerate(path):
        for g, started_in in zip(groups, edge):
            if not started_in:
                if in_group(g, *p):
                    return g, i
            elif i and any(
                _cut(path[i - 1], p, (a.x, a.y), (b.x, b.y))
                for a, b in combinations(g.members, 2)
            ):
                return g, i
    return None, None


def stop_before(path, index, gap):
    """Index of the last path point at least `gap` m before path[index]; 0 if there is none."""
    left = gap
    for i in range(index, 0, -1):
        left -= math.dist(path[i], path[i - 1])
        if left <= 0:
            return i - 1
    return 0


def speed_near(people, groups, x, y, near=1.5, slow=0.35, crossing=0.25):
    """Speed limit (m/s) at a place, or None."""
    if any(in_group(g, x, y, grow=0.5) for g in groups):
        return crossing
    if any(math.dist((p.x, p.y), (x, y)) < near for p in people):
        return slow
    return None
