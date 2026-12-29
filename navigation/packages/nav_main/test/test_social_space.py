"""Personal space, groups and where to stand to talk to someone."""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from nav_main import social_space as social  # noqa: E402
from nav_main.social_space import PeopleMemory, Person  # noqa: E402

A = Person(1, 0.0, 0.0, 0.0)
B = Person(2, 1.6, 0.0, math.pi)


def test_two_people_facing_each_other_are_a_group():
    (group,) = social.find_groups([A, B])
    assert len(group.members) == 2
    assert social.in_group(group, 0.8, 0.0)
    assert social.in_group(group, 0.8, 0.4)
    assert not social.in_group(group, 0.8, 1.0)


@pytest.mark.parametrize("other", [
    Person(2, 1.6, 0.0, 0.0),  # looks away
    Person(2, 2.5, 0.0, math.pi),  # too far
    Person(2, 1.6, 0.0, None),  # unknown, and too far to guess
])
def test_not_a_group(other):
    assert social.find_groups([A, other]) == []


def test_close_people_are_a_group_without_orientation():
    assert social.find_groups([A._replace(yaw=None), Person(2, 1.0, 0.0)])


def test_three_people_in_a_circle_are_one_group():
    people = [
        Person(i, math.cos(a), math.sin(a), social.wrap(a + math.pi))
        for i, a in enumerate((0.0, 2.1, 4.2))]
    (group,) = social.find_groups(people)
    assert len(group.members) == 3
    assert social.in_group(group, 0.0, 0.0)


@pytest.mark.parametrize("people", [[A], [A, B], [A._replace(yaw=None)]])
def test_cost_is_never_lethal_and_ends(people):
    xs = np.arange(-4, 5, 0.05)
    cost = social.social_cost(people, social.find_groups(people), xs[None, :], xs[:, None])
    assert 0 < cost.max() < 253
    assert cost[0].max() == cost[-1].max() == cost[:, 0].max() == 0


def test_cost_reaches_farther_in_front():
    assert social.person_cost(A, 1.0, 0.0) > social.person_cost(A, -1.0, 0.0)


def test_who_leaves_is_forgotten_soon_only_if_the_place_is_in_view():
    for in_view, gone_at in ((True, 2.5), (False, social.FORGET_HIDDEN + 1)):
        memory = PeopleMemory()
        memory.update([A], 0.0)
        t = 0.0
        while memory.people:
            t += 0.5
            memory.update([], t, lambda x, y: in_view)
        assert t <= gone_at
        assert t > social.FORGET_SEEN


def test_people_are_forgotten_if_vision_stops():
    memory = PeopleMemory()
    memory.update([A], 0.0)
    memory.expire(5.0)
    assert memory.people
    memory.expire(social.FORGET_HIDDEN + 1)
    assert not memory.people


def test_same_person_is_not_counted_twice():
    memory = PeopleMemory()
    memory.update([Person(-1, 0.0, 0.0, 1.0)], 0.0)
    memory.update([Person(-1, 0.2, 0.0)], 0.2)
    (person,) = memory.people
    assert person.x == 0.2
    assert person.yaw == 1.0  # kept while the orientation is missing
    memory.update([Person(-1, 0.2, 0.0), Person(-1, 1.5, 0.0)], 0.4)
    assert len(memory.people) == 2


def test_tracked_person_who_walks_moves_instead_of_doubling():
    memory = PeopleMemory()
    memory.update([A], 0.0)
    memory.update([A._replace(x=3.0)], 1.0)
    assert [p.x for p in memory.people] == [3.0]


def at(angle, r=1.0):
    return r * math.cos(math.radians(angle)), r * math.sin(math.radians(angle))


@pytest.mark.parametrize("yaw", [0.0, None])
def test_best_place_is_the_front_diagonal(yaw):
    # Without orientation the person is taken to look at the robot
    penalty = social.approach_penalty(A._replace(yaw=yaw), [A], [], robot=(3.0, 0.0))
    assert penalty(*at(-30)) < penalty(*at(30)) < penalty(*at(0)) < penalty(*at(90))
    assert penalty(*at(90)) < penalty(*at(180))


def test_place_next_to_someone_else_is_rejected():
    person = Person(1, 0.0, 0.0, 0.0)
    people = [person, Person(2, 1.2, 0.0, 0.0)]
    penalty = social.approach_penalty(person, people, [], robot=(3.0, 0.0))
    assert penalty(1.0, 0.0) is None
    assert penalty(*at(-90)) is not None


def test_place_inside_the_group_of_the_requester_is_rejected():
    penalty = social.approach_penalty(A, [A, B], social.find_groups([A, B]), robot=(0.0, 3.0))
    assert penalty(0.8, 0.0) is None
    assert penalty(*at(80)) is not None


def test_requester_is_the_person_at_the_point():
    assert social.requester([A, B], 1.4, 0.1) is B
    assert social.requester([A, B], 5.0, 0.0) is None


def test_path_through_a_group_and_where_to_wait():
    groups = social.find_groups([A, B])
    path = [(0.8, -3 + 0.1 * i) for i in range(60)]
    group, i = social.crossed_group(path, groups)
    assert group is groups[0]
    assert path[i][1] == pytest.approx(-0.5, abs=0.11)
    assert path[social.stop_before(path, i, 0.8)][1] == pytest.approx(path[i][1] - 0.8, abs=0.11)
    assert social.stop_before(path, i, 50) == 0
    around = [(3.0, y) for _, y in path]
    assert social.crossed_group(around, groups) == (None, None)


def test_robot_at_the_edge_of_a_group_can_leave_but_not_pass_between():
    groups = social.find_groups([A, B])
    assert social.crossed_group([(0.8, -0.3), (0.8, -1.0)], groups) == (None, None)
    group, i = social.crossed_group([(0.8, -0.3), (0.8, -0.1), (0.8, 0.1)], groups)
    assert group is groups[0]
    assert i == 2


def test_speed_near_people():
    groups = social.find_groups([A, B])
    assert social.speed_near([A], [], 1.0, 0.0) == 0.35
    assert social.speed_near([A, B], groups, 0.8, 0.0) == 0.25
    assert social.speed_near([A], [], 3.0, 0.0) is None


def test_someone_watching_a_conversation_from_the_side_is_not_in_it():
    talking = [Person(1, -0.9, -8.8, math.radians(-78)), Person(2, -0.9, -10.4, math.pi / 2)]
    (group,) = social.find_groups([*talking, Person(3, 0.9, -9.6, math.pi)])
    assert len(group.members) == 2


def test_middle_of_a_group_is_cheaper_than_next_to_someone():
    line = social.social_cost([A, B], social.find_groups([A, B]), np.array([0.5, 0.8, 1.1]), 0.0)
    assert line[1] < line[0]
    assert line[1] < line[2]
    assert line[1] >= social.PERSONAL_COST
