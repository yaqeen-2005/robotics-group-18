"""Escape planner on synthetic costmaps (no ROS needed)."""
import math

import numpy as np

from g18_nav2.escape import LETHAL, UNKNOWN, Grid, Scorer, motion_pose, plan_escape

LONG = [(0.95, 0.65), (0.95, -0.65), (-0.95, -0.65), (-0.95, 0.65)]   # long pallet + padding
RES = 0.05


def grid(fill=0, size=8.0):
    n = int(size / RES)
    return Grid(np.full((n, n), fill, dtype=np.uint8), RES, -size / 2, -size / 2)


def block(g, x0, x1, y0, y1, cost=LETHAL):
    i0, i1 = int((x0 - g.ox) / RES), int((x1 - g.ox) / RES)
    j0, j1 = int((y0 - g.oy) / RES), int((y1 - g.oy) / RES)
    g.data[j0:j1, i0:i1] = cost


def scorer(g):
    return Scorer(LONG, [(g, (0.0, 0.0, 0.0))], RES / 2)


def test_motion_pose_arcs_end_where_expected():
    x, y, th = motion_pose(0.5, math.radians(30), 1.0)
    assert math.isclose(th, math.radians(30)) and x > 0 and y > 0
    x, y, th = motion_pose(-0.3, 0.0, 1.0)
    assert (x, y, th) == (-0.3, 0.0, 0.0)


def test_free_and_far_from_anything_stays_put():
    assert plan_escape(scorer(grid())) is None


def test_corner_in_a_wall_on_the_right_backs_or_turns_away():
    g = grid()
    block(g, 0.5, 2.0, -2.0, -0.55)            # wall nibbling the front-right corner
    s = scorer(g)
    assert s((0.0, 0.0, 0.0))[0] > 0
    length, turn, hits, _ = plan_escape(s)
    assert hits == 0
    end = motion_pose(length, turn, 1.0)
    assert end[0] < 0 or end[1] > 0             # went back, or swung left, away from it


def test_nose_against_a_wall_reverses():
    g = grid()
    block(g, 0.9, 2.0, -2.0, 2.0)               # wall right at the nose
    length, turn, hits, _ = plan_escape(scorer(g))
    assert length < 0 and hits == 0


def test_never_reverses_into_unknown():
    g = grid(fill=UNKNOWN)
    block(g, -0.94, 2.0, -2.0, 2.0, cost=0)     # only what is under and ahead of the robot is known
    block(g, 0.9, 2.0, -2.0, 2.0)               # and the nose touches a wall
    plan = plan_escape(scorer(g))
    assert plan is None or plan[0] >= 0


def test_boxed_in_gives_up():
    g = grid()                                  # 5 cm gap all round: every motion touches a wall
    block(g, 1.0, 2.0, -2.0, 2.0)
    block(g, -2.0, -1.0, -2.0, 2.0)
    block(g, -2.0, 2.0, 0.7, 2.0)
    block(g, -2.0, 2.0, -2.0, -0.7)
    assert plan_escape(scorer(g)) is None
