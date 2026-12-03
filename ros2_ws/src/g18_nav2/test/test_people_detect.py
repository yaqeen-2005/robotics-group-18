"""LiDAR clustering, mover gating and the costmap mask (no ROS needed)."""
import math

from g18_nav2.people import Detection, PeopleTracker
from g18_nav2.people_detect import candidates, disk_value, rasterize

# The robot's LiDAR: 360 rays over the front 180 degrees, 12 m.
N, AMIN, MAXR = 360, -math.pi / 2, 12.0
INC = math.pi / (N - 1)


def raycast(circles=(), wall_x=None):
    """Ranges from the sensor at the origin to circles (x, y, r) and a wall x = wall_x."""
    out = []
    for i in range(N):
        a = AMIN + i * INC
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        if wall_x is not None and dx > 1e-6:
            best = wall_x / dx
        for cx, cy, r in circles:
            b = dx * cx + dy * cy
            disc = b * b - (cx * cx + cy * cy - r * r)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        out.append(best)
    return out


def test_person_is_found_and_wall_is_not():
    found = candidates(raycast([(3.0, 1.0, 0.3)], wall_x=6.0), AMIN, INC, 0.1, MAXR)
    assert len(found) == 1
    assert math.dist(found[0], (3.0, 1.0)) < 0.15


def test_two_people_side_by_side_are_two_candidates():
    found = candidates(raycast([(3.0, 0.5, 0.25), (3.0, -0.5, 0.25)]), AMIN, INC, 0.1, MAXR)
    assert len(found) == 2


def test_far_person_still_has_enough_returns():
    found = candidates(raycast([(8.0, 0.0, 0.3)]), AMIN, INC, 0.1, MAXR)
    assert len(found) == 1


def test_only_a_walking_cluster_becomes_a_mover():
    tracker = PeopleTracker()
    leg, person = (4.0, -2.0), [2.0, 2.0]
    for k in range(1, 41):                     # 4 s: the person walks 2 m, the leg stays
        person[0] += 0.05
        tracker.update(k / 10, [Detection(*leg), Detection(*person)])
    assert len(tracker.tracks) == 2
    [mover] = tracker.movers
    assert math.dist(mover.position, person) < 0.15


def test_mask_near_term_is_lethal_and_later_fades():
    assert disk_value(0.25) == 100 and disk_value(0.5) == 100
    assert 100 > disk_value(1.0) > disk_value(2.0) > disk_value(3.0) >= 30
    m = rasterize([(0.25, 2.0, 0.0, 0.5, 1), (2.0, 4.0, 0.0, 0.5, 1)], resolution=0.1)

    def at(x, y):
        return m.data[int((y - m.origin_y) / m.resolution) * m.width
                      + int((x - m.origin_x) / m.resolution)]

    assert at(2.0, 0.0) == 100
    assert at(4.0, 0.0) == disk_value(2.0)
    assert at(3.0, 0.0) == 0                   # between the disks: no extra cost


def test_mask_never_covers_the_robot():
    m = rasterize([(0.25, 0.5, 0.0, 0.6, 1)], resolution=0.1, robot=(0.0, 0.0))

    def at(x, y):
        return m.data[int((y - m.origin_y) / m.resolution) * m.width
                      + int((x - m.origin_x) / m.resolution)]

    assert at(0.05, 0.05) == 0
    assert at(1.0, 0.0) == 100                 # the far side of the person is still marked


def test_mask_never_marks_unknown():
    """-1 is "unknown" in an OccupancyGrid; A* treats unknown as an obstacle."""
    assert rasterize([]).data == [0]
    m = rasterize([(0.25, 0.5, 0.0, 0.6, 1), (2.0, 3.0, 1.0, 0.8, 1)], robot=(0.0, 0.0))
    assert min(m.data) == 0


def test_a_cluster_with_something_nearer_beside_it_is_not_a_person():
    """A wall piece peeking out behind a nearer box is not standing in the open."""
    ranges = raycast([(2.0, 0.0, 0.5), (2.9, 0.68, 0.25)])
    found = candidates(ranges, AMIN, INC, 0.1, MAXR)
    assert not any(math.dist(f, (2.9, 0.68)) < 0.3 for f in found)


def test_people_beyond_eight_metres_are_ignored():
    assert candidates(raycast([(10.0, 0.0, 0.3)]), AMIN, INC, 0.1, MAXR) == []


def test_a_mover_that_stops_for_good_is_dropped():
    tracker = PeopleTracker()
    x, t = 0.0, 0.0
    for _ in range(30):                        # walk 1.5 m in 3 s
        t += 0.1
        x += 0.05
        tracker.update(t, [Detection(x, 0.0)])
    assert tracker.movers
    for _ in range(40):                        # 4 s still: a walker's pause, keep it
        t += 0.1
        tracker.update(t, [Detection(x, 0.0)])
    assert tracker.movers
    for _ in range(40):                        # 8 s in total: no walker pauses that long
        t += 0.1
        tracker.update(t, [Detection(x, 0.0)])
    assert not tracker.movers


def test_a_mover_out_of_sight_is_kept_but_not_reported():
    tracker = PeopleTracker()
    x, t = 0.0, 0.0
    for _ in range(30):
        t += 0.1
        x += 0.05
        tracker.update(t, [Detection(x, 0.0)])
    [mover] = tracker.movers
    for _ in range(15):                        # 1.5 s behind the robot
        t += 0.1
        tracker.update(t, [], in_view=lambda px, py: False)
    assert tracker.movers == [] and [tr.id for tr in tracker.tracks] == [mover.id]
    t += 0.1
    tracker.update(t, [Detection(x + 0.75, 0.0)])   # back in view: same track again
    assert [m.id for m in tracker.movers] == [mover.id]
