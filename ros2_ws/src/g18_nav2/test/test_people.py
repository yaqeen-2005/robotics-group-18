"""People tracker and predictor on synthetic walkers (no ROS needed)."""
import math
import random

from g18_nav2.people import Detection, Params, PeopleTracker, predicted_disks

RATE = 10.0                      # LiDAR scans per second
NOISE = 0.05


def scan(rng, *points):
    return [Detection(x + rng.gauss(0, NOISE), y + rng.gauss(0, NOISE)) for x, y in points]


def heading_error(track, angle):
    vx, vy = track.velocity
    return abs(math.remainder(math.atan2(vy, vx) - angle, math.tau))


def walk(tracker, rng, start, velocity, seconds, t0=0.0):
    """Feed one person walking at constant velocity; returns (t, position)."""
    t, (x, y) = t0, start
    for _ in range(int(seconds * RATE)):
        t += 1 / RATE
        x, y = x + velocity[0] / RATE, y + velocity[1] / RATE
        tracker.update(t, scan(rng, (x, y)))
    return t, (x, y)


class Walker:
    """Same motion rules as Walker in final_warehouse/traffic.py."""

    def __init__(self, zone, speed, seed):
        self.zone, self.speed, self.rng = zone, speed, random.Random(seed)
        self.pos = ((zone[0] + zone[1]) / 2, (zone[2] + zone[3]) / 2)
        self.target, self.dwell = None, self.rng.uniform(0.2, 2.0)

    def step(self, dt):
        if self.dwell > 0:
            self.dwell -= dt
            return
        if self.target is None:
            while True:
                xmin, xmax, ymin, ymax = self.zone
                dest = self.rng.uniform(xmin, xmax), self.rng.uniform(ymin, ymax)
                if math.dist(self.pos, dest) > 1.3:
                    self.target = dest
                    break
        d = math.dist(self.pos, self.target)
        if d <= self.speed * dt:
            self.pos, self.target, self.dwell = self.target, None, self.rng.uniform(0.8, 4.5)
        else:
            f = self.speed * dt / d
            self.pos = (self.pos[0] + (self.target[0] - self.pos[0]) * f,
                        self.pos[1] + (self.target[1] - self.pos[1]) * f)


def test_straight_walk_learns_velocity_and_predicts_ahead():
    rng, tracker = random.Random(1), PeopleTracker()
    _, (x, y) = walk(tracker, rng, (0.0, 0.0), (0.5, 0.2), 3.0)
    [track] = tracker.tracks
    assert math.dist(track.velocity, (0.5, 0.2)) < 0.06
    two_s = track.predict(horizon=2.0)[-1]
    assert math.dist((two_s.x, two_s.y), (x + 1.0, y + 0.4)) < 0.15


def test_turn_is_followed_within_a_second():
    rng, tracker = random.Random(2), PeopleTracker()
    t, end = walk(tracker, rng, (0.0, 0.0), (0.6, 0.0), 3.0)
    walk(tracker, rng, end, (0.0, 0.6), 0.8, t0=t)          # sharp left turn
    [track] = tracker.tracks
    assert heading_error(track, math.pi / 2) < math.radians(25)


def test_velocity_beats_assuming_people_stand_still():
    """On warehouse walkers, the CV prediction must clearly help."""
    assert one_second_error(PeopleTracker()) < 0.7 * one_second_error(
        PeopleTracker(Params(stop_speed=99.0)))


def test_stopping_person_is_predicted_to_stay():
    rng, tracker = random.Random(3), PeopleTracker()
    t, end = walk(tracker, rng, (0.0, 0.0), (0.5, 0.0), 3.0)
    walk(tracker, rng, end, (0.0, 0.0), 1.0, t0=t)
    [track] = tracker.tracks
    assert not track.moving
    last = track.predict(horizon=3.0)[-1]
    assert math.dist((last.x, last.y), end) < 0.15


def test_crossing_people_keep_their_ids():
    rng, tracker = random.Random(4), PeopleTracker()
    a, b, t = (-3.0, 0.0), (0.0, -3.0), 0.0
    for _ in range(int(10 * RATE)):            # both reach the origin at t = 6 s
        t += 1 / RATE
        a, b = (a[0] + 0.05, a[1]), (b[0], b[1] + 0.05)
        tracker.update(t, scan(rng, a, b))
    assert len(tracker.tracks) == 2
    for track in tracker.tracks:               # A (moving +x) is still track 1, B track 2
        vx, vy = track.velocity
        assert (track.id == 1) == (vx > vy)


def test_short_occlusion_keeps_the_same_track():
    rng, tracker = random.Random(5), PeopleTracker()
    t, (x, y) = walk(tracker, rng, (0.0, 0.0), (0.5, 0.0), 2.0)
    first = tracker.tracks[0].id
    for _ in range(6):                          # 0.6 s with no detection
        t += 1 / RATE
        x += 0.05
        tracker.update(t, [])
    walk(tracker, rng, (x, y), (0.5, 0.0), 0.5, t0=t)
    assert [tr.id for tr in tracker.tracks] == [first]


def test_out_of_view_tracks_live_longer():
    def survives(in_view):
        rng, tracker = random.Random(6), PeopleTracker()
        t, _ = walk(tracker, rng, (0.0, 0.0), (0.5, 0.0), 2.0)
        for _ in range(int(2.5 * RATE)):
            t += 1 / RATE
            tracker.update(t, [], in_view=lambda x, y: in_view)
        return bool(tracker.tracks)

    assert not survives(True)                  # should have been seen: gone
    assert survives(False)                     # behind the robot: still coasting


def test_a_single_false_detection_never_becomes_a_track():
    tracker = PeopleTracker()
    tracker.update(0.1, [Detection(2.0, 2.0)])
    for k in range(2, 10):
        tracker.update(k / RATE, [])
    assert tracker.tracks == []


def test_uncertainty_grows_and_speed_is_capped():
    rng, tracker = random.Random(7), PeopleTracker()
    walk(tracker, rng, (0.0, 0.0), (3.0, 0.0), 2.0)   # implausibly fast
    [track] = tracker.tracks
    path = track.predict(horizon=3.0)
    sigmas = [w.sigma for w in path]
    assert sigmas == sorted(sigmas)
    x0 = track.position[0]
    assert path[-1].x - x0 <= 1.2 * 3.0 + 1e-6
    disks = predicted_disks(tracker, max_radius=1.0)
    assert disks and max(d[3] for d in disks) <= 1.0


def warehouse_run(tracker, seconds=180):
    """Three walkers in separate zones; yields (track, walker index, truth-in-1s) samples."""
    walkers = [Walker((-6, -1, -3, 3), 0.42, 11), Walker((1, 6, -3, 3), 0.65, 12),
               Walker((-3, 3, 5, 9), 0.72, 13)]
    rng, pending, out, ids = random.Random(8), [], [], {}
    for k in range(int(seconds * RATE)):
        t = (k + 1) / RATE
        for w in walkers:
            w.step(1 / RATE)
        tracker.update(t, scan(rng, *(w.pos for w in walkers)))
        for due, idx, guess in [p for p in pending if abs(p[0] - t) < 1e-6]:
            out.append((guess, walkers[idx].pos))
        pending = [p for p in pending if p[0] > t + 1e-6]
        if t < 3:
            continue
        for track in tracker.tracks:
            idx = min(range(3), key=lambda i: math.dist(track.position, walkers[i].pos))
            ids.setdefault(idx, set()).add(track.id)
            pending.append((round(t + 1.0, 6), idx, track.predict(horizon=1.0)[-1]))
    return out, ids


def one_second_error(tracker):
    out, _ = warehouse_run(tracker)
    return sum(math.dist((g.x, g.y), truth) for g, truth in out) / len(out)


def test_random_walkers_stay_inside_the_predicted_disk():
    """Warehouse-style walkers: the 2-sigma disk 1 s ahead covers the truth."""
    out, ids = warehouse_run(PeopleTracker())
    assert all(len(v) == 1 for v in ids.values())      # no id switches in 3 minutes
    covered = sum(math.dist((g.x, g.y), truth) <= 2 * g.sigma for g, truth in out)
    assert covered / len(out) >= 0.9
