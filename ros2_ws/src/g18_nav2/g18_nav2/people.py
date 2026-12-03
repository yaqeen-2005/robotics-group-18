"""Track people and predict where they will walk next (no ROS needed).

Input: person detections in the map frame (LiDAR cluster centres, optionally
confirmed by YOLO), one batch per scan.  Output: tracks with stable ids and,
for each, a short-horizon prediction whose uncertainty grows with time.

Each track is a constant-velocity Kalman filter.  People in the warehouse walk
straight to a random target, stop, then head somewhere new.  No model can see
those changes coming, so instead the process noise is tuned (on a replica of
the Webots walker) so that a track re-converges within about half a second of
a turn or stop, and the predicted uncertainty is calibrated: the 2-sigma disk
1 s ahead contains the person >= 92 % of the time for walkers at 0.4-0.9 m/s
(demo worlds 0.38-0.72, final_warehouse 0.76-0.92).  A separate manoeuvre
detector was tried and made no measurable difference at this tuning.
"""
import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, NamedTuple, Optional, Sequence

import numpy as np

H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])


@dataclass
class Detection:
    x: float
    y: float
    sigma: float = 0.08   # position noise of the cluster centre, metres


class Waypoint(NamedTuple):
    t: float              # seconds ahead
    x: float
    y: float
    sigma: float          # 1-sigma position uncertainty (largest axis), metres


@dataclass
class Params:
    accel_noise: float = 0.45     # m/s^2; tuned, see the module docstring
    max_speed: float = 1.2        # m/s, cap for predictions
    stop_speed: float = 0.12      # below this a person is predicted to stand
    gate_dist: float = 1.0        # metres, hard limit on association
    confirm_hits: int = 3
    max_age: float = 1.0          # s without a detection while in view
    max_age_unseen: float = 4.0   # s while outside the sensor's view
    init_speed_sigma: float = 0.8
    mover_distance: float = 0.6   # m a track must travel before it counts as a mover
    mover_idle: float = 6.0       # s standing still before a mover is dropped again
    report_unseen: float = 1.0    # s unseen before a mover is no longer reported (the
                                  # track is kept for re-matching): coasting at the old
                                  # velocity was most of the remaining false reports
                                  # (walkers stop for at most 4.5 s at a target)


@dataclass
class Track:
    id: int
    x: np.ndarray                 # [px, py, vx, vy]
    P: np.ndarray
    stamp: float
    last_seen: float
    hits: int = 1
    confirmed: bool = False
    origin: tuple = (0.0, 0.0)    # first detection
    travelled: float = 0.0        # furthest distance from origin so far, metres
    last_moved: float = 0.0       # stamp when the track was last seen walking
    params: Params = field(default_factory=Params, repr=False)

    @property
    def position(self):
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self):
        return float(self.x[2]), float(self.x[3])

    @property
    def speed(self):
        return math.hypot(self.x[2], self.x[3])

    @property
    def moving(self):
        return self.speed >= self.params.stop_speed

    def propagate(self, dt):
        if dt <= 0:
            return
        self.x, self.P = _step(self.x, self.P, dt, self.params.accel_noise)
        self.stamp += dt

    def correct(self, det: Detection):
        R = np.eye(2) * det.sigma ** 2
        y = np.array([det.x, det.y]) - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        self.P = (self.P + self.P.T) / 2
        self.hits += 1
        self.last_seen = self.stamp
        if self.hits >= self.params.confirm_hits:
            self.confirmed = True
        self.travelled = max(self.travelled, math.dist(self.origin, (det.x, det.y)))
        if self.moving:
            self.last_moved = self.stamp

    @property
    def mover(self):
        """Walked somewhere recently: a person (or vehicle), not a rack leg.

        Standing still longer than any walker pauses drops the label again;
        otherwise a track that once moved and then latched onto a static
        cluster (e.g. where a forklift just left) stays a "person" for ever.
        """
        p = self.params
        return (self.confirmed and self.travelled >= p.mover_distance
                and self.stamp - self.last_moved <= p.mover_idle
                and self.stamp - self.last_seen <= p.report_unseen)

    def predict(self, horizon=3.0, step=0.25) -> List[Waypoint]:
        """Mean path and growing uncertainty for the next `horizon` seconds."""
        p = self.params
        x, P = self.x.copy(), self.P.copy()
        speed = math.hypot(x[2], x[3])
        if speed < p.stop_speed:
            x[2:] = 0.0                    # standing: stay, but stay uncertain
        elif speed > p.max_speed:
            x[2:] *= p.max_speed / speed
        out, t = [], 0.0
        for _ in range(int(round(horizon / step))):
            x, P = _step(x, P, step, p.accel_noise)
            t += step
            sigma = math.sqrt(max(np.linalg.eigvalsh(P[:2, :2])))
            out.append(Waypoint(round(t, 6), float(x[0]), float(x[1]), sigma))
        return out


class PeopleTracker:
    """Multi-person tracker: greedy association ordered by Mahalanobis distance."""

    def __init__(self, params: Optional[Params] = None):
        self.params = params or Params()
        self._tracks: List[Track] = []
        self._next_id = 1

    @property
    def tracks(self) -> List[Track]:
        return [t for t in self._tracks if t.confirmed]

    @property
    def movers(self) -> List[Track]:
        """Confirmed tracks that have moved; a LiDAR-only person must move first.

        A warehouse is full of person-sized clusters (rack legs, pallet
        corners).  They are tracked too, so they cannot steal a walker's
        detections, but only tracks that have travelled count as people.
        """
        return [t for t in self._tracks if t.mover]

    def update(self, stamp: float, detections: Sequence[Detection],
               in_view: Optional[Callable[[float, float], bool]] = None) -> List[Track]:
        """Advance every track to `stamp` and fold in this scan's detections.

        `in_view(x, y)` tells whether the sensor could have seen that point;
        tracks outside it are kept alive longer (the LiDAR only sees forward).
        """
        p = self.params
        for track in self._tracks:
            track.propagate(stamp - track.stamp)

        pairs = []
        for ti, track in enumerate(self._tracks):
            for di, det in enumerate(detections):
                z = np.array([det.x, det.y])
                if math.dist(track.position, (det.x, det.y)) > p.gate_dist:
                    continue
                # Everything inside the hard gate is a candidate, best-explained
                # first, so a person who just turned still matches their track.
                pairs.append((_nis(track.x, track.P, z, np.eye(2) * det.sigma ** 2), ti, di))
        used_t, used_d = set(), set()
        for _, ti, di in sorted(pairs):
            if ti in used_t or di in used_d:
                continue
            used_t.add(ti)
            used_d.add(di)
            self._tracks[ti].correct(detections[di])

        alive = []
        for ti, track in enumerate(self._tracks):
            age = stamp - track.last_seen
            if not track.confirmed and ti not in used_t:
                continue                          # tentative tracks get no slack
            visible = in_view is None or in_view(*track.position)
            if age <= (p.max_age if visible else p.max_age_unseen):
                alive.append(track)
        for di, det in enumerate(detections):
            if di not in used_d:
                alive.append(self._spawn(stamp, det))
        self._tracks = alive
        return self.tracks

    def predictions(self, horizon=3.0, step=0.25) -> Dict[int, List[Waypoint]]:
        return {t.id: t.predict(horizon, step) for t in self.tracks}

    def _spawn(self, stamp, det):
        p = self.params
        P = np.diag([det.sigma ** 2, det.sigma ** 2,
                     p.init_speed_sigma ** 2, p.init_speed_sigma ** 2])
        track = Track(self._next_id, np.array([det.x, det.y, 0.0, 0.0]), P,
                      stamp, stamp, origin=(det.x, det.y), params=p)
        track.confirmed = p.confirm_hits <= 1
        self._next_id += 1
        return track


def predicted_disks(tracker: PeopleTracker, horizon=3.0, step=0.25,
                    person_radius=0.36, k=2.0, max_radius=1.5):
    """(t, x, y, radius, track id) keep-out disks for a costmap or a planner.

    radius = body + k sigma, capped: past the cap the guess says little and
    marking a huge disk would only freeze the robot.
    """
    disks = []
    for track in tracker.movers:
        for w in track.predict(horizon, step):
            r = person_radius + k * w.sigma
            if r > max_radius:
                break
            disks.append((w.t, w.x, w.y, r, track.id))
    return disks


def _step(x, P, dt, accel_noise):
    F = np.eye(4)
    F[0, 2] = F[1, 3] = dt
    q = accel_noise ** 2
    a, b, c = dt ** 3 / 3, dt ** 2 / 2, dt
    Q = q * np.array([[a, 0, b, 0], [0, a, 0, b], [b, 0, c, 0], [0, b, 0, c]])
    return F @ x, F @ P @ F.T + Q


def _nis(x, P, z, R):
    y = z - H @ x
    S = H @ P @ H.T + R
    return float(y @ np.linalg.solve(S, y))
