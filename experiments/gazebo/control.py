"""Barrier controller for three simulated differential drives, independent of ROS."""

from itertools import combinations
from math import atan2, dist, hypot, isfinite, pi, remainder, tau

ROBOTS = ('R1', 'R2', 'R3')
NS = 1_000_000_000
ZERO = (0., 0.)
STOP_M = .010
GUARD_M = .360
MAX_GAP_NS = 100_000_000
HEADER = ['stamp_ns', 'completed_ticks'] + [
    f'{robot}_{name}' for robot in ROBOTS for name in ('x_m', 'y_m', 'yaw_rad', 'v_m_s', 'w_rad_s')
]


def xy(cell):
    """Grid coordinates grow down, Gazebo world Y grows up."""
    return (cell[0]+.5)*.2, -(cell[1]+.5)*.2


def steer(pose, target):
    """Face the next cell and approach its center. Reverse for turns over 90°."""
    x, y, yaw = pose
    dx, dy = target[0]-x, target[1]-y
    d = hypot(dx, dy)
    if d <= STOP_M:
        return ZERO
    error = remainder(atan2(dy, dx)-yaw, tau)
    reverse = abs(error) > pi/2
    if reverse:
        error = remainder(error+pi, tau)
    v = min(.20, 3.0*d) if abs(error) < .115 else 0.
    return (-v if reverse else v), max(-1.45, min(1.45, 4.5*error))


def closest(poses):
    return min((dist(poses[a][:2], poses[b][:2]), a, b) for a, b in combinations(ROBOTS, 2))


class Fleet:
    """One move or hold per tick. Only advance when all three are at rest together."""

    def __init__(self, plan):
        self.paths = {r['robot_id']: [xy(c) for c in r['cells']] for r in plan['routes']}
        if (len(plan['routes']) != len(ROBOTS) or set(self.paths) != set(ROBOTS)
                or not all(self.paths.values())):
            raise ValueError('Expected a nonempty trajectory for each of R1, R2, R3')
        self.finish = max(map(len, self.paths.values())) - 1
        self.tick = 0
        self.boundaries = []
        self.settling = None
        self.last = None

    def target(self, robot, tick):
        path = self.paths[robot]
        return path[min(tick, len(path)-1)]

    @property
    def done(self):
        return self.tick == self.finish and bool(self.boundaries)

    def _observe(self, stamp, poses):
        if type(stamp) is not int or stamp < 0:
            raise ValueError('Expected a nonnegative integer simulation stamp')
        if set(poses) != set(ROBOTS) or not all(len(p) == 3 and all(map(isfinite, p))
                                                for p in poses.values()):
            raise ValueError('Incomplete or invalid synchronized poses')
        if self.last is None:
            for r in ROBOTS:
                if dist(self.target(r, 0), poses[r][:2]) > STOP_M:
                    raise ValueError(f'{r} not at its planned spawn')
            self.boundaries.append(stamp)
        elif not 0 < stamp-self.last <= MAX_GAP_NS:
            raise ValueError('Out of order or missing synchronized samples')
        self.last = stamp
        d, a, b = closest(poses)
        if d < GUARD_M:
            raise RuntimeError(f'Stop at {stamp}: {a}, {b} only {d:.4f} m apart')

    def step(self, stamp, poses):
        self._observe(stamp, poses)
        if self.done:
            return dict.fromkeys(ROBOTS, ZERO)
        if stamp-self.boundaries[-1] > 10*NS:
            raise TimeoutError(f'No progress at tick {self.tick}: {poses}')
        commands = {}
        for r in ROBOTS:
            current, target = self.target(r, self.tick), self.target(r, self.tick+1)
            if current == target:
                if dist(poses[r][:2], target) > .020:
                    raise RuntimeError(f'{r} drifted during a hold')
                commands[r] = ZERO
            else:
                commands[r] = steer(poses[r], target)
        if any(command != ZERO for command in commands.values()):
            self.settling = None
        else:
            if self.settling is None:
                self.settling = stamp
            # A service tick always gets at least one simulated second. A movement
            # tick may take longer, including turning, braking and settling.
            if stamp-self.boundaries[-1] >= NS and stamp-self.settling >= 120_000_000:
                self.tick += 1
                self.boundaries.append(stamp)
                self.settling = None
        return commands
