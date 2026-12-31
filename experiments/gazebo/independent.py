"""Per-robot progress with acknowledgements only at spatial conflicts."""

from math import cos, dist, sin

from .control import Fleet, HEADER, NS, ROBOTS, ZERO, steer
from .dependencies import dependencies

# Keep the original nine-drive comparison and player bound to their archive.
POLICIES = ('barrier', 'local', 'stress')
FACTORS = {'local': (False, False), 'delay': (True, False),
           'offset': (False, True), 'stress': (True, True)}
TRIAL_POLICIES = ('barrier', *FACTORS)
STEP_HEADER = [HEADER[0], *(r+'_steps' for r in ROBOTS), *HEADER[2:]]


def delay_ns(robot, step):
    """Reproducible 80–320 ms delay on a completed-step notification."""
    return (4 + (7*step + 3*ROBOTS.index(robot)) % 13) * 20_000_000


def displaced(poses, elapsed_s):
    """Four millimetres of slowly rotating position error per robot."""
    result = {}
    for i, r in enumerate(ROBOTS):
        x, y, yaw = poses[r]
        angle = .17*elapsed_s + 2*i
        result[r] = (x+.004*cos(angle), y+.004*sin(angle), yaw)
    return result


class IndependentFleet(Fleet):
    """Release a step when every conflicting earlier move has cleared.

    Completion messages become visible on the next sample at the earliest.
    Evaluating every release against the same snapshot avoids dependence on
    robot iteration order. Each vehicle still follows its entire planned route,
    including explicit waits and service intervals.
    """

    def __init__(self, plan, *, stress=False, delay=False, offset=False):
        super().__init__(plan)
        self.delay = stress or delay
        self.offset = stress or offset
        self.needs = dependencies(plan)
        self.times = {r: [] for r in ROBOTS}
        self.settling = dict.fromkeys(ROBOTS)
        self.blocked_ns = dict.fromkeys(ROBOTS, 0)
        self.tick = (0, 0, 0)
        self.limits = tuple(len(self.paths[r])-1 for r in ROBOTS)

    @property
    def done(self):
        return self.tick == self.limits and bool(self.boundaries)

    def _clear(self, r, step, stamp):
        for peer, required in self.needs[r, step]:
            if required >= len(self.times[peer]):
                return False
            delay = delay_ns(peer, required) if self.delay else 0
            if stamp < self.times[peer][required] + delay:
                return False
        return True

    def step(self, stamp, poses):
        last = self.last
        # Preserve the ground-truth emergency stop for every policy.
        self._observe(stamp, poses)
        if last is None:
            for times in self.times.values():
                times.append(stamp)
        if self.offset:
            poses = displaced(poses, (stamp-self.boundaries[0])/NS)
        if not self.done and stamp-self.boundaries[-1] > 10*NS:
            raise TimeoutError(f'No vehicle advanced past {self.tick}')
        commands = dict.fromkeys(ROBOTS, ZERO)
        finished = []
        for r, current, limit in zip(ROBOTS, self.tick, self.limits):
            origin = self.target(r, current)
            if current == limit or not self._clear(r, current+1, stamp):
                if dist(poses[r][:2], origin) > .020:
                    raise RuntimeError(f'{r} drifted while waiting at {current}')
                if current != limit and last is not None:
                    self.blocked_ns[r] += stamp-last
                continue
            target = self.target(r, current+1)
            if target == origin:
                if dist(poses[r][:2], origin) > .020:
                    raise RuntimeError(f'{r} drifted during a hold')
            else:
                commands[r] = steer(poses[r], target)
            if commands[r] != ZERO:
                self.settling[r] = None
                continue
            if self.settling[r] is None:
                self.settling[r] = stamp
            if stamp-self.times[r][-1] >= NS and stamp-self.settling[r] >= 120_000_000:
                finished.append(r)

        if finished:
            for r in finished:
                self.times[r].append(stamp)
                self.settling[r] = None
            self.tick = tuple(len(self.times[r])-1 for r in ROBOTS)
            self.boundaries.append(stamp)
        return commands


def controller(plan, policy):
    if policy == 'barrier':
        return Fleet(plan)
    if policy not in FACTORS:
        raise ValueError(f'Unknown policy {policy}')
    delay, offset = FACTORS[policy]
    return IndependentFleet(plan, delay=delay, offset=offset)
