# SteerPy author, 2026.
"""Moving obstacles: cars and pedestrians that follow a route at their own speeds.

A mover does the same on every run. Only two things depend on the car: one with trigger_m waits
until the car comes that close to its first point, and one that would touch the car waits where it
is until it can go on without touching it. To the car it is a rectangle, like any obstacle.

A route point (x, y, speed, wait_s) makes it stand there for wait_s seconds each time it gets there.
A route of two points that loops goes back and forth between them.
"""

import bisect
import math

from .collision import touching
from .geometry import rectangle
from .world_model import WorldModel

# length and width in meters, and the speed when the file gives none, in m/s
KINDS = {
    "car": (4.5, 1.9, 5.0),
    "pedestrian": (0.5, 0.7, 1.4),
}
SAMPLE_M = 0.5            # spacing of the smoothed route
STOPPED = 1e-3            # m/s: slower than this, a mover has stopped for good


class Mover:
    """One moving obstacle. spec: a dict as config.read_world makes it."""

    def __init__(self, spec):
        self.spec = spec
        self.kind = spec["kind"]
        self.length, self.width = spec["length"], spec["width"]
        self.loop = spec["loop"]
        self._samples, self._at_points = _smooth(spec["route"], self.loop)
        self._along = [sample[2] for sample in self._samples]
        self._speeds = [point[2] for point in spec["route"]]
        self._waits = [point[3] if len(point) > 3 else 0.0 for point in spec["route"]]
        self.total = self._samples[-1][2]
        self.walked = 0.0          # meters along the route
        self.started_at = None     # seconds, once it may start
        self.waits_until = None    # seconds, while it stands at a route point
        self.speed = 0.0
        self.x, self.y, self.heading_deg = self._pose(0.0)

    def step(self, time, dt, car_box):
        """Move on by one step, unless it has not started yet or would touch car_box."""
        spec = self.spec
        if self.started_at is None and _within(spec["trigger_m"], car_box, spec["route"][0]):
            self.started_at = time
        if self.started_at is None or time < self.started_at + spec["start_s"]:
            self.speed = 0.0
            return
        if self.waits_until is not None and time < self.waits_until:
            self.speed = 0.0
            return
        self.waits_until = None
        speed = self.speed_at(self.walked)
        walked = self.walked + speed * dt
        if not self.loop:
            walked = min(walked, self.total)
        stop = self._wait_on_the_way(self.walked, walked)
        if stop:
            walked = stop[0]
        pose = self._pose(walked)
        if touching(car_box, rectangle(*pose, self.length, self.width)):
            self.speed = 0.0
            return
        self.speed = (walked - self.walked) / dt
        self.walked = walked
        self.x, self.y, self.heading_deg = pose
        if stop:
            self.waits_until = time + stop[1]

    def _wait_on_the_way(self, start, end):
        """(meters along the route, seconds) of the first route point with a wait after start, up to end; or None."""
        laps = (0.0,)
        if self.loop:
            lap = math.floor(start / self.total) * self.total
            laps = (lap, lap + self.total)
        for lap in laps:
            for at, wait in zip(self._at_points, self._waits):
                if wait > 0 and start < lap + at <= end:
                    return lap + at, wait
        return None

    def speed_at(self, walked):
        """The speed of the route at this distance along it: from one point's speed to the next, in a straight line."""
        if self.loop:
            walked %= self.total
        at, speeds = self._at_points, self._speeds
        for i in range(len(at) - 1):
            if walked <= at[i + 1]:
                share = (walked - at[i]) / max(1e-9, at[i + 1] - at[i])
                speed = speeds[i] + (speeds[(i + 1) % len(speeds)] - speeds[i]) * share
                return speed if speed > STOPPED else 0.0
        return speeds[0] if self.loop else 0.0

    @property
    def box(self):
        return rectangle(self.x, self.y, self.heading_deg, self.length, self.width)

    def seen(self):
        """What the planner gets: where it is now, not where it will go."""
        return {
            "kind": self.kind,
            "x": self.x,
            "y": self.y,
            "length": self.length,
            "width": self.width,
            "heading_deg": self.heading_deg,
            "speed": self.speed,
        }

    def drawn(self):
        """What the page needs each frame: [x, y, heading_deg, speed, walked]."""
        return [self.x, self.y, self.heading_deg, self.speed, self.walked]

    def _pose(self, walked):
        samples = self._samples
        if self.loop:
            walked %= self.total
        # the first sample at or past `walked`, and the one before it
        i = bisect.bisect_left(self._along, walked, 1)
        if i == len(samples):
            (x0, y0, _), (x1, y1, _) = samples[-2:]
            return x1, y1, math.degrees(math.atan2(y1 - y0, x1 - x0))
        (x0, y0, d0), (x1, y1, d1) = samples[i - 1], samples[i]
        share = (walked - d0) / max(1e-9, d1 - d0)
        heading = math.degrees(math.atan2(y1 - y0, x1 - x0))
        return x0 + (x1 - x0) * share, y0 + (y1 - y0) * share, heading


def _within(trigger_m, car_box, point):
    if trigger_m is None:
        return True
    return math.dist(car_box[:2], point[:2]) <= trigger_m


def _smooth(route, loop):
    """The route as a smooth line through its points, as the road is: [(x, y, meters from the start)],
    and how far along it each route point is."""
    points = [point[:2] for point in route]
    n = len(points)
    get = (lambda i: points[i % n]) if loop else (lambda i: points[max(0, min(n - 1, i))])
    spans = [(get(i - 1), get(i), get(i + 1), get(i + 2)) for i in range(n if loop else n - 1)]

    samples, at_points = [], []
    walked = 0.0
    for p0, p1, p2, p3 in spans:
        count = max(2, math.ceil(math.dist(p1, p2) / SAMPLE_M))
        for k in range(count):
            x, y = WorldModel._catmull_rom_point(p0, p1, p2, p3, k / count)
            if samples:
                walked += math.dist(samples[-1][:2], (x, y))
            samples.append((x, y, walked))
            if k == 0:
                at_points.append(walked)      # the span starts at route point p1
    last = points[0] if loop else points[-1]
    walked += math.dist(samples[-1][:2], last)
    samples.append((*last, walked))
    at_points.append(walked)
    return samples, at_points
