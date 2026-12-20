# SteerPy author, 2026.
"""Moving obstacles: cars and pedestrians that follow a route at their own speeds.

A mover does the same on every run. What it does depends on the car, and on the other movers, in five
ways only:
- one with trigger_m waits until the car comes that close to its first point, and then goes;
- a pedestrian standing at a route point (or at its first point, without trigger_m) does not step
  off while the car, or another car that is moving, is within CURB_WAIT_M of the way to its next
  point, as a person at the curb lets a car that is already close go first;
- a car that has waited at a route point (a stop line) does not go on while the car, or another car
  that is moving, is within STOP_LINE_WAIT_M of the way to its next point;
- a car slows down for anyone, the car, a pedestrian or another car, on the next YIELD_M of its route or
  about to step onto it (within YIELD_SIDE_M of its sides, or a pedestrian within YIELD_AHEAD_S of
  walking there), to stand YIELD_GAP_M short of them, and speeds up again gently once they are gone;
- one that would touch the car waits where it is until it can go on without touching it; so does a
  pedestrian who would touch another car, and a car that would touch anyone. One that touches
  someone already may still move away from them.
To the car it is a rectangle, like any obstacle.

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
CURB_WAIT_M = 10.0        # a pedestrian at a route point waits while a car's front is this close to its way on
STOP_LINE_WAIT_M = 20.0   # a car at a stop line waits while a car's front is this close to its way on
MOVING = 0.1              # m/s: a car slower than this is not one to wait for at the curb or stop line
YIELD_M = 10.0            # a car looks this far along its route for someone in its way
YIELD_GAP_M = 2.0         # and stands this far short of them
YIELD_SIDE_M = 0.5        # someone this close to the side of its way is about to step onto it
YIELD_AHEAD_S = 2.0       # and a pedestrian is where they walk in this many seconds, too
YIELD_BRAKE = 3.0         # m/s^2: how hard it slows down for them
YIELD_ACCEL = 2.0         # m/s^2: how fast it speeds up again after
LOOK_STEP_M = 0.5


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
        # standing at a route point, and waiting for a close car to pass: not at the start of a mover
        # with trigger_m, which steps out on cue
        self.at_point = spec["trigger_m"] is None
        self.at_stop_line = False  # a car, from the end of its wait at a route point until it goes on
        self.speed = 0.0
        self.yielding = False      # a car, slowed down for someone in its way, until it is back up to speed
        self.x, self.y, self.heading_deg = self._pose(0.0)

    def step(self, time, dt, car_box, movers=()):
        """Move on by one step, unless it has not started yet or would touch car_box.
        movers: all of them, this one too, for whom to wait at the curb or to slow down for."""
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
        others = [mover for mover in movers if mover is not self]
        cars = [car_box] + [mover.box for mover in others if mover.kind == "car" and mover.speed > MOVING]
        if self.kind == "pedestrian" and self.at_point:
            if any(self._near_way_on(box, CURB_WAIT_M) for box in cars):
                self.speed = 0.0
                return
        if self.at_stop_line:
            if any(self._near_way_on(box, STOP_LINE_WAIT_M) for box in cars):
                self.speed = 0.0
                return
        speed = self.speed_at(self.walked)
        if self.kind == "car":
            speed = self._yield(speed, dt, [car_box] + [mover.coming() for mover in others])
        walked = self.walked + speed * dt
        if not self.loop:
            walked = min(walked, self.total)
        stop = self._wait_on_the_way(self.walked, walked)
        if stop:
            walked = stop[0]
        pose = self._pose(walked)
        box = rectangle(*pose, self.length, self.width)
        # a pedestrian waits rather than walk into a car; a car rather than drive into anyone
        in_the_way = [car_box] + [mover.box for mover in others if self.kind == "car" or mover.kind == "car"]
        if any(touching(other, box) and _closer(pose, (self.x, self.y), other) for other in in_the_way):
            self.speed = 0.0
            return
        self.speed = (walked - self.walked) / dt
        self.at_point = bool(stop) or walked == self.walked
        self.at_stop_line = self.kind == "car" and (bool(stop) or self.at_stop_line and walked == self.walked)
        self.walked = walked
        self.x, self.y, self.heading_deg = pose
        if stop:
            self.waits_until = time + stop[1]

    def _yield(self, speed, dt, boxes):
        """The speed with room to stop YIELD_GAP_M short of the first of boxes on its way, and no faster
        than YIELD_ACCEL allows after slowing down for one."""
        room = self._room_ahead(boxes)
        if room is not None:
            speed = min(speed, math.sqrt(2 * YIELD_BRAKE * max(0.0, room - YIELD_GAP_M)))
        if self.yielding or room is not None:
            speed = min(speed, self.speed + YIELD_ACCEL * dt)
        self.yielding = room is not None or speed < self.speed_at(self.walked) - 1e-6
        return speed

    def _room_ahead(self, boxes):
        """Meters it can go along its route before it touches one of boxes, if one is within YIELD_M; else None.
        Someone already beside it is not in its way: they wait for it to pass."""
        here = rectangle(self.x, self.y, self.heading_deg, self.length, self.width + 2 * YIELD_SIDE_M)
        boxes = [box for box in boxes if not touching(here, box)]
        if not boxes:
            return None
        ahead = LOOK_STEP_M
        while ahead <= YIELD_M:
            walked = self.walked + ahead
            if not self.loop and walked > self.total:
                return None
            box = rectangle(*self._pose(walked), self.length, self.width + 2 * YIELD_SIDE_M)
            if any(touching(box, other) for other in boxes):
                return ahead
            ahead += LOOK_STEP_M
        return None

    def _near_way_on(self, car_box, within):
        """Whether a car's front is within `within` meters of the straight way from here to the next route
        point. Not a car behind it, which waits for it, as one queued behind a car at a stop line."""
        route, at = self.spec["route"], self._at_points
        walked = self.walked % self.total if self.loop else self.walked
        following = next((i for i, a in enumerate(at) if a > walked + 1e-6), None)
        if following is None:
            return False
        x, y = route[following % len(route)][:2]
        distance, share = _distance_to_segment(car_box[:2], (self.x, self.y), (x, y))
        return share > 0 and distance - car_box[4] <= within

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

    def coming(self):
        """The box, and for a pedestrian also where they walk in the next YIELD_AHEAD_S, for a car to yield to."""
        if self.kind != "pedestrian" or self.speed <= MOVING:
            return self.box
        ahead = self.speed * YIELD_AHEAD_S
        heading = math.radians(self.heading_deg)
        x, y = self.x + math.cos(heading) * ahead / 2, self.y + math.sin(heading) * ahead / 2
        return rectangle(x, y, self.heading_deg, self.length + ahead, self.width)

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


def _distance_to_segment(point, a, b):
    """Meters from point to the segment from a to b, and how far along it point is: below 0 before a."""
    (px, py), (ax, ay), (bx, by) = point, a, b
    dx, dy = bx - ax, by - ay
    share = ((px - ax) * dx + (py - ay) * dy) / max(1e-9, dx * dx + dy * dy)
    nearest = max(0.0, min(1.0, share))
    return math.dist((px, py), (ax + nearest * dx, ay + nearest * dy)), share


def _closer(pose, now, other):
    """Whether moving from now to pose comes closer to the middle of the other box."""
    return math.dist(pose[:2], other[:2]) < math.dist(now, other[:2])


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
