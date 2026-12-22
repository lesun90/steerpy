# SteerPy author, 2026.
"""Distances on a road: nearest path point, offset from the path, and LiDAR rays."""

import math

# A beam that starts off the road or inside an obstacle still reports a positive distance.
MIN_HIT_M = 0.01


def rectangle(x, y, heading_deg, length, width):
    """(x, y, cos, sin, half length, half width), the form that the code below works with."""
    heading = math.radians(heading_deg)
    return (x, y, math.cos(heading), math.sin(heading), length / 2.0, width / 2.0)


class Road:
    """A driveable strip of constant width around a path, with rectangular obstacles on it, some of them moving."""

    def __init__(self, path, width, closed, obstacles=()):
        self.path = [(float(x), float(y)) for x, y in path]
        self.width = float(width)
        self.closed = bool(closed)
        self.obstacles = list(obstacles)
        self._segments = self._build_segments()
        self.rectangles = [
            rectangle(o["x"], o["y"], o["heading_deg"], o["length"], o["width"]) for o in self.obstacles
        ]
        self.moving = []          # the moving obstacles where they are now, set by the simulation

    def _build_segments(self):
        ends = self.path[1:] + self.path[:1] if self.closed else self.path[1:]
        segments = []
        for (ax, ay), (bx, by) in zip(self.path, ends):
            length = math.hypot(bx - ax, by - ay)
            if length > 1e-9:
                segments.append((ax, ay, (bx - ax) / length, (by - ay) / length, length))
        return segments

    def nearest_index(self, x, y):
        best, best_d2 = 0, math.inf
        for i, (px, py) in enumerate(self.path):
            d2 = (px - x) * (px - x) + (py - y) * (py - y)
            if d2 < best_d2:
                best, best_d2 = i, d2
        return best

    def closest_point(self, x, y):
        """Return (distance, foot_x, foot_y) for the closest point on the path."""
        best = (math.inf, x, y)
        for ax, ay, ux, uy, length in self._segments:
            along = max(0.0, min(length, (x - ax) * ux + (y - ay) * uy))
            fx, fy = ax + along * ux, ay + along * uy
            distance = math.hypot(x - fx, y - fy)
            if distance < best[0]:
                best = (distance, fx, fy)
        return best

    def scan(self, x, y, heading_deg, beams, max_range, only=None):
        """Distance along each beam to the road edge or an obstacle; -1 when clear.

        Beam 0 points forward and the beams go counterclockwise. only: a list of beam numbers, when not all of them matter.
        """
        radius = self.width / 2.0
        reach = max_range + radius
        # positions relative to the car, only for road close enough to matter
        near = []
        for ax, ay, ux, uy, length in self._segments:
            rx, ry = ax - x, ay - y
            if abs(rx) <= reach + length and abs(ry) <= reach + length:
                near.append((rx, ry, ux, uy, length))

        boxes = self.rectangles + self.moving
        hits = []
        for i in range(beams) if only is None else only:
            angle = math.radians(heading_deg + 360.0 * i / beams)
            dx, dy = math.cos(angle), math.sin(angle)
            distance = self._road_exit(near, radius, dx, dy, max_range)
            for box in boxes:
                distance = min(distance, _enter_rectangle(x, y, dx, dy, box))
            hits.append(max(MIN_HIT_M, distance) if distance < max_range else -1.0)
        return hits

    @staticmethod
    def _road_exit(near, radius, dx, dy, max_range):
        """How far a ray from the origin travels before it leaves every road segment."""
        spans = []
        for ax, ay, ux, uy, length in near:
            # most pieces of the road are entirely on one side of the ray, or behind it
            side_a = ax * dy - ay * dx
            side_b = side_a + length * (ux * dy - uy * dx)
            if (side_a > radius and side_b > radius) or (side_a < -radius and side_b < -radius):
                continue
            ahead_a = ax * dx + ay * dy
            if ahead_a < -radius and ahead_a + length * (ux * dx + uy * dy) < -radius:
                continue
            span = _capsule_span(ax, ay, ux, uy, length, radius, dx, dy)
            if span and span[1] > 0.0 and span[0] < max_range:
                spans.append(span)
        spans.sort()

        reached = 0.0
        for start, end in spans:
            if start > reached + 1e-9:
                break
            reached = max(reached, end)
        return reached


def _capsule_span(ax, ay, ux, uy, length, radius, dx, dy):
    """Where the ray t*(dx, dy) is within `radius` of a segment, as (t_in, t_out)."""
    low, high = math.inf, -math.inf

    # the round ends
    for cx, cy in ((ax, ay), (ax + length * ux, ay + length * uy)):
        middle = cx * dx + cy * dy
        half2 = radius * radius - (cx * cx + cy * cy - middle * middle)
        if half2 > 0.0:
            half = math.sqrt(half2)
            low, high = min(low, middle - half), max(high, middle + half)

    # the straight part, in coordinates along and across the segment
    inside = _clip(-(ax * ux + ay * uy), dx * ux + dy * uy, 0.0, length, -math.inf, math.inf)
    if inside:
        inside = _clip(ax * uy - ay * ux, dy * ux - dx * uy, -radius, radius, *inside)
    if inside:
        low, high = min(low, inside[0]), max(high, inside[1])
    return (low, high) if low < high else None


def _enter_rectangle(x, y, dx, dy, box):
    cx, cy, c, s, half_length, half_width = box
    rx, ry = x - cx, y - cy
    span = _clip(c * rx + s * ry, c * dx + s * dy, -half_length, half_length, 0.0, math.inf)
    if span:
        span = _clip(c * ry - s * rx, c * dy - s * dx, -half_width, half_width, *span)
    return span[0] if span else math.inf


def _clip(position, velocity, low, high, t_min, t_max):
    """Shrink [t_min, t_max] to the times when low <= position + t * velocity <= high."""
    if abs(velocity) < 1e-12:
        return (t_min, t_max) if low <= position <= high else None
    t1, t2 = (low - position) / velocity, (high - position) / velocity
    if t1 > t2:
        t1, t2 = t2, t1
    t_min, t_max = max(t_min, t1), min(t_max, t2)
    return (t_min, t_max) if t_min <= t_max else None
