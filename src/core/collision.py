# SteerPy author, 2026.
"""Keeps the car out of obstacles. An obstacle never pushes the car: the car stops, slides along or turns away."""

import math

from .geometry import rectangle

ROUNDS = 8              # pushing the car off one obstacle can push it into the next
SMALLEST_M = 1e-6


def resolve(car, before, obstacles, dt):
    """Push the car out of `obstacles` and take away its speed into them.

    obstacles: rectangles as geometry.rectangle() makes them, and circles (x, y, radius).

    before: (x, y) one step ago. Returns the speed of the impact in m/s, or None without contact.
    """
    reach = math.hypot(car.length, car.width) / 2.0
    near = [o for o in obstacles if math.dist((car.x, car.y), o[:2]) < reach + _reach(o)]
    if not near:
        return None
    # measured, because a reader's own car model may not set vx and vy
    vx, vy = (car.x - before[0]) / dt, (car.y - before[1]) / dt
    turn_inertia = (car.length ** 2 + car.width ** 2) / 12.0      # of a flat box, per kg
    impact = None

    for _ in range(ROUNDS):
        touched = False
        for obstacle in near:
            contact = _contact(rectangle(car.x, car.y, car.angle, car.length, car.width), obstacle)
            if contact is None:
                continue
            touched = True
            nx, ny, depth, px, py = contact
            # a push away from the middle of the car also turns it
            arm = (px - car.x) * ny - (py - car.y) * nx
            push = depth / (1.0 + arm * arm / turn_inertia)
            car.x += nx * push
            car.y += ny * push
            car.angle += math.degrees(push * arm / turn_inertia)
            into = -(vx * nx + vy * ny)
            impact = max(impact or 0.0, into)
            if into > 0.0:
                vx += into * nx
                vy += into * ny
        if not touched:
            break

    if impact:
        heading = math.radians(car.angle)
        car.vx, car.vy = vx, vy
        speed = vx * math.cos(heading) + vy * math.sin(heading)
        car.speed = max(car.min_speed, min(car.max_speed, speed))
    return impact


def touching(a, b):
    """Whether two rectangles, as geometry.rectangle() makes them, overlap."""
    return _contact(a, b) is not None


def _reach(obstacle):
    return obstacle[2] if len(obstacle) == 3 else math.hypot(*obstacle[4:])


def _contact(car, obstacle):
    """(normal_x, normal_y, depth, x, y): the shortest way out for the car, and where they touch."""
    if len(obstacle) == 3:
        return _circle_contact(car, obstacle)
    dx, dy = car[0] - obstacle[0], car[1] - obstacle[1]
    best = None
    for _, _, c, s, _, _ in (obstacle, car):
        for ax, ay in ((c, s), (-s, c)):
            apart = dx * ax + dy * ay
            depth = _half_size(car, ax, ay) + _half_size(obstacle, ax, ay) - abs(apart)
            if depth <= SMALLEST_M:
                return None
            if best is None or depth < best[2]:
                side = 1.0 if apart >= 0.0 else -1.0
                best = (ax * side, ay * side, depth)
    shared = _overlap(car, obstacle)
    if not shared:
        return None
    return (*best, sum(x for x, _ in shared) / len(shared), sum(y for _, y in shared) / len(shared))


def _circle_contact(car, circle):
    x, y, c, s, half_length, half_width = car
    dx, dy = circle[0] - x, circle[1] - y
    along, side = c * dx + s * dy, c * dy - s * dx       # the circle's middle, as the car sees it
    u, v = max(-half_length, min(half_length, along)), max(-half_width, min(half_width, side))
    apart = math.hypot(along - u, side - v)
    if apart > SMALLEST_M:
        depth = circle[2] - apart
        nu, nv = (u - along) / apart, (v - side) / apart
    else:       # its middle is under the car: out over the nearest side
        ends, sides = half_length - abs(along), half_width - abs(side)
        depth = circle[2] + min(ends, sides)
        nu, nv = (-math.copysign(1.0, along), 0.0) if ends < sides else (0.0, -math.copysign(1.0, side))
    if depth <= SMALLEST_M:
        return None
    return (c * nu - s * nv, s * nu + c * nv, depth, x + c * u - s * v, y + s * u + c * v)


def _half_size(box, ax, ay):
    _, _, c, s, half_length, half_width = box
    return half_length * abs(c * ax + s * ay) + half_width * abs(c * ay - s * ax)


def _overlap(a, b):
    """Corners of the area that two rectangles share."""
    x, y, c, s, length, width = a
    points = [
        (x + c * u - s * v, y + s * u + c * v)
        for u, v in ((length, width), (-length, width), (-length, -width), (length, -width))
    ]
    x, y, c, s, length, width = b
    for ax, ay, limit in ((c, s, length), (-c, -s, length), (-s, c, width), (s, -c, width)):
        outside = [(px - x) * ax + (py - y) * ay - limit for px, py in points]
        kept = []
        for i, (point, out) in enumerate(zip(points, outside)):
            last, last_out = points[i - 1], outside[i - 1]
            if (out > 0.0) != (last_out > 0.0):
                share = last_out / (last_out - out)
                kept.append(tuple(p + share * (q - p) for p, q in zip(last, point)))
            if out <= 0.0:
                kept.append(point)
        points = kept
    return points
