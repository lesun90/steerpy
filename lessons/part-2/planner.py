# planner.py
import math

TARGET_SPEED = 5.0  # meters per second
POINTS = 25         # how many points

# the reference line: built on the
# first run, from the road's
# waypoints, and again only if the
# road changes
waypoints = None
line = []


def catmull_rom(p0, p1, p2, p3, t):
    # one coordinate (x or y) of the
    # curve from p1 to p2, at t from 0
    # to 1: where it is, and how fast
    # that changes (first and second
    # derivative). It is the curve
    # SteerPy draws the road with
    a = 2.0 * p1
    b = -p0 + p2
    c = 2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3
    d = -p0 + 3.0 * p1 - 3.0 * p2 + p3
    t2 = t * t
    t3 = t2 * t
    return (0.5 * (a + b * t + c * t2 + d * t3),
            0.5 * (b + 2.0 * c * t + 3.0 * d * t2),
            0.5 * (2.0 * c + 6.0 * d * t))


def reference_line(points, loop, gap):
    # a smooth curve through the
    # reference points (the waypoints,
    # which can be far apart), with a
    # point about every `gap` meters.
    # Each point is (x, y, theta, kappa,
    # s): where it is, which way the road
    # goes (radians), how much it turns
    # per meter (1 / the radius, left is
    # plus), and how far along it is
    n = len(points)

    def at(i):
        if loop:
            return points[i % n]
        return points[max(0, min(n - 1, i))]

    result = []
    s = 0.0
    spans = n if loop else n - 1
    for i in range(spans):
        p0, p1, p2, p3 = at(i - 1), at(i), at(i + 1), at(i + 2)
        # one piece about every gap
        # meters, and at least 4
        pieces = max(4, round(math.dist(p1, p2) / gap))
        # an open road ends at its last
        # waypoint
        if not loop and i == spans - 1:
            pieces_drawn = pieces + 1
        else:
            pieces_drawn = pieces
        for k in range(pieces_drawn):
            t = k / pieces
            x, dx, ddx = catmull_rom(p0[0], p1[0], p2[0], p3[0], t)
            y, dy, ddy = catmull_rom(p0[1], p1[1], p2[1], p3[1], t)
            if result:
                s += math.dist(result[-1][:2], (x, y))
            theta = math.atan2(dy, dx)
            size = math.hypot(dx, dy)
            kappa = 0.0
            if size > 1e-9:
                kappa = (dx * ddy - dy * ddx) / size ** 3
            result.append((x, y, theta, kappa, s))
    return result


def planner(car, world_model):
    global waypoints, line
    road = world_model.road_data

    # 1. the reference line
    if road["waypoints"] != waypoints:
        waypoints = road["waypoints"]
        line = reference_line(waypoints, world_model.loop,
                              road["sample_distance"])

    # 2. its point nearest to the car
    nearest = min(range(len(line)), key=lambda i: math.dist(
        line[i][:2], (car.x, car.y)))

    # 3. the trajectory: from there,
    # along the reference line, at
    # TARGET_SPEED. A point is (x, y,
    # speed, theta, kappa, s, t): s,
    # meters from its first point; t,
    # seconds from now
    trajectory = []
    s = 0.0
    for k in range(POINTS):
        i = nearest + k
        if world_model.loop:
            i = i % len(line)
        elif i >= len(line):
            break
        x, y, theta, kappa, _ = line[i]
        if trajectory:
            s += math.dist(trajectory[-1][:2], (x, y))
        t = s / TARGET_SPEED if TARGET_SPEED > 0 else 0.0
        trajectory.append((x, y, TARGET_SPEED, theta, kappa, s, t))

    # three points along every obstacle:
    # its middle, and 0.35 of its length
    # toward each end. The zone around
    # them (SAFE_DISTANCE) reaches past
    # the ends anyway.
    car.obstacle_points = []
    for obstacle in world_model.obstacles:
        angle = math.radians(obstacle["heading_deg"])
        for part in [-0.35, 0, 0.35]:
            along = part * obstacle["length"]
            car.obstacle_points.append((
                obstacle["x"] + along * math.cos(angle),
                obstacle["y"] + along * math.sin(angle)))
    return trajectory
