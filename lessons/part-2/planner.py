# planner.py
import math

TARGET_SPEED = 5.0  # meters per second
POINTS = 25         # how many points


def planner(car, world_model):
    # 1. the road's centerline: a smooth
    # curve through its waypoints
    centerline = road_centerline(world_model)

    # 2. its point nearest to the car
    nearest = nearest_index(centerline, car.x, car.y)

    # 3. the trajectory: POINTS points of
    # the centerline from there on, at
    # TARGET_SPEED. A point is (x, y,
    # speed, theta, kappa, s, t): s,
    # meters from its first point; t,
    # seconds from now
    trajectory = trajectory_ahead(centerline, nearest, world_model.loop)

    # 4. three points along every
    # obstacle, for the controller: its
    # middle, and 0.35 of its length
    # toward each end. The zone around
    # them (SAFE_DISTANCE) reaches past
    # the ends anyway.
    car.obstacle_points = obstacle_points(world_model)
    return trajectory


# ======================================
# TOOLS: the Python and the geometry
# behind the steps. You can use these
# without reading them.
# ======================================

# the road's centerline: made on the
# first run, from the road's
# waypoints, and again only if the
# road changes
waypoints = None
centerline = []


def road_centerline(world_model):
    # the whole road's centerline, as
    # points (x, y, theta, kappa, s):
    # made again only if the road
    # changes
    global waypoints, centerline
    road = world_model.road_data
    if road["waypoints"] != waypoints:
        waypoints = road["waypoints"]
        centerline = smooth_curve(waypoints, world_model.loop,
                                  road["sample_distance"])
    return centerline


def nearest_index(points, x, y):
    # the index of the point nearest to
    # (x, y); each point starts with its
    # x and y
    best = 0
    best_distance = math.dist(points[0][:2], (x, y))
    for i in range(1, len(points)):
        distance = math.dist(points[i][:2], (x, y))
        if distance < best_distance:
            best, best_distance = i, distance
    return best


def trajectory_ahead(centerline, nearest, loop):
    # POINTS points of the centerline
    # from `nearest` on (on a loop, on
    # past the last point to the first),
    # each with TARGET_SPEED, s and t
    trajectory = []
    s = 0.0
    for k in range(POINTS):
        i = nearest + k
        if loop:
            i = i % len(centerline)
        elif i >= len(centerline):
            break
        x, y, theta, kappa, _ = centerline[i]
        if trajectory:
            s += math.dist(trajectory[-1][:2], (x, y))
        if TARGET_SPEED > 0:
            t = s / TARGET_SPEED
        else:
            t = 0.0
        trajectory.append((x, y, TARGET_SPEED, theta, kappa, s, t))
    return trajectory


def obstacle_points(world_model):
    # three points along every obstacle,
    # as (x, y): its middle, and 0.35 of
    # its length toward each end
    points = []
    for obstacle in world_model.obstacles:
        angle = math.radians(obstacle["heading_deg"])
        for part in [-0.35, 0, 0.35]:
            along = part * obstacle["length"]
            points.append((
                obstacle["x"] + along * math.cos(angle),
                obstacle["y"] + along * math.sin(angle)))
    return points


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


def smooth_curve(points, loop, gap):
    # a smooth curve through the
    # waypoints (which can be far
    # apart), with a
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
