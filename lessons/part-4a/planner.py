# planner.py
import bisect
import math

TARGET_SPEED = 5.0  # meters per second

# ---- the path planner's knobs ----

# how far ahead the planner looks,
# in meters along the road
PATH_PLANNING_HORIZON = 50
# the lattice: LAYERS lines across the
# road, spread over the horizon, each
# with NODES_PER_LAYER places (nodes)
# where the car could be
LAYERS = 3
NODES_PER_LAYER = 5
# how close to the road's edge a node
# may put the car's side, in meters
EDGE_ROOM = 1.0
# the replan threshold: a new plan
# goes on from the last one where the
# car is, if the car is within
# REPLAN_THRESHOLD meters of it
# sideways; else it replans from the
# car itself
REPLAN_THRESHOLD = 0.5

# what a path pays, for every meter.
# Collision: coming closer to an
# obstacle than SAFE_GAP (meters
# between the car's side and the
# obstacle's), closer is worse; and
# touching it, far worse than
# anything else
SAFE_GAP = 1.0
WEIGHT_COLLISION = 200
HIT_COST = 100000
# lane keep: being off the lane's
# center (meters, squared)
WEIGHT_LANE_KEEP = 1
# path consistency: being off the last
# plan (meters, squared), so that the
# plan does not change its mind
WEIGHT_CONSISTENCY = 0.5
# lateral change: sliding sideways
# (meters sideways per meter along,
# squared)
WEIGHT_LATERAL_CHANGE = 10

# ---- what the planner remembers
# from run to run ----

# the whole road's middle, as a smooth
# curve: built on the first run, from
# the road's waypoints, and again only
# if the road changes
waypoints = None
whole_road = []
# the last plan, as points (x, y, l,
# dl, ddl): s changes from run to run,
# so it is found again from x and y;
# l, dl and ddl, taken from the road's
# middle, do not change
last_plan = []


# ======================================
# THE PLANNER: the steps
# ======================================

def planner(car, world_model):
    # Three steps, each a function
    # below, in this order:

    # 0. the road ahead, as a reference
    # line: the road's middle, from the
    # car on. Points (x, y, theta,
    # kappa, s)
    reference_line = build_reference_line(car, world_model)

    # 1. where to drive: the path
    # profile, from the SL lattice.
    # Points (x, y, theta, kappa, s)
    path_profile = path_planner(car, world_model, reference_line)

    # 2. how fast: TARGET_SPEED all the
    # way. Points (x, y, speed, theta,
    # kappa, s, t): the trajectory
    trajectory = at_target_speed(path_profile)
    return trajectory


# ======================================
# 0. THE REFERENCE LINE: the road
#    ahead, and SL on it
# ======================================

def build_reference_line(car, world_model):
    # the reference line: the middle of
    # the road, from its point nearest
    # to the car, for the horizon and
    # 10 m more (the car's box and the
    # obstacles past the last layer
    # need road under them), with s
    # counted from there. Each point is
    # (x, y, theta, kappa, s)
    global waypoints, whole_road
    road = world_model.road_data
    if road["waypoints"] != waypoints:
        waypoints = road["waypoints"]
        whole_road = smooth_curve(waypoints, world_model.loop,
                                  road["sample_distance"])

    nearest = min(range(len(whole_road)), key=lambda i: math.dist(
        whole_road[i][:2], (car.x, car.y)))
    result = []
    s = 0.0
    for k in range(len(whole_road)):
        i = nearest + k
        # on a loop, on past the last
        # point to the first
        if world_model.loop:
            i = i % len(whole_road)
        elif i >= len(whole_road):
            break
        x, y, theta, kappa, _ = whole_road[i]
        if result:
            s += math.dist(result[-1][:2], (x, y))
        if s > PATH_PLANNING_HORIZON + 10:
            break
        result.append((x, y, theta, kappa, s))
    return result


def to_sl(reference_line, x, y):
    # s: how far along the reference
    # line; l: how far left of it. From
    # its nearest point, along and
    # across its direction there
    rx, ry, theta, kappa, s = min(
        reference_line, key=lambda p: math.dist(p[:2], (x, y)))
    dx, dy = x - rx, y - ry
    along = dx * math.cos(theta) + dy * math.sin(theta)
    across = -dx * math.sin(theta) + dy * math.cos(theta)
    return s + along, across


# ======================================
# 1. THE PATH PLANNER: where to
#    drive (the SL lattice)
# ======================================

def path_planner(car, world_model, reference_line):
    # where to drive, in five steps.
    # Returns the path profile: points
    # (x, y, theta, kappa, s), s from
    # the car along the path
    global last_plan
    road_width = world_model.road_data["width"]

    # 1a. what is in the way: every
    # obstacle as a box in SL
    boxes = obstacles_in_sl(world_model, reference_line)

    # 1b. where the path starts: on the
    # last plan, where the car is (or at
    # the car, if it is too far off)
    last_sl = last_plan_in_sl(reference_line)
    start = start_node(car, reference_line, last_sl)
    # the rest of the last plan, ahead
    # of the start, as (s, l): a new
    # path pays for straying from it
    last_sl = [p[:2] for p in last_sl if p[0] >= start[0]]

    # 1c. the lattice: layers of nodes
    # across the road ahead
    layers = sample_nodes(start, road_width, car)

    # 1d. the cheapest way from the start
    # through one node of every layer
    path, scored = cheapest_path(start, layers, boxes, car, last_sl)

    # 1e. that path back in x and y, and
    # remembered for the next run
    path_profile, last_plan = path_to_xy(reference_line, start, path)

    # draw it: TOP VIEW and SL
    draw_reference_line(reference_line)
    draw_path_lattice(reference_line, scored, layers, path, boxes,
                      road_width)
    return path_profile


# 1a. what is in the way

def obstacles_in_sl(world_model, reference_line):
    # every obstacle as the stretch of
    # road it covers in SL: (s from, s
    # to, l from, l to), from its four
    # corners
    boxes = []
    for o in world_model.obstacles:
        angle = math.radians(o["heading_deg"])
        corners = []
        for a, b in [(1, 1), (1, -1), (-1, -1), (-1, 1)]:
            along, side = a * o["length"] / 2, b * o["width"] / 2
            x = o["x"] + along * math.cos(angle) - side * math.sin(angle)
            y = o["y"] + along * math.sin(angle) + side * math.cos(angle)
            corners.append(to_sl(reference_line, x, y))
        s_values = [c[0] for c in corners]
        l_values = [c[1] for c in corners]
        if max(s_values) > 0 and min(s_values) < reference_line[-1][4]:
            boxes.append((min(s_values), max(s_values),
                          min(l_values), max(l_values)))
    return boxes


# 1b. where the path starts

def last_plan_in_sl(reference_line):
    # the last plan, in this run's SL:
    # points (s, l, dl, ddl)
    result = []
    for x, y, l, dl, ddl in last_plan:
        s, _ = to_sl(reference_line, x, y)
        result.append((s, l, dl, ddl))
    return result


def start_node(car, reference_line, last_sl):
    # where the path starts, as a node
    # (s, l, dl, ddl): where it is, and
    # how its path leaves it (slope dl,
    # bend ddl). From the last plan at
    # the car's s, if the car is within
    # REPLAN_THRESHOLD of it, so the new
    # plan goes on from the old one and
    # the car's aim does not jump; else
    # from the car itself
    s0, l0 = to_sl(reference_line, car.x, car.y)
    point = point_at(reference_line, s0)
    # how fast l changes per meter: from
    # the car's heading against the road's
    heading = math.radians(car.angle) - point[2]
    heading = (heading + math.pi) % (2 * math.pi) - math.pi
    dl0 = math.tan(heading) * (1 - point[3] * l0)
    ddl0 = 0.0
    for a, b in zip(last_sl, last_sl[1:]):
        if a[0] <= s0 <= b[0] and a[0] < b[0]:
            f = (s0 - a[0]) / (b[0] - a[0])
            l, dl, ddl = (a[k] + (b[k] - a[k]) * f for k in (1, 2, 3))
            if abs(l - l0) < REPLAN_THRESHOLD:
                l0, dl0, ddl0 = l, dl, ddl
            break
    return s0, l0, dl0, ddl0


# 1c. the lattice's nodes

def sample_nodes(start, road_width, car):
    # the lattice's nodes, layer by
    # layer: LAYERS layers, one every
    # PATH_PLANNING_HORIZON / LAYERS
    # meters ahead of the start, each
    # with NODES_PER_LAYER nodes spread
    # across the road, as far out as
    # EDGE_ROOM lets the car's side go.
    # A node is (s, l, dl, ddl), like
    # the start; the path arrives at it
    # straight along the road, so dl
    # and ddl are 0
    edge = road_width / 2 - car.width / 2 - EDGE_ROOM
    gap = PATH_PLANNING_HORIZON / LAYERS
    layers = []
    for r in range(LAYERS):
        s = start[0] + gap * (r + 1)
        layer = []
        for i in range(NODES_PER_LAYER):
            if NODES_PER_LAYER == 1:
                l = 0.0
            else:
                l = -edge + 2 * edge * i / (NODES_PER_LAYER - 1)
            layer.append((s, l, 0.0, 0.0))
        layers.append(layer)
    return layers


# 1d. the cheapest way through

def cheapest_path(start, layers, boxes, car, last_sl):
    # Dynamic programming. Go layer by
    # layer, and for every node keep only
    # the cheapest way to it from the
    # start: what it costs, and its
    # joins. The next layer builds on
    # those, and never looks further
    # back. join(), in TOOLS, is the
    # smooth curve from one node to the
    # next. Every join scored is kept
    # for the page
    scored = []
    # the layer before: at first, the
    # start alone, reached for nothing
    nodes = [start]
    ways = [(0.0, [])]
    for layer in layers:
        new_ways = []
        for node in layer:
            # every node of the layer
            # before could lead here: keep
            # the cheapest way
            best = None
            for before, (cost_so_far, joins) in zip(nodes, ways):
                curve = join(before, node)
                cost, collision = join_cost(curve, boxes, car, last_sl)
                scored.append((curve, collision))
                if best is None or cost_so_far + cost < best[0]:
                    best = (cost_so_far + cost, joins + [curve])
            new_ways.append(best)
        nodes, ways = layer, new_ways
    # the cheapest way to any node of
    # the last layer
    _, joins = min(ways, key=lambda way: way[0])
    return joins, scored


def join_cost(curve, boxes, car, last_sl):
    # drive the join a meter at a time,
    # and add up the four costs. The
    # collision part comes back too: it
    # colors the join
    s0, s1, _ = curve
    total = 0.0
    collision = 0.0
    meters = max(1, round(s1 - s0))
    for k in range(1, meters + 1):
        s = s0 + (s1 - s0) * k / meters
        l, dl, _ = join_at(curve, s)
        collision += collision_cost(s, l, boxes, car)
        total += lane_keep_cost(l)
        total += consistency_cost(s, l, last_sl)
        total += lateral_change_cost(dl)
    return total + collision, collision


# the four costs, for one meter of a
# join: their weights are the knobs
# at the top

def gap_to(box, s, l, car):
    # meters between the car at (s, l)
    # and an obstacle's box; 0 if they
    # touch
    s_from, s_to, l_from, l_to = box
    along = max(s_from - (s + car.length / 2), (s - car.length / 2) - s_to, 0)
    side = max(l_from - (l + car.width / 2), (l - car.width / 2) - l_to, 0)
    return math.hypot(along, side)


def collision_cost(s, l, boxes, car):
    cost = 0.0
    for box in boxes:
        gap = gap_to(box, s, l, car)
        if gap == 0:
            cost += HIT_COST
        elif gap < SAFE_GAP:
            cost += WEIGHT_COLLISION * (SAFE_GAP - gap)
    return cost


def lane_keep_cost(l):
    # our lane is the whole road: its
    # center is the reference line, l 0
    return WEIGHT_LANE_KEEP * l ** 2


def consistency_cost(s, l, last_sl):
    # how far from the last plan, where
    # it covers this s
    for (s_a, l_a), (s_b, l_b) in zip(last_sl, last_sl[1:]):
        if s_a <= s <= s_b and s_b > s_a:
            last_l = l_a + (l_b - l_a) * (s - s_a) / (s_b - s_a)
            return WEIGHT_CONSISTENCY * (l - last_l) ** 2
    return 0.0


def lateral_change_cost(dl):
    # dl: meters sideways per meter
    # along the road
    return WEIGHT_LATERAL_CHANGE * dl ** 2


# 1e. the path in x and y

def path_to_xy(reference_line, start, path):
    # the chosen path in x and y: the
    # reference line's spot at the car,
    # then its points ahead, moved onto
    # the path. Returns the path profile,
    # points (x, y, theta, kappa, s)
    # with s from the car along the path;
    # and the same points as (x, y, l,
    # dl, ddl), for the next run
    s0 = start[0]
    end_s = path[-1][1]
    x, y, theta, kappa, s = point_at(reference_line, s0)
    here = (x + (s0 - s) * math.cos(theta),
            y + (s0 - s) * math.sin(theta), theta, kappa, s0)
    path_profile = []
    plan = []
    s = 0.0
    for p in [here] + [p for p in reference_line if s0 < p[4] <= end_s]:
        l, dl, ddl = path_at(path, p[4])
        x, y, theta, kappa = to_xy(p, l, dl, ddl)
        plan.append((x, y, l, dl, ddl))
        if path_profile:
            s += math.dist(path_profile[-1][:2], (x, y))
        path_profile.append((x, y, theta, kappa, s))
    return path_profile, plan


def path_at(path, s):
    # l, dl and ddl of the chosen path
    for curve in path:
        if s <= curve[1]:
            return join_at(curve, max(s, curve[0]))
    return join_at(path[-1], path[-1][1])


# ======================================
# 2. THE SPEED: TARGET_SPEED all the
#    way
# ======================================

def at_target_speed(path_profile):
    # each point of the path, with
    # TARGET_SPEED, and when the car gets
    # there at that speed
    return [(x, y, TARGET_SPEED, theta, kappa, s, s / TARGET_SPEED)
            for x, y, theta, kappa, s in path_profile]


# ======================================
# DRAWING: the page's panels
# ======================================

def join_color(obstacle_cost, strength):
    # purple when a join pays nothing for
    # obstacles, red when it pays a lot
    red = min(1.0, obstacle_cost / WEIGHT_COLLISION)
    alpha = strength + (1 - strength) * red
    return (f"rgba({170 + 60 * red:.0f}, {90 - 60 * red:.0f}, "
            f"{255 - 215 * red:.0f}, {alpha:.2f})")


def draw_both(reference_line, sl_points, width, color):
    # a line in TOP VIEW, along the road,
    # and the same line in the SL panel:
    # s across, l up
    road = []
    for s, l in sl_points:
        point = point_at(reference_line, s)
        x, y, _, _ = to_xy(point, l, 0, 0)
        theta = point[2]
        road.append((x + (s - point[4]) * math.cos(theta),
                     y + (s - point[4]) * math.sin(theta)))
    drawLine(road, width, color)
    drawLine(sl_points, width, color, panel="SL", axes=("s", "l"))


def draw_reference_line(reference_line):
    # green: the line, and a dot on each
    # of its points. In TOP VIEW along
    # the road; in SL it is l = 0
    green = "rgb(40, 140, 80)"
    drawLine([p[:2] for p in reference_line], 0.1, green)
    end = reference_line[-1][4]
    drawLine([(0, 0), (end, 0)], 0.1, green, panel="SL", axes=("s", "l"))
    for x, y, theta, kappa, s in reference_line:
        drawLine([(x, y), (x + 0.01, y)], 0.25, green)
        drawLine([(s, 0), (s + 0.01, 0)], 0.25, green, panel="SL")


def draw_path_lattice(reference_line, scored, layers, path, boxes,
                      road_width):
    # every join the lattice scored, and
    # the nodes; in SL also the road's
    # edges, the obstacles and the path
    for curve, obstacle_cost in scored:
        s0, s1, _ = curve
        points = []
        for k in range(9):
            s = s0 + (s1 - s0) * k / 8
            points.append((s, join_at(curve, s)[0]))
        draw_both(reference_line, points, 0.05, join_color(obstacle_cost, 0.35))
    for layer in layers:
        for s, l, _, _ in layer:
            draw_both(reference_line, [(s, l), (s + 0.01, l)], 0.35, "rgb(90, 40, 170)")

    ink = "rgb(42, 43, 41)"
    end = layers[-1][0][0]
    for l in [road_width / 2, -road_width / 2]:
        drawLine([(0, l), (end, l)], 0.15, ink, panel="SL")
    for s_from, s_to, l_from, l_to in boxes:
        drawLine([(s_from, l_from), (s_to, l_from), (s_to, l_to),
                  (s_from, l_to), (s_from, l_from)], 0.15, ink, panel="SL")
    chosen = []
    for curve in path:
        for k in range(9):
            s = curve[0] + (curve[1] - curve[0]) * k / 8
            chosen.append((s, join_at(curve, s)[0]))
    drawLine(chosen, 0.25, ink, panel="SL")


# ======================================
# TOOLS: the math behind the steps
# ======================================

# The geometry behind the steps. You
# can use these without reading them.

def join(a, b):
    # a smooth curve l(s) from node a,
    # leaving with its slope and bend,
    # to node b, arriving straight along
    # the road and without bending. A
    # polynomial of degree 5 (quintic)
    s0, l0, dl0, ddl0 = a
    s1, l1 = b[:2]
    t = s1 - s0
    # what is left to do after the
    # start's own l, slope and bend:
    # this much l, slope and bend
    h = l1 - (l0 + dl0 * t + 0.5 * ddl0 * t * t)
    v = -(dl0 + ddl0 * t)
    w = -ddl0
    return (s0, s1, [l0, dl0, 0.5 * ddl0,
                     (10 * h - 4 * v * t + 0.5 * w * t * t) / t ** 3,
                     (-15 * h + 7 * v * t - w * t * t) / t ** 4,
                     (6 * h - 3 * v * t + 0.5 * w * t * t) / t ** 5])


def join_at(curve, s):
    # l, dl and ddl of a join at s
    s0, s1, c = curve
    u = s - s0
    l = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))))
    dl = c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4] + u * 5 * c[5])))
    ddl = 2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5]))
    return l, dl, ddl


def smooth_curve(points, loop, gap):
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


def point_at(reference_line, s):
    # the point of the reference line
    # nearest to s. Its points are in
    # order of s: bisect finds the
    # first one at or past s, and the
    # one before it may be nearer
    i = bisect.bisect_left(reference_line, s, key=lambda p: p[4])
    return min(reference_line[max(0, i - 1):i + 1],
               key=lambda p: abs(p[4] - s))


def to_xy(point, l, dl, ddl):
    # a point of the reference line, moved l
    # to the left: x, y, and the heading
    # and curve of a path with this dl
    # and ddl there
    x, y, theta, kappa, _ = point
    q = 1 - kappa * l
    delta = math.atan2(dl, q)
    cos_d = math.cos(delta)
    path_kappa = ((ddl + kappa * dl * dl / q) * cos_d * cos_d / q
                  + kappa) * cos_d / q
    return (x - l * math.sin(theta), y + l * math.cos(theta),
            theta + delta, path_kappa)
