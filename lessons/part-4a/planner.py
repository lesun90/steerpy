# planner.py
import bisect
import math
from collections import namedtuple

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
# between the car's outline and the
# obstacle's, on the straight line
# between them), closer is worse; and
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
# dl, ddl). Kept in x and y: s counts
# from the car, so it changes as the
# car moves, and is found again next
# run. l, dl and ddl stay as they are
last_plan = []


# ---- the shapes of the planner's data ----

# A point of the reference line, the
# road's middle:
# x, y: where it is (m)
# theta: which way the road goes there
#   (radians, 0 is +x, left is plus)
# kappa: how much the road turns per
#   meter (1 / radius, left is plus)
# s: how far along the road (m)
RoadPoint = namedtuple("RoadPoint", "x y theta kappa s")

# A node: a place the path can go
# through, in SL, and how the path
# leaves it:
# s: how far along the road (m)
# l: how far left of its middle (m)
# dl: the slope, meters sideways per
#   meter along (0: along the road)
# ddl: the bend, how fast the slope
#   changes per meter (0: straight)
Node = namedtuple("Node", "s l dl ddl")

# An obstacle in SL: the stretch of
# road it covers (m)
Box = namedtuple("Box", "s_from s_to l_from l_to")

# A join: a smooth curve l(s) from one
# node to the next, from s_from to
# s_to. join_at() reads it
Join = namedtuple("Join", "s_from s_to coefficients")


# ======================================
# THE PLANNER: the steps
# ======================================

def planner(car, world_model):
    # Three steps, each a function
    # below, in this order:

    # 0. the road ahead, as a reference
    # line: the road's middle, from the
    # car on. A list of RoadPoints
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
#    ahead
# ======================================

def build_reference_line(car, world_model):
    # the middle of the road, from its
    # point nearest to the car, for the
    # horizon and 10 m more (the car's
    # box and the obstacles past the
    # last layer need road under them),
    # with s counted from there
    global waypoints, whole_road
    road = world_model.road_data
    if road["waypoints"] != waypoints:
        waypoints = road["waypoints"]
        whole_road = smooth_curve(waypoints, world_model.loop,
                                  road["sample_distance"])

    nearest = nearest_index(whole_road, car.x, car.y)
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
        point = whole_road[i]
        if result:
            s += math.dist((result[-1].x, result[-1].y),
                           (point.x, point.y))
        if s > PATH_PLANNING_HORIZON + 10:
            break
        result.append(RoadPoint(point.x, point.y, point.theta,
                                point.kappa, s))
    return result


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
    # obstacle as a Box in SL
    boxes = obstacles_in_sl(world_model, reference_line)

    # 1b. where the path starts: on the
    # last plan, where the car is (or at
    # the car, if it is too far off)
    last_plan_nodes = last_plan_in_sl(reference_line)
    start = start_node(car, reference_line, last_plan_nodes)
    # the rest of the last plan, ahead
    # of the start, as (s, l): a new
    # path pays for straying from it
    last_plan_ahead = [(p.s, p.l) for p in last_plan_nodes if p.s >= start.s]

    # 1c. the lattice: layers of nodes
    # across the road ahead
    layers = sample_nodes(start, road_width, car)

    # 1d. the cheapest way from the start
    # through one node of every layer
    joins, scored = cheapest_path(start, layers, boxes, car,
                                  last_plan_ahead)

    # 1e. that path back in x and y, and
    # remembered for the next run
    path_profile, last_plan = path_to_xy(reference_line, start, joins)

    # draw it: TOP VIEW and SL (in
    # DRAWING, at the end)
    draw_reference_line(reference_line)
    draw_path_lattice(reference_line, scored, layers, joins, boxes,
                      road_width)
    return path_profile


# 1a. what is in the way

def obstacles_in_sl(world_model, reference_line):
    # every obstacle as the stretch of
    # road it covers: its four corners
    # in SL, and the smallest and
    # largest s and l of them. SteerPy
    # hands each obstacle of
    # world_config.py over as a dict:
    # x, y, length, width, heading_deg
    end_s = reference_line[-1].s
    boxes = []
    for obstacle in world_model.obstacles:
        corners = [to_sl(reference_line, x, y)
                   for x, y in corners_of(obstacle)]
        s_values = [s for s, l in corners]
        l_values = [l for s, l in corners]
        # only what is on the road ahead
        if max(s_values) > 0 and min(s_values) < end_s:
            boxes.append(Box(min(s_values), max(s_values),
                             min(l_values), max(l_values)))
    return boxes


# 1b. where the path starts

def last_plan_in_sl(reference_line):
    # the last plan, as Nodes in this
    # run's SL: the car has moved, so s
    # is found again from x and y
    result = []
    for x, y, l, dl, ddl in last_plan:
        s, _ = to_sl(reference_line, x, y)
        result.append(Node(s, l, dl, ddl))
    return result


def start_node(car, reference_line, last_plan_nodes):
    # where the path starts, as a Node.
    # On the last plan, where the car
    # is, if the car is within
    # REPLAN_THRESHOLD of it: the new
    # plan goes on from the old one, and
    # the car's aim does not jump. Else
    # from the car itself, leaving the
    # way the car points
    s, l = to_sl(reference_line, car.x, car.y)
    on_last_plan = last_plan_at(last_plan_nodes, s)
    if (on_last_plan is not None
            and abs(on_last_plan.l - l) < REPLAN_THRESHOLD):
        return on_last_plan
    road = point_at(reference_line, s)
    dl = slope_from_heading(car.angle, road, l)
    return Node(s, l, dl, 0.0)


# 1c. the lattice's nodes

def sample_nodes(start, road_width, car):
    # the lattice's nodes, layer by
    # layer: LAYERS layers, one every
    # PATH_PLANNING_HORIZON / LAYERS
    # meters ahead of the start, each
    # with NODES_PER_LAYER nodes spread
    # across the road, as far out as
    # EDGE_ROOM lets the car's side go.
    # The path arrives at a node
    # straight along the road: slope
    # and bend 0
    edge = road_width / 2 - car.width / 2 - EDGE_ROOM
    gap = PATH_PLANNING_HORIZON / LAYERS
    layers = []
    for r in range(LAYERS):
        s = start.s + gap * (r + 1)
        layer = []
        for i in range(NODES_PER_LAYER):
            if NODES_PER_LAYER == 1:
                l = 0.0
            else:
                l = -edge + 2 * edge * i / (NODES_PER_LAYER - 1)
            layer.append(Node(s, l, 0.0, 0.0))
        layers.append(layer)
    return layers


# 1d. the cheapest way through

def cheapest_path(start, layers, boxes, car, last_plan_ahead):
    # Dynamic programming. Go layer by
    # layer, and for every node keep only
    # the cheapest way to it from the
    # start: what it costs, and its
    # joins. The next layer builds on
    # those, and never looks further
    # back. make_join(), in TOOLS, makes
    # the smooth curve from one node to
    # the next. Every join scored is kept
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
            best_cost, best_joins = None, None
            for before, (cost_so_far, joins) in zip(nodes, ways):
                join = make_join(before, node)
                cost, collision = join_cost(join, boxes, car,
                                            last_plan_ahead)
                scored.append((join, collision))
                if best_cost is None or cost_so_far + cost < best_cost:
                    best_cost = cost_so_far + cost
                    best_joins = joins + [join]
            new_ways.append((best_cost, best_joins))
        nodes, ways = layer, new_ways
    # the cheapest way to any node of
    # the last layer
    best_cost, best_joins = ways[0]
    for cost, joins in ways[1:]:
        if cost < best_cost:
            best_cost, best_joins = cost, joins
    return best_joins, scored


def join_cost(join, boxes, car, last_plan_ahead):
    # drive the join a meter at a time,
    # and add up the four costs. The
    # collision part comes back too: it
    # colors the join
    total = 0.0
    collision = 0.0
    meters = max(1, round(join.s_to - join.s_from))
    for k in range(1, meters + 1):
        s = join.s_from + (join.s_to - join.s_from) * k / meters
        l, dl, _ = join_at(join, s)
        collision += collision_cost(s, l, boxes, car)
        total += lane_keep_cost(l)
        total += consistency_cost(s, l, last_plan_ahead)
        total += lateral_change_cost(dl)
    return total + collision, collision


# the four costs, for one meter of a
# join: their weights are the knobs
# at the top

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


def consistency_cost(s, l, last_plan_ahead):
    # how far from the last plan, where
    # it covers this s
    for (s_a, l_a), (s_b, l_b) in zip(last_plan_ahead, last_plan_ahead[1:]):
        if s_a <= s <= s_b and s_b > s_a:
            last_l = l_a + (l_b - l_a) * (s - s_a) / (s_b - s_a)
            return WEIGHT_CONSISTENCY * (l - last_l) ** 2
    return 0.0


def lateral_change_cost(dl):
    # dl: meters sideways per meter
    # along the road
    return WEIGHT_LATERAL_CHANGE * dl ** 2


# 1e. the path in x and y

def path_to_xy(reference_line, start, joins):
    # the chosen path in x and y: the
    # road's middle at the start, then
    # every point of it ahead, moved
    # onto the path. Returns the path
    # profile, points (x, y, theta,
    # kappa, s) with s from the car
    # along the path; and the same
    # points as (x, y, l, dl, ddl),
    # for the next run
    end_s = joins[-1].s_to
    here = road_point_at(reference_line, start.s)
    ahead = [p for p in reference_line if start.s < p.s <= end_s]
    path_profile = []
    to_remember = []
    s = 0.0
    previous = None
    for road in [here] + ahead:
        l, dl, ddl = path_at(joins, road.s)
        x, y, theta, kappa = to_xy(road, l, dl, ddl)
        to_remember.append((x, y, l, dl, ddl))
        if previous is not None:
            s += math.dist(previous, (x, y))
        previous = (x, y)
        path_profile.append((x, y, theta, kappa, s))
    return path_profile, to_remember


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
# TOOLS: the math behind the steps
# ======================================

# The geometry behind the steps. You
# can use these without reading them.

def to_sl(line, x, y):
    # (x, y) as (s, l) along a line of
    # points (x, y, theta, kappa, s),
    # such as the reference line: from
    # its nearest point, how far along
    # its direction (cos and sin of
    # theta), and how far across
    rx, ry, theta, kappa, s = line[nearest_index(line, x, y)]
    dx, dy = x - rx, y - ry
    along = dx * math.cos(theta) + dy * math.sin(theta)
    across = -dx * math.sin(theta) + dy * math.cos(theta)
    return s + along, across


def to_xy(road, l, dl, ddl):
    # a RoadPoint moved l to the left:
    # x, y, and the heading and curve of
    # a path with this slope and bend
    # there
    x, y, theta, kappa, _ = road
    q = 1 - kappa * l
    delta = math.atan2(dl, q)
    cos_d = math.cos(delta)
    path_kappa = ((ddl + kappa * dl * dl / q) * cos_d * cos_d / q
                  + kappa) * cos_d / q
    return (x - l * math.sin(theta), y + l * math.cos(theta),
            theta + delta, path_kappa)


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


def point_at(reference_line, s):
    # the RoadPoint nearest to s. The
    # points are in order of s: bisect
    # finds the first one at or past s,
    # and the one before may be nearer
    i = bisect.bisect_left(reference_line, s, key=lambda p: p.s)
    return min(reference_line[max(0, i - 1):i + 1],
               key=lambda p: abs(p.s - s))


def road_point_at(reference_line, s):
    # the road's middle at exactly s:
    # the nearest RoadPoint, moved along
    # the road the last bit
    road = point_at(reference_line, s)
    return RoadPoint(road.x + (s - road.s) * math.cos(road.theta),
                     road.y + (s - road.s) * math.sin(road.theta),
                     road.theta, road.kappa, s)


def corners_of(obstacle):
    # an obstacle's four corners, in x
    # and y
    angle = math.radians(obstacle["heading_deg"])
    corners = []
    for a, b in [(1, 1), (1, -1), (-1, -1), (-1, 1)]:
        along = a * obstacle["length"] / 2
        side = b * obstacle["width"] / 2
        corners.append((
            obstacle["x"] + along * math.cos(angle) - side * math.sin(angle),
            obstacle["y"] + along * math.sin(angle) + side * math.cos(angle)))
    return corners


def slope_from_heading(angle_deg, road, l):
    # the slope dl of a path that leaves
    # l to the side of a RoadPoint the
    # way the car points: from the car's
    # heading against the road's (turned
    # into -pi to pi)
    heading = math.radians(angle_deg) - road.theta
    heading = (heading + math.pi) % (2 * math.pi) - math.pi
    return math.tan(heading) * (1 - road.kappa * l)


def last_plan_at(last_plan_nodes, s):
    # the last plan at s, as a Node: in
    # between its two points around s.
    # None if it does not reach s
    for a, b in zip(last_plan_nodes, last_plan_nodes[1:]):
        if a.s <= s <= b.s and a.s < b.s:
            f = (s - a.s) / (b.s - a.s)
            return Node(s, a.l + (b.l - a.l) * f,
                        a.dl + (b.dl - a.dl) * f,
                        a.ddl + (b.ddl - a.ddl) * f)
    return None


def gap_to(box, s, l, car):
    # meters between the car's box at
    # (s, l) and an obstacle's Box: how
    # far apart along the road, how far
    # across, and the straight line
    # between them; 0 if they touch
    s_from, s_to, l_from, l_to = box
    along = max(s_from - (s + car.length / 2), (s - car.length / 2) - s_to, 0)
    side = max(l_from - (l + car.width / 2), (l - car.width / 2) - l_to, 0)
    return math.hypot(along, side)


def make_join(a, b):
    # a smooth curve l(s) from node a,
    # leaving with its slope and bend,
    # to node b, arriving straight along
    # the road and without bending. A
    # polynomial of degree 5 (quintic)
    t = b.s - a.s
    # what is left to do after the
    # start's own l, slope and bend:
    # this much l, slope and bend
    h = b.l - (a.l + a.dl * t + 0.5 * a.ddl * t * t)
    v = -(a.dl + a.ddl * t)
    w = -a.ddl
    return Join(a.s, b.s, [a.l, a.dl, 0.5 * a.ddl,
                           (10 * h - 4 * v * t + 0.5 * w * t * t) / t ** 3,
                           (-15 * h + 7 * v * t - w * t * t) / t ** 4,
                           (6 * h - 3 * v * t + 0.5 * w * t * t) / t ** 5])


def join_at(join, s):
    # l, dl and ddl of a join at s
    c = join.coefficients
    u = s - join.s_from
    l = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))))
    dl = c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4] + u * 5 * c[5])))
    ddl = 2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5]))
    return l, dl, ddl


def path_at(joins, s):
    # l, dl and ddl of the chosen path,
    # a list of Joins, at s
    for join in joins:
        if s <= join.s_to:
            return join_at(join, max(s, join.s_from))
    return join_at(joins[-1], joins[-1].s_to)


def smooth_curve(points, loop, gap):
    # a smooth curve through the
    # waypoints (which can be far
    # apart), as RoadPoints about every
    # `gap` meters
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
                s += math.dist((result[-1].x, result[-1].y), (x, y))
            theta = math.atan2(dy, dx)
            size = math.hypot(dx, dy)
            kappa = 0.0
            if size > 1e-9:
                kappa = (dx * ddy - dy * ddx) / size ** 3
            result.append(RoadPoint(x, y, theta, kappa, s))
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


# ======================================
# DRAWING: the page's panels. You can
# skip this too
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
        x, y, _, _ = to_xy(road_point_at(reference_line, s), l, 0, 0)
        road.append((x, y))
    drawLine(road, width, color)
    drawLine(sl_points, width, color, panel="SL", axes=("s", "l"))


def draw_reference_line(reference_line):
    # green: the line, and a dot on each
    # of its points. In TOP VIEW along
    # the road; in SL it is l = 0
    green = "rgb(40, 140, 80)"
    drawLine([(p.x, p.y) for p in reference_line], 0.1, green)
    end = reference_line[-1].s
    drawLine([(0, 0), (end, 0)], 0.1, green, panel="SL", axes=("s", "l"))
    for p in reference_line:
        drawLine([(p.x, p.y), (p.x + 0.01, p.y)], 0.25, green)
        drawLine([(p.s, 0), (p.s + 0.01, 0)], 0.25, green, panel="SL")


def join_points(join):
    # 9 points along a join, enough to
    # draw it smooth
    points = []
    for k in range(9):
        s = join.s_from + (join.s_to - join.s_from) * k / 8
        points.append((s, join_at(join, s)[0]))
    return points


def draw_path_lattice(reference_line, scored, layers, joins, boxes,
                      road_width):
    # every join the lattice scored, and
    # the nodes; in SL also the road's
    # edges (grey), the obstacles and
    # the path (dark)
    for join, obstacle_cost in scored:
        draw_both(reference_line, join_points(join), 0.05,
                  join_color(obstacle_cost, 0.35))
    for layer in layers:
        for node in layer:
            draw_both(reference_line,
                      [(node.s, node.l), (node.s + 0.01, node.l)],
                      0.35, "rgb(90, 40, 170)")

    grey = "rgb(150, 145, 135)"
    ink = "rgb(42, 43, 41)"
    end = layers[-1][0].s
    for l in [road_width / 2, -road_width / 2]:
        drawLine([(0, l), (end, l)], 0.15, grey, panel="SL")
    for box in boxes:
        drawLine([(box.s_from, box.l_from), (box.s_to, box.l_from),
                  (box.s_to, box.l_to), (box.s_from, box.l_to),
                  (box.s_from, box.l_from)], 0.15, ink, panel="SL")
    chosen = []
    for join in joins:
        chosen += join_points(join)
    drawLine(chosen, 0.25, ink, panel="SL")
