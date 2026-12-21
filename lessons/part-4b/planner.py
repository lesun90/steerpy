# planner.py
import bisect
import math
from collections import namedtuple

TARGET_SPEED = 5.0  # meters per second

# ---- the path planner's knobs ----

# how far ahead the planner looks, in meters
# along the road
PATH_PLANNING_HORIZON = 50
# the lattice: LAYERS lines across the road,
# spread over the horizon, each with
# NODES_PER_LAYER places (nodes) where the
# car could be
LAYERS = 3
NODES_PER_LAYER = 5
# the boundary buffer: how close to the
# road's edge (its boundary) a node may put
# the car's side, in meters: smaller than
# Part 4a's 1.0, so that on a 5 m road the
# five nodes spread over 2.5 m, not 1 m
BOUNDARY_BUFFER = 0.25
# the replan threshold: a new plan goes on
# from the last one where the car is, if the
# car is within REPLAN_THRESHOLD meters of it
# sideways; else it replans from the car
# itself
REPLAN_THRESHOLD = 0.5

# what a path pays, for every meter.
# Collision: coming closer to an obstacle
# than SAFE_GAP (meters between the car's
# outline and the obstacle's, on the straight
# line between them), closer is worse; and
# touching it, far worse than anything else
SAFE_GAP = 1.0
WEIGHT_COLLISION = 200
HIT_COST = 100000
# lane keep: being off the lane's center
# (meters, squared)
WEIGHT_LANE_KEEP = 1
# path consistency: being off the last plan
# (meters, squared), so that the plan does
# not change its mind
WEIGHT_CONSISTENCY = 0.5
# lateral change: sliding sideways (meters
# sideways per meter along, squared)
WEIGHT_LATERAL_CHANGE = 10

# ---- the speed planner's knobs ----

# the speed planner. False: drive the path at
# TARGET_SPEED, as in Part 4a
SPEED_PLANNER = True
# how far ahead it plans, in seconds. A speed
# profile has a point every TIME_STEP seconds
SPEED_HORIZON = 7.0
TIME_STEP = 0.25
# the speed profiles it samples, in layers of
# time: one layer at each time t in
# TIME_LAYERS (seconds). In each layer,
# cruises: at time t the car has speed a, for
# SPEED_NODES speeds a, evenly from 0 to
# TARGET_SPEED (for 5 m/s: 0, 1, 2, 3, 4, 5).
# And stops: at time t the car stands still
# at s, for STOP_NODES places s, from the car
# out to where an even stop from its speed
# now ends. Plus
# one hard brake, at MAX_BRAKE
TIME_LAYERS = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
SPEED_NODES = 6
STOP_NODES = 5
# how hard the car may speed up and brake
# (m/s per second): a profile beyond is left
# out
MAX_ACCEL = 2.0
MAX_BRAKE = 4.0

# the gap behind a moving obstacle:
# STOP_GAP meters, and TIME_GAP more seconds
# at the car's own speed
STOP_GAP = 3.0
TIME_GAP = 2.0

# what a speed profile pays. Distance:
# every meter it is behind where TARGET_SPEED
# all the way would be, every second
WEIGHT_DISTANCE = 1
# target speed: how far below TARGET_SPEED
# (m/s, squared), every second
WEIGHT_SPEED = 1
# comfort: speeding up or braking (m/s per
# second, squared), every second
WEIGHT_COMFORT = 2
# safety: every meter inside the gap, every
# second; and HIT_COST, above, for being
# inside a region, where the car would touch
WEIGHT_SAFETY = 20

# ---- the shapes of the planner's data ----

# Each is a namedtuple: a tuple whose parts
# have names, so a node's l is node.l

# A point of the reference line, the road's
# middle:
# x, y: where it is (m)
# theta: which way the road goes there
#   (radians, 0 is +x, left is plus)
# kappa: how much the road turns per
#   meter (1 / radius, left is plus)
# s: how far along the road (m)
RoadPoint = namedtuple("RoadPoint", "x y theta kappa s")

# A node: a place the path can go through, in
# SL, and how the path leaves it:
# s: how far along the road (m)
# l: how far left of its middle (m)
# dl: the slope, meters sideways per
#   meter along (0: along the road)
# ddl: the bend, how fast the slope
#   changes per meter (0: straight)
Node = namedtuple("Node", "s l dl ddl")

# An obstacle in SL: the stretch of road it
# covers (m)
Box = namedtuple("Box", "s_from s_to l_from l_to")

# A join: a smooth curve l(s) from one node
# to the next, from s_from to s_to. join_at()
# reads it
Join = namedtuple("Join", "s_from s_to coefficients")

# A way: the cheapest way found from the
# start to a node: what it costs, and its
# joins, in order
Way = namedtuple("Way", "cost joins")

# A point of a speed profile: t seconds from
# now, the car is s meters along the path, at
# this speed (m/s) and acceleration
# (m/s per second)
SpeedPoint = namedtuple("SpeedPoint", "t s speed accel")

# A stretch of the path, from s_from to s_to
# (m): where a moving obstacle blocks it at
# one moment
Stretch = namedtuple("Stretch", "s_from s_to")


# A speed plan: a speed profile (a list of
# SpeedPoints), what it costs in all, and
# what of that it pays for the regions
SpeedPlan = namedtuple("SpeedPlan", "cost region_cost profile")


# ======================================
# THE PLANNER: the three steps
# ======================================

def planner(car, world_model):
    # The road ahead (0), then three steps:
    # where to drive (1), how fast (2), and
    # both together (3). Each is a function
    # below, in this order

    # 0. the road ahead: the reference line,
    # the road's middle from the car on. A
    # list of RoadPoints
    reference_line = build_reference_line(car, world_model)

    # 1. where to drive: the path profile,
    # from Part 4a's SL lattice. Points (x,
    # y, theta, kappa, s)
    path_profile = path_planner(car, world_model, reference_line)

    # 2. how fast along it: the speed
    # profile, the cheapest of a few sampled
    # ones. SpeedPoints (t, s, speed)
    speed_profile = speed_planner(car, world_model, reference_line,
                                  path_profile)

    # 3. both together: the trajectory.
    # Points (x, y, speed, theta, kappa, s,
    # t)
    trajectory = path_speed_combiner(path_profile, speed_profile)
    return trajectory


# ======================================
# 0. THE REFERENCE LINE: the road
#    ahead
# ======================================

def build_reference_line(car, world_model):
    # the road's centerline: a smooth curve
    # through its waypoints
    centerline = road_centerline(world_model)
    # the reference line: the centerline from
    # its point nearest to the car, for the
    # horizon and 10 m more (the car's box
    # and the obstacles past the last layer
    # need road under them), with s counted
    # from there
    return centerline_ahead(centerline, car, world_model.loop,
                            PATH_PLANNING_HORIZON + 10)

# ======================================
# 1. THE PATH PLANNER: where to
#    drive (the SL lattice)
# ======================================

def path_planner(car, world_model, reference_line):
    # where to drive: Part 4a's planner, in
    # six steps. Returns the path profile:
    # points (x, y, theta, kappa, s), s from
    # the car along the path
    road_width = world_model.road_data["width"]

    # 1a. what is in the way: every obstacle
    # as a Box in SL
    boxes = obstacles_in_sl(world_model, reference_line)

    # 1b. where the path starts: on the last
    # plan, where the car is (or at the car,
    # if it is too far off)
    last_plan_nodes = last_plan_in_sl(reference_line)
    start = start_node(car, reference_line, last_plan_nodes)
    # the last plan from the start on:
    # a new path pays for straying from it
    last_plan_ahead = plan_ahead_of(last_plan_nodes, start)

    # 1c. sample: layers of nodes across the
    # road ahead
    layers = sample_nodes(start, road_width, car)

    # 1d. connect: a join from every node to
    # every node of the next layer, each with
    # its cost
    arriving = connect_nodes(start, layers, boxes, car, last_plan_ahead)

    # 1e. search: the cheapest way from the
    # start through one node of every layer
    joins = cheapest_path(start, layers, arriving)

    # 1f. that path back in x and y, and
    # remembered for the next run
    path_profile = path_to_xy(reference_line, start, joins)
    remember_plan(reference_line, start, joins)

    # draw it: TOP VIEW and SL (in DRAWING,
    # at the end)
    draw_reference_line(reference_line)
    draw_path_lattice(reference_line, arriving, layers, joins, boxes,
                      road_width)
    return path_profile


# 1a. what is in the way

def obstacles_in_sl(world_model, reference_line):
    # every obstacle on the road ahead, as
    # the stretch of road it covers in SL: a
    # Box. Only what reaches onto the road:
    # on a loop, the far side of the track
    # can also be within reach of s
    end_s = reference_line[-1].s
    side = world_model.road_data["width"] / 2
    boxes = []
    for obstacle in world_model.obstacles:
        box = box_in_sl(obstacle, reference_line)
        ahead = box.s_to > 0 and box.s_from < end_s
        on_road = box.l_to > -side and box.l_from < side
        if ahead and on_road:
            boxes.append(box)
    return boxes


# 1b. where the path starts

def start_node(car, reference_line, last_plan_nodes):
    # where the path starts, as a Node. On
    # the last plan, where the car is, if the
    # car is within REPLAN_THRESHOLD of it:
    # the new plan goes on from the old one,
    # and the car's aim does not jump. Else
    # from the car itself, leaving the way
    # the car points
    s, l = to_sl(reference_line, car.x, car.y)
    on_last_plan = last_plan_at(last_plan_nodes, s)
    if (on_last_plan is not None
            and abs(on_last_plan.l - l) < REPLAN_THRESHOLD):
        return on_last_plan
    road = point_at(reference_line, s)
    dl = slope_from_heading(car.angle, road, l)
    return Node(s, l, dl, 0.0)


# 1c. sample the nodes

def sample_nodes(start, road_width, car):
    # LAYERS layers, one every
    # PATH_PLANNING_HORIZON / LAYERS meters
    # ahead of the start. Each has
    # NODES_PER_LAYER nodes, spread evenly
    # across the road, as far out as
    # BOUNDARY_BUFFER lets the car's side go.
    # A path arrives at a node straight along
    # the road: slope and bend 0
    edge = road_width / 2 - car.width / 2 - BOUNDARY_BUFFER
    gap = PATH_PLANNING_HORIZON / LAYERS
    layers = []
    for r in range(LAYERS):
        s = start.s + gap * (r + 1)
        layer = []
        for l in spread_evenly(edge, NODES_PER_LAYER):
            layer.append(Node(s, l, 0.0, 0.0))
        layers.append(layer)
    return layers


# 1d. connect the nodes

def connect_nodes(start, layers, boxes, car, last_plan_ahead):
    # every node gets a join from every node
    # of the layer before (the first layer:
    # from the start), and each join its
    # cost. Returns, for every node, the
    # joins arriving at it, as (node before,
    # join, cost, collision cost)
    arriving = {}
    layer_before = [start]
    for layer in layers:
        for node in layer:
            arriving[node] = []
            for before in layer_before:
                join = make_join(before, node)
                # its collision cost is kept:
                # the page colors the join by
                # it
                collision = collision_along(join, boxes, car)
                cost = join_cost(join, collision, last_plan_ahead)
                arriving[node].append((before, join, cost, collision))
        layer_before = layer
    return arriving


def collision_along(join, boxes, car):
    # the collision cost of a join:
    # drive it a meter at a time, and add up
    # what each meter pays
    total = 0.0
    for s, l, dl in meters_along(join):
        total += collision_cost(s, l, boxes, car)
    return total


def join_cost(join, collision, last_plan_ahead):
    # what a join pays: its collision cost,
    # and the other three costs, added up the
    # same way
    total = 0.0
    for s, l, dl in meters_along(join):
        total += lane_keep_cost(l)
        total += consistency_cost(s, l, last_plan_ahead)
        total += lateral_change_cost(dl)
    return total + collision


# the four costs, for one meter of a join:
# their weights are the knobs at the top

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
    # our lane is the whole road: its center
    # is the reference line, l 0
    return WEIGHT_LANE_KEEP * l ** 2


def consistency_cost(s, l, last_plan_ahead):
    # how far from the last plan, where it
    # covers this s
    on_last_plan = last_plan_at(last_plan_ahead, s)
    if on_last_plan is None:
        return 0.0
    return WEIGHT_CONSISTENCY * (l - on_last_plan.l) ** 2


def lateral_change_cost(dl):
    # dl: meters sideways per meter along the
    # road
    return WEIGHT_LATERAL_CHANGE * dl ** 2


# 1e. search: the cheapest way through

def cheapest_path(start, layers, arriving):
    # Dynamic programming, as on the stepping
    # stones: go layer by layer, and write
    # down at every node the cheapest way to
    # it from the start, a Way. The layer
    # before has its ways written down
    # already, so each join is looked at
    # once. The start costs nothing
    cheapest = {start: Way(0.0, [])}
    for layer in layers:
        for node in layer:
            cheapest[node] = cheapest_way_to(node, arriving, cheapest)
    # the cheapest way to any node of the
    # last layer
    last_ways = []
    for node in layers[-1]:
        last_ways.append(cheapest[node])
    return cheapest_of(last_ways).joins


def cheapest_way_to(node, arriving, cheapest):
    # each join arriving at the node comes
    # from a node of the layer before: the
    # cheapest way there, then this join.
    # Keep the cheapest
    ways = []
    for before, join, cost, collision in arriving[node]:
        way = cheapest[before]
        ways.append(Way(way.cost + cost, way.joins + [join]))
    return cheapest_of(ways)


# 1f. the path in x and y

def path_to_xy(reference_line, start, joins):
    # back from SL to x and y: at every point
    # of the reference line from the start to
    # the path's end, step the path's l to
    # the side. Returns the path profile:
    # points (x, y, theta, kappa, s), s from
    # the car along the path
    points = []
    for road in road_points_between(reference_line, start.s,
                                    joins[-1].s_to):
        l, dl, ddl = path_at(joins, road.s)
        points.append(to_xy(road, l, dl, ddl))
    return with_distance_along(points)

# ======================================
# 2. THE SPEED PLANNER: how fast
#    along the path (the ST graph)
# ======================================

def speed_planner(car, world_model, reference_line, path_profile):
    # how fast along the path, in four steps.
    # Returns the speed profile: SpeedPoints
    # (t, s, speed), one every TIME_STEP
    # seconds, s along the path
    start_speed = max(0.0, car.speed)

    # 2a. predict: every moving obstacle as a
    # region of the ST graph
    regions = regions_on_path(world_model, reference_line, path_profile, car)

    # 2b. sample: the speed profiles to
    # choose from. Without the speed planner:
    # only TARGET_SPEED, all the way
    if SPEED_PLANNER:
        profiles = sample_speed_profiles(start_speed)
    else:
        profiles = [cruise_profile(TARGET_SPEED, 1.0, TARGET_SPEED)]

    # 2c. score: what each profile pays
    plans = []
    for profile in profiles:
        plans.append(score_profile(profile, regions))

    # 2d. choose: the cheapest
    best = cheapest_of(plans)

    # draw it: TOP VIEW and ST (in DRAWING,
    # at the end)
    draw_predictions(world_model, reference_line)
    draw_st(regions, plans, best)
    return best.profile


# 2a. predict the moving obstacles

def regions_on_path(world_model, reference_line, path_profile, car):
    # every moving obstacle as a region of
    # the ST graph: at every TIME_STEP, the
    # Stretch of path it blocks (None while
    # it is off the path)
    regions = []
    for mover in world_model.moving_obstacles:
        stretches = []
        for t in profile_times():
            future = predict(mover, reference_line, t)
            stretches.append(stretch_on_path(future, path_profile, car,
                                             world_model))
        regions.append(stretches)
    return regions


def predict(mover, reference_line, t):
    # where a moving obstacle will be in t
    # seconds, as a guess. A car drives on at
    # its speed now, in its lane, along the
    # road. A pedestrian walking toward the
    # path, who gets there within the
    # horizon, steps onto it where they cross
    # it, and stays there; anyone else stays
    # where they are. So a pedestrian blocks
    # the path from the moment they start to
    # cross until they step out of the lane.
    # Real cars have a prediction module for
    # this
    if mover["kind"] == "car":
        distance = mover["speed"] * t
        return moved_along_road(mover, reference_line, distance)
    spot = crossing_spot(mover, reference_line, SPEED_HORIZON)
    if spot is not None:
        return spot
    return mover


def stretch_on_path(obstacle, path_profile, car, world_model):
    # the Stretch of path an obstacle blocks:
    # where its Box is along the path, longer
    # by half the car at each end (s is the
    # car's middle). Only if it is in the
    # lane, and ahead; else None
    box = box_in_sl(obstacle, path_profile)
    lane = world_model.road_data["width"] / 2
    in_lane = box.l_from < lane and box.l_to > -lane
    ahead = box.s_to > 0 and box.s_from < path_profile[-1][4]
    if not (in_lane and ahead):
        return None
    return Stretch(box.s_from - car.length / 2, box.s_to + car.length / 2)


# 2b. sample the speed profiles

def sample_speed_profiles(start_speed):
    # the speed profiles to choose from, all
    # from the car's speed now: in each time
    # layer, a cruise to every speed node and
    # a stop at every stop node; and a hard
    # brake. Then only those within the car's
    # limits
    profiles = [hard_brake_profile(start_speed)]
    for t in TIME_LAYERS:
        for k in range(SPEED_NODES):
            a = TARGET_SPEED * k / (SPEED_NODES - 1)
            profiles.append(cruise_profile(start_speed, t, a))
        for k in range(STOP_NODES):
            s = start_speed / 2 * t * k / (STOP_NODES - 1)
            profiles.append(stop_profile(start_speed, t, s))
    feasible = []
    for profile in profiles:
        if within_limits(profile, start_speed):
            feasible.append(profile)
    return feasible


def cruise_profile(start_speed, t, a):
    # at time t at speed a, then on at a.
    # Smooth: a polynomial of degree 5
    # (quintic) in time, its speed changing
    # gently at both ends. That puts it at s
    # = (start_speed + a) / 2 * t at time t
    s = (start_speed + a) / 2 * t
    return quintic_profile(start_speed, s, a, t)


def stop_profile(start_speed, t, s):
    # at time t, standing still at s, then
    # stay (quintic too)
    return quintic_profile(start_speed, s, 0.0, t)


def hard_brake_profile(start_speed):
    # brake at MAX_BRAKE until standing: the
    # way out when nothing else is safe
    return hardest_brake(start_speed)


def within_limits(profile, start_speed):
    # never backwards, never faster than
    # TARGET_SPEED (the speed limit; or the
    # car's speed now, if it is above), and
    # never harder than MAX_ACCEL or
    # MAX_BRAKE
    top = max(TARGET_SPEED, start_speed)
    for point in profile:
        if point.speed < -0.01 or point.speed > top + 0.01:
            return False
        if point.accel > MAX_ACCEL + 0.01 or point.accel < -MAX_BRAKE - 0.01:
            return False
    return True


# 2c. score a profile

def score_profile(profile, regions):
    # what a speed profile pays: the four
    # costs below. The safety part is kept on
    # its own too: the page colors the
    # profile by it
    distance = 0.0
    speed = 0.0
    comfort = 0.0
    safety = 0.0
    for k in range(1, len(profile)):
        point = profile[k]
        distance += distance_cost(point.t, point.s) * TIME_STEP
        speed += speed_cost(point.speed) * TIME_STEP
        comfort += comfort_cost(point.accel) * TIME_STEP
        for region in regions:
            if region[k] is not None:
                safety += safety_cost(point.s, point.speed,
                                      region[k]) * TIME_STEP
    return SpeedPlan(distance + speed + comfort + safety, safety, profile)


# the four costs: their weights are the knobs
# at the top

def distance_cost(t, s):
    # meters behind where TARGET_SPEED all
    # the way would be at time t. Paid every
    # moment, not only at the end: a profile
    # that gets to a stop sooner, and stands
    # there, pays less than one that crawls
    # to the same spot
    return WEIGHT_DISTANCE * max(0.0, TARGET_SPEED * t - s)


def speed_cost(speed):
    # how far below TARGET_SPEED
    return WEIGHT_SPEED * max(0.0, TARGET_SPEED - speed) ** 2


def comfort_cost(accel):
    return WEIGHT_COMFORT * accel ** 2


def safety_cost(s, speed, stretch):
    # the car at s, at this speed, and the
    # Stretch a region blocks: inside it,
    # HIT_COST, and more the faster (when no
    # profile stays out, the slowest is
    # best); behind it, closer than the gap
    # (STOP_GAP, and TIME_GAP seconds at this
    # speed), closer is worse; past it,
    # closer than STOP_GAP
    if stretch.s_from <= s <= stretch.s_to:
        return HIT_COST * (1 + speed)
    if s < stretch.s_from:
        room = stretch.s_from - s
        wanted = STOP_GAP + TIME_GAP * speed
    else:
        room = s - stretch.s_to
        wanted = STOP_GAP
    return WEIGHT_SAFETY * max(0.0, wanted - room)


# ======================================
# 3. THE COMBINER: the path and the
#    speed, as one trajectory
# ======================================

def path_speed_combiner(path_profile, speed_profile):
    # the trajectory: each point of the path,
    # with the speed and the time the speed
    # profile gives at its s. Points (x, y,
    # speed, theta, kappa, s, t)
    trajectory = []
    for x, y, theta, kappa, s in path_profile:
        # only as far as the speed profile
        # gets (what comes after, a later
        # plan will say), and at least two
        # points, for the wheel to aim along
        if len(trajectory) >= 2 and s > speed_profile[-1].s:
            break
        speed, t = speed_and_time_at(speed_profile, s)
        trajectory.append((x, y, speed, theta, kappa, s, t))
    return trajectory


# ======================================
# TOOLS: the math behind the steps
# ======================================

# The memory, the geometry and the Python
# behind the steps. You can use these without
# reading them.

# -- what the planner remembers from
# run to run --

# the road's centerline: made on the first
# run, from the road's waypoints, and again
# only if the road changes
waypoints = None
centerline = []
# the last plan, as points
# (x, y, l, dl, ddl). Kept in x and y: s
# counts from the car, so it changes as the
# car moves, and is found again next run. l,
# dl and ddl stay as they are
last_plan = []


def road_centerline(world_model):
    # the whole road's centerline, as
    # RoadPoints: made again only if the road
    # changes
    global waypoints, centerline
    road = world_model.road_data
    if road["waypoints"] != waypoints:
        waypoints = road["waypoints"]
        centerline = smooth_curve(waypoints, world_model.loop,
                                  road["sample_distance"])
    return centerline


def remember_plan(reference_line, start, joins):
    # the chosen path, kept for the next run
    # as points (x, y, l, dl, ddl)
    global last_plan
    last_plan = []
    for road in road_points_between(reference_line, start.s,
                                    joins[-1].s_to):
        l, dl, ddl = path_at(joins, road.s)
        x, y, _, _ = to_xy(road, l, dl, ddl)
        last_plan.append((x, y, l, dl, ddl))


def last_plan_in_sl(reference_line):
    # the last plan, as Nodes in this run's
    # SL: the car has moved, so s is found
    # again from x and y
    result = []
    for x, y, l, dl, ddl in last_plan:
        s, _ = to_sl(reference_line, x, y)
        result.append(Node(s, l, dl, ddl))
    return result


def plan_ahead_of(last_plan_nodes, start):
    # the last plan's Nodes from the start on
    result = []
    for node in last_plan_nodes:
        if node.s >= start.s:
            result.append(node)
    return result


# -- the Python behind the steps --

def centerline_ahead(centerline, car, loop, length):
    # the centerline from its point nearest
    # to the car on, for `length` meters, as
    # RoadPoints with s counted from that
    # point. On a loop, on past the last
    # point to the first
    nearest = nearest_index(centerline, car.x, car.y)
    result = []
    s = 0.0
    for k in range(len(centerline)):
        i = nearest + k
        if loop:
            i = i % len(centerline)
        elif i >= len(centerline):
            break
        point = centerline[i]
        if result:
            s += math.dist((result[-1].x, result[-1].y),
                           (point.x, point.y))
        if s > length:
            break
        result.append(RoadPoint(point.x, point.y, point.theta,
                                point.kappa, s))
    return result


def box_in_sl(obstacle, reference_line):
    # an obstacle as the stretch of road it
    # covers: its four corners in SL, and the
    # smallest and largest s and l of them.
    # SteerPy hands each obstacle of
    # world_config.py over as a dict: x, y,
    # length, width, heading_deg
    corners = [to_sl(reference_line, x, y)
               for x, y in corners_of(obstacle)]
    s_values = [s for s, l in corners]
    l_values = [l for s, l in corners]
    return Box(min(s_values), max(s_values), min(l_values), max(l_values))


def spread_evenly(edge, count):
    # `count` values of l, evenly from -edge
    # to edge; one alone sits in the middle,
    # at 0
    if count == 1:
        return [0.0]
    values = []
    for i in range(count):
        values.append(-edge + 2 * edge * i / (count - 1))
    return values


def meters_along(join):
    # points along a join, about a meter
    # apart, from a meter past its start to
    # its end: (s, l, dl) at each
    meters = max(1, round(join.s_to - join.s_from))
    points = []
    for k in range(1, meters + 1):
        s = join.s_from + (join.s_to - join.s_from) * k / meters
        l, dl, _ = join_at(join, s)
        points.append((s, l, dl))
    return points


def cheapest_of(ways):
    # the Way (or SpeedPlan) that costs least
    # (the first of them, if some cost the
    # same)
    best = ways[0]
    for way in ways[1:]:
        if way.cost < best.cost:
            best = way
    return best


def road_points_between(reference_line, s_from, s_to):
    # the road's middle at exactly s_from,
    # then every RoadPoint after it, up to
    # s_to
    points = [road_point_at(reference_line, s_from)]
    for p in reference_line:
        if s_from < p.s <= s_to:
            points.append(p)
    return points


def with_distance_along(points):
    # points (x, y, theta, kappa), each with
    # its s: how far along them from the
    # first
    result = []
    s = 0.0
    previous = None
    for x, y, theta, kappa in points:
        if previous is not None:
            s += math.dist(previous, (x, y))
        previous = (x, y)
        result.append((x, y, theta, kappa, s))
    return result


def profile_times():
    # the times of a speed profile's points:
    # 0, TIME_STEP, 2 * TIME_STEP, ... out to
    # SPEED_HORIZON
    steps = round(SPEED_HORIZON / TIME_STEP)
    return [k * TIME_STEP for k in range(steps + 1)]


def quintic_profile(start_speed, end_s, end_speed, end_time):
    # a speed profile from s 0 at start_speed
    # (acceleration 0) to end_s at end_speed
    # with acceleration 0 at end_time: s(t) =
    # c0 + c1 t + ... + c5 t^5, the
    # coefficients from those six conditions
    T = end_time
    h = end_s - start_speed * T
    v = end_speed - start_speed
    c3 = (10 * h - 4 * v * T) / T ** 3
    c4 = (-15 * h + 7 * v * T) / T ** 4
    c5 = (6 * h - 3 * v * T) / T ** 5
    return polynomial_profile([0.0, start_speed, 0.0, c3, c4, c5], T)


def polynomial_profile(c, end_time):
    # SpeedPoints of s(t) = c[0] + c[1] t +
    # ... + c[5] t^5 up to end_time, and
    # after it on at the end speed
    profile = []
    for t in profile_times():
        u = min(t, end_time)
        s = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))))
        speed = c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4]
                                                           + u * 5 * c[5])))
        accel = 2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5]))
        if t > end_time:
            s += speed * (t - end_time)
            accel = 0.0
        profile.append(SpeedPoint(t, s, speed, accel))
    return profile


def hardest_brake(start_speed):
    # SpeedPoints: brake at MAX_BRAKE until
    # standing
    profile = []
    stop_time = start_speed / MAX_BRAKE
    for t in profile_times():
        u = min(t, stop_time)
        speed = start_speed - MAX_BRAKE * u
        s = (start_speed + speed) / 2 * u
        accel = -MAX_BRAKE if t < stop_time else 0.0
        profile.append(SpeedPoint(t, s, speed, accel))
    return profile


def speed_and_time_at(speed_profile, s):
    # the speed at s, and when the car gets
    # there (seconds from now): a straight
    # line between the two profile points
    # around s. Where the profile stands
    # still before s, s is "stop": what comes
    # after the wait, a later plan will say
    for k in range(1, len(speed_profile)):
        a, b = speed_profile[k - 1], speed_profile[k]
        if b.s <= a.s:
            return 0.0, math.inf
        if s <= b.s:
            f = max(0.0, (s - a.s) / (b.s - a.s))
            return a.speed + (b.speed - a.speed) * f, a.t + (b.t - a.t) * f
    # past the profile's end: on at its last
    # speed, or stopped for good
    last = speed_profile[-1]
    if last.speed == 0:
        return 0.0, math.inf
    return last.speed, last.t + (s - last.s) / last.speed


# -- the geometry behind the steps --

def to_sl(line, x, y):
    # (x, y) as (s, l) along a line of points
    # (x, y, theta, kappa, s), such as the
    # reference line: from its nearest point,
    # how far along its direction
    # (cos and sin of theta), and how far
    # across
    rx, ry, theta, kappa, s = line[nearest_index(line, x, y)]
    dx, dy = x - rx, y - ry
    along = dx * math.cos(theta) + dy * math.sin(theta)
    across = -dx * math.sin(theta) + dy * math.cos(theta)
    return s + along, across


def to_xy(road, l, dl, ddl):
    # a RoadPoint moved l to the left:
    # x, y, and the heading and curve of a
    # path with this slope and bend there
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
    # (x, y); each point starts with its x
    # and y
    best = 0
    best_distance = math.dist(points[0][:2], (x, y))
    for i in range(1, len(points)):
        distance = math.dist(points[i][:2], (x, y))
        if distance < best_distance:
            best, best_distance = i, distance
    return best


def point_at(reference_line, s):
    # the RoadPoint nearest to s. The points
    # are in order of s: bisect finds the
    # first one at or past s, and the one
    # before may be nearer
    i = bisect.bisect_left(reference_line, s, key=lambda p: p.s)
    return min(reference_line[max(0, i - 1):i + 1],
               key=lambda p: abs(p.s - s))


def road_point_at(reference_line, s):
    # the road's middle at exactly s:
    # the nearest RoadPoint, moved along the
    # road the last bit
    road = point_at(reference_line, s)
    return RoadPoint(road.x + (s - road.s) * math.cos(road.theta),
                     road.y + (s - road.s) * math.sin(road.theta),
                     road.theta, road.kappa, s)


def moved_along_road(mover, reference_line, distance):
    # a moving obstacle, `distance` meters on
    # along the road, as far to the side of
    # its middle as now, and facing along it.
    # A copy of its dict: {**mover} copies it
    s, l = to_sl(reference_line, mover["x"], mover["y"])
    road = road_point_at(reference_line, s + distance)
    x, y, theta, _ = to_xy(road, l, 0, 0)
    return {**mover, "x": x, "y": y, "heading_deg": math.degrees(theta)}


def crossing_spot(mover, reference_line, within):
    # a moving obstacle where it meets the
    # reference line, walking straight on
    # from where it is, if it gets there
    # within `within` seconds: a copy of its
    # dict. None if it stands, walks away, or
    # is further off. Which way it goes: how
    # far to the side it is now, and a step
    # (0.1 m) on
    if mover["speed"] <= 0:
        return None
    _, l = to_sl(reference_line, mover["x"], mover["y"])
    _, l_next = to_sl(reference_line, *step_on(mover, 0.1))
    closer_per_meter = (abs(l) - abs(l_next)) / 0.1
    if closer_per_meter <= 0:
        return None
    distance = abs(l) / closer_per_meter
    if distance / mover["speed"] > within:
        return None
    x, y = step_on(mover, distance)
    return {**mover, "x": x, "y": y}


def step_on(mover, distance):
    # (x, y) `distance` meters on, the way a
    # moving obstacle faces
    angle = math.radians(mover["heading_deg"])
    return (mover["x"] + distance * math.cos(angle),
            mover["y"] + distance * math.sin(angle))


def corners_of(obstacle):
    # an obstacle's four corners, in x and y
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
    # the slope dl of a path that leaves l to
    # the side of a RoadPoint the way the car
    # points: from the car's heading against
    # the road's (turned into -pi to pi)
    heading = math.radians(angle_deg) - road.theta
    heading = (heading + math.pi) % (2 * math.pi) - math.pi
    return math.tan(heading) * (1 - road.kappa * l)


def last_plan_at(last_plan_nodes, s):
    # the last plan at s, as a Node: in
    # between its two points around s. None
    # if it does not reach s
    for a, b in zip(last_plan_nodes, last_plan_nodes[1:]):
        if a.s <= s <= b.s and a.s < b.s:
            f = (s - a.s) / (b.s - a.s)
            return Node(s, a.l + (b.l - a.l) * f,
                        a.dl + (b.dl - a.dl) * f,
                        a.ddl + (b.ddl - a.ddl) * f)
    return None


def gap_to(box, s, l, car):
    # meters between the car's box at (s, l)
    # and an obstacle's Box: how far apart
    # along the road, how far across, and the
    # straight line between them; 0 if they
    # touch
    s_from, s_to, l_from, l_to = box
    along = max(s_from - (s + car.length / 2), (s - car.length / 2) - s_to, 0)
    side = max(l_from - (l + car.width / 2), (l - car.width / 2) - l_to, 0)
    return math.hypot(along, side)


def make_join(a, b):
    # a smooth curve l(s) from node a,
    # leaving with its slope and bend, to
    # node b, arriving straight along the
    # road and without bending. A polynomial
    # of degree 5 (quintic)
    t = b.s - a.s
    # what is left to do after the start's
    # own l, slope and bend:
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
    # l, dl and ddl of the chosen path, a
    # list of Joins, at s
    for join in joins:
        if s <= join.s_to:
            return join_at(join, max(s, join.s_from))
    return join_at(joins[-1], joins[-1].s_to)


def smooth_curve(points, loop, gap):
    # a smooth curve through the waypoints
    # (which can be far apart), as RoadPoints
    # about every `gap` meters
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
    # one coordinate (x or y) of the curve
    # from p1 to p2, at t from 0 to 1: where
    # it is, and how fast that changes (first
    # and second derivative). It is the curve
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
# DRAWING: the page's panels. You can skip
# this too
# ======================================

def join_color(obstacle_cost, strength, full=WEIGHT_COLLISION):
    # purple when a join pays nothing for
    # obstacles, red when it pays `full` or
    # more
    if full > 0:
        red = min(1.0, obstacle_cost / full)
    else:
        # a weight of 0: only a hit is red
        red = float(obstacle_cost > 0)
    alpha = strength + (1 - strength) * red
    return (f"rgba({170 + 60 * red:.0f}, {90 - 60 * red:.0f}, "
            f"{255 - 215 * red:.0f}, {alpha:.2f})")


def draw_both(reference_line, sl_points, width, color):
    # a line in TOP VIEW, along the road, and
    # the same line in the SL panel:
    # s across, l up
    road = []
    for s, l in sl_points:
        x, y, _, _ = to_xy(road_point_at(reference_line, s), l, 0, 0)
        road.append((x, y))
    drawLine(road, width, color)
    drawLine(sl_points, width, color, panel="SL", axes=("s", "l"))


def draw_reference_line(reference_line):
    # green: the line, and a dot on each of
    # its points. In TOP VIEW along the road;
    # in SL it is l = 0
    green = "rgb(40, 140, 80)"
    drawLine([(p.x, p.y) for p in reference_line], 0.1, green)
    end = reference_line[-1].s
    drawLine([(0, 0), (end, 0)], 0.1, green, panel="SL", axes=("s", "l"))
    for p in reference_line:
        drawLine([(p.x, p.y), (p.x + 0.01, p.y)], 0.25, green)
        drawLine([(p.s, 0), (p.s + 0.01, 0)], 0.25, green, panel="SL")


def join_points(join):
    # 9 points along a join, enough to draw
    # it smooth
    points = []
    for k in range(9):
        s = join.s_from + (join.s_to - join.s_from) * k / 8
        points.append((s, join_at(join, s)[0]))
    return points


def draw_path_lattice(reference_line, arriving, layers, joins, boxes,
                      road_width):
    # every join the lattice scored, colored
    # by its collision cost, and the nodes;
    # in SL also the road's edges (grey), the
    # obstacles (wood brown, as the crates)
    # and the path (dark)
    for joins_in in arriving.values():
        for before, join, cost, collision in joins_in:
            draw_both(reference_line, join_points(join), 0.05,
                      join_color(collision, 0.35))
    for layer in layers:
        for node in layer:
            draw_both(reference_line,
                      [(node.s, node.l), (node.s + 0.01, node.l)],
                      0.35, "rgb(90, 40, 170)")

    grey = "rgb(150, 145, 135)"
    wood = "rgb(125, 90, 53)"
    ink = "rgb(42, 43, 41)"
    end = layers[-1][0].s
    for l in [road_width / 2, -road_width / 2]:
        drawLine([(0, l), (end, l)], 0.15, grey, panel="SL")
    for box in boxes:
        drawLine([(box.s_from, box.l_from), (box.s_to, box.l_from),
                  (box.s_to, box.l_to), (box.s_from, box.l_to),
                  (box.s_from, box.l_from)], 0.25, wood, panel="SL")
    chosen = []
    for join in joins:
        chosen += join_points(join)
    drawLine(chosen, 0.25, ink, panel="SL")


def draw_st(regions, plans, best):
    # the ST panel: every speed profile it
    # sampled, faint, redder the more it paid
    # for the regions (red right through, if
    # it runs into one); each region, hatched
    # and outlined; and the chosen profile,
    # on top
    for plan in plans:
        color = join_color(plan.region_cost, 0.3, 3 * WEIGHT_SAFETY)
        drawLine([(p.t, p.s) for p in plan.profile], 0.05, color,
                 panel="ST", axes=("t", "s"))
    times = profile_times()
    for region in regions:
        lower, upper = [], []
        for t, stretch in zip(times, region):
            if stretch is None:
                continue
            lower.append((t, stretch.s_from))
            upper.append((t, stretch.s_to))
            drawLine([(t, stretch.s_from), (t, stretch.s_to)], 0.15,
                     "rgba(196, 50, 42, 0.5)", panel="ST")
        if lower:
            drawLine(lower + upper[::-1] + lower[:1], 0.12,
                     "rgb(150, 35, 30)", panel="ST")
    drawLine([(p.t, p.s) for p in best.profile], 0.25,
             "rgb(42, 43, 41)", panel="ST", axes=("t", "s"))


def draw_predictions(world_model, reference_line):
    # in TOP VIEW: where each moving obstacle
    # will be, as the planner guesses, over
    # SPEED_HORIZON
    for mover in world_model.moving_obstacles:
        points = []
        for k in range(15):
            future = predict(mover, reference_line, SPEED_HORIZON * k / 14)
            points.append((future["x"], future["y"]))
        drawLine(points, 0.15, "rgba(196, 50, 42, 0.7)")
