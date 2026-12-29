# world_config.py

# the middle of the road:
# points (x, y), in meters.
# The car starts at the first one, and drives
# from left to right. Part 4a's road.
waypoints = [
    (-20, 0),
    (-10, 0),
    (0, 0),
    (10, 0),
    (20, 0),
    (30, 0),
    (40, 0),
    (50, 0),
    (60, 0),
    (70, 10),
    (70, 25),
    (60, 35),
    (50, 35),
    (40, 35),
    (30, 35),
    (20, 35),
    (10, 35),
    (0, 35),
    (-10, 35),
    (-20, 35),
    (-30, 25),
    (-30, 10),
]
road_width = 5  # meters: one lane
loop = True    # back to the first point

# painted on the road, for looks: nothing
# crashes into a crosswalk. Each is (x, y,
# length, width, heading_deg), its length
# across the road
crosswalks = [
    (40, 0, 5, 4, 90),
    (19, 35, 5, 4, 90),
]

# things that move: each one a kind ("car" or
# "pedestrian") and a route of points
# (x, y, speed), speed in m/s. A point
# (x, y, speed, wait_s) also stands there for
# wait_s seconds. A route of two points that
# loops goes back and forth. SCENARIO picks
# one of SCENARIOS below; the Scenario menu
# on the page sets it too
SCENARIO = "Stop and go"

# a car ahead, around and around the road,
# 11.5 m in front at the start. It slows down,
# stops twice (3 and 4 seconds), and goes
# again, as in a traffic jam
STOP_AND_GO = [
    {"kind": "car", "loop": True, "route": [
        (16, 0, 4), (24, 0, 4),
        (34, 0, 0.5, 3), (42, 0, 3),
        (50, 0, 4), (60, 0, 4), (70, 10, 3),
        (70, 25, 3), (60, 35, 4), (50, 35, 4),
        (40, 35, 4), (32, 35, 4), (23, 35, 0.5, 4),
        (15, 35, 3), (7, 35, 4), (-10, 35, 4),
        (-20, 35, 4), (-30, 25, 3), (-30, 10, 3),
        (-20, 0, 4), (-10, 0, 4), (6, 0, 4)]},
]

# two crosswalks: at x = 40 on the bottom
# street, and at x = 19 on the top one. People
# cross back and forth at WALK_SPEED m/s, and
# wait at the curb (6 m from the middle of
# the road) before they cross again. Those on
# the bottom street set off when the car is
# 26 m away (trigger_m), each after its own
# wait (start_s)
WALK_SPEED = 1.0
CROSSWALK = [
    {"kind": "pedestrian", "loop": True,
     "trigger_m": 26, "start_s": 2, "route": [
         (40, -6, WALK_SPEED, 4),
         (40, 6, WALK_SPEED, 6)]},
    {"kind": "pedestrian", "loop": True,
     "trigger_m": 26, "route": [
         (38.8, 6, WALK_SPEED, 7),
         (38.8, -6, WALK_SPEED, 3)]},
    {"kind": "pedestrian", "loop": True,
     "trigger_m": 26, "start_s": 5, "route": [
         (41, -6, WALK_SPEED * 1.3, 9),
         (41, 6, WALK_SPEED * 1.3, 2)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 20, "route": [
         (20, 41, WALK_SPEED, 5),
         (20, 29, WALK_SPEED, 5)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 26, "route": [
         (18.5, 29, WALK_SPEED * 0.8, 8),
         (18.5, 41, WALK_SPEED * 0.8, 4)]},
]

# one person steps out across the bottom street
# at x = 40, from the curb on the car's left,
# as soon as the car is 12 m from them
SUDDEN_CROSSING = [
    {"kind": "pedestrian", "speed": 1.4,
     "trigger_m": 12, "route": [(40, 6), (40, -7)]},
]

# a city block, with its own road: one way
# around the block, two lanes wide. Three
# side streets cross it, six intersections in
# all, with a crosswalk before each. In two
# places boxes have fallen onto the right
# half of the road: the path has to go around
# them.
# A car ahead stops for people on the
# crosswalks; cars on the side streets stop
# at their stop line (a route point with a
# wait) and cross when it is clear; people
# cross, and people walk along the road
CITY_ROAD = [
    (-50, -30), (-40, -30), (-30, -30),
    (-20, -30), (-10, -30), (0, -30),
    (10, -30), (20, -30), (30, -30),
    (40, -30), (50, -30), (60, -20),
    (60, -10), (60, 0), (60, 10), (60, 20),
    (50, 30), (40, 30), (30, 30), (20, 30),
    (10, 30), (0, 30), (-10, 30), (-20, 30),
    (-30, 30), (-40, 30), (-50, 30),
    (-60, 20), (-60, 10), (-60, 0),
    (-60, -10), (-60, -20),
]
CITY_CAR = 4.5   # m/s, the car ahead
CROSS = 5        # m/s, the side streets' cars
CITY_STREET = {
    "car_init": [-42, -30, 0, 0, 4],
    "waypoints": CITY_ROAD,
    "road_width": 8,
    "side_roads": [
        [(-20, -70), (-20, 70)],
        [(20, -70), (20, 70)],
        [(-100, 0), (100, 0)],
    ],
    "crosswalks": [
        (-27, -30, 8, 4, 90), (13, -30, 8, 4, 90),
        (60, -7, 8, 4, 0), (27, 30, 8, 4, 90),
        (-13, 30, 8, 4, 90), (-60, 7, 8, 4, 0),
    ],
    # boxes on the road, as if fallen off a
    # truck
    "obstacles": [
        (-7.5, -31.2, 1.4, 1.1, 23),
        (-5.2, -30.6, 1, 0.9, -12),
        (-3.6, -32.4, 1.6, 1.2, 41),
        (-6, -33.1, 0.8, 0.8, 8),
        (42.5, 31, 1.2, 1, -18),
        (40.2, 32.3, 1.6, 1.1, 30),
        (38.4, 30.8, 0.9, 0.9, 12),
        (36.8, 32.9, 1.3, 1, -35),
    ],
    "moving_obstacles": [
        # the car ahead, around the boxes
        {"kind": "car", "speed": CITY_CAR, "loop": True,
         "route": [
             (-30, -30), (-20, -30), (-13, -29),
             (-9, -28), (-1, -28), (3, -29),
             (10, -30), (20, -30), (30, -30),
             (40, -30), (50, -30), (60, -20, 3),
             (60, -10), (60, 0), (60, 10),
             (60, 20, 3), (50, 30), (47, 29),
             (44, 28), (36, 28), (33, 29),
             (27, 30), (20, 30), (10, 30), (0, 30),
             (-10, 30), (-20, 30), (-30, 30),
             (-40, 30), (-50, 30), (-60, 20, 3),
             (-60, 10), (-60, 0), (-60, -10),
             (-60, -20, 3), (-50, -30), (-40, -30)]},
        # the side streets: one car each,
        # down one lane and back up the
        # other, with a stop line before each
        # crossing
        {"kind": "car", "speed": CROSS, "loop": True,
         "route": [
             (18, 66), (18, 38, CROSS, 2),
             (18, -22, CROSS, 2), (18, -66),
             (20, -69), (22, -66),
             (22, -38, CROSS, 2), (22, 22, CROSS, 2),
             (22, 66), (20, 69)]},
        {"kind": "car", "speed": CROSS, "loop": True,
         "start_s": 6, "route": [
             (-96, -2), (-68, -2, CROSS, 2),
             (52, -2, CROSS, 2), (96, -2),
             (99, 0), (96, 2),
             (68, 2, CROSS, 2), (-52, 2, CROSS, 2),
             (-96, 2), (-99, 0)]},
        # people crossing. The first one steps
        # out as soon as the car is 13 m away
        {"kind": "pedestrian", "loop": True,
         "trigger_m": 13, "route": [
             (-27, -37, 1.4, 9),
             (-27, -23, 1.4, 9)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 8,
         "route": [(12.3, -37, 1.1, 6),
                   (12.3, -23, 1.1, 5)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 10, "route": [
             (13.7, -23, 1.0, 4),
             (13.7, -37, 1.0, 7)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 5, "route": [
             (53, -7, 1.1, 6), (67, -7, 1.1, 6)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 5, "route": [
             (27, 23, 1.0, 8), (27, 37, 1.0, 4)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 20, "route": [
             (-12.3, 37, 1.2, 5),
             (-12.3, 23, 1.2, 7)]},
        {"kind": "pedestrian", "loop": True,
         "start_s": 35, "route": [
             (-13.7, 23, 0.9, 6),
             (-13.7, 37, 0.9, 5)]},
        # people walking along the road
        {"kind": "pedestrian", "speed": 1.3,
         "loop": True,
         "route": [(-14, -36.5), (9, -36.5)]},
        {"kind": "pedestrian", "speed": 1.1,
         "loop": True,
         "route": [(14, 36.5), (-9, 36.5)]},
        {"kind": "pedestrian", "speed": 1.2,
         "loop": True,
         "route": [(66.5, 6), (66.5, 24)]},
    ],
}

# each scene, and where the car starts in it:
# a few meters before something happens,
# already driving: car_init is [x, y,
# heading_deg, steering_deg, speed]
SCENARIOS = {
    "Stop and go": {
        "car_init": [-0.5, 0, 0, 0, 4],
        "moving_obstacles": STOP_AND_GO},
    "Crosswalk": {"moving_obstacles": CROSSWALK},
    "Sudden crossing": {
        "car_init": [16, 0, 0, 0, 5],
        "moving_obstacles": SUDDEN_CROSSING},
    "City street": CITY_STREET,
}
# the scenario's own road, side roads,
# crosswalks and obstacles where it has them;
# else the ones above
scene = SCENARIOS[SCENARIO]
waypoints = scene.get("waypoints", waypoints)
road_width = scene.get("road_width", road_width)
car_init = scene.get("car_init")
side_roads = scene.get("side_roads", [])
crosswalks = scene.get("crosswalks", crosswalks)
obstacles = scene.get("obstacles", [])
moving_obstacles = scene["moving_obstacles"]
