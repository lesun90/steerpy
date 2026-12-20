# world_config.py

# the middle of the road:
# points (x, y), in meters.
# The car starts at the first one. Part 4a's
# road.
waypoints = [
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
]
road_width = 5  # meters: one lane
loop = True    # back to the first point

# things that move: each one a kind ("car" or
# "pedestrian") and a route of points
# (x, y, speed), speed in m/s. A point
# (x, y, speed, wait_s) also stands there for
# wait_s seconds. A route of two points that
# loops goes back and forth. SCENARIO picks
# one of SCENARIOS below; the Scenario menu
# on the page sets it too
SCENARIO = "Stop and go"

# a car ahead, around and around the road, 30
# m ahead at the start. It slows down, stops
# twice (3 and 4 seconds), and goes again, as
# in a traffic jam
STOP_AND_GO = [
    {"kind": "car", "loop": True, "route": [
        (30, 35, 4), (20, 35, 4), (10, 35, 2),
        (0, 35, 0.5, 3), (-10, 35, 3),
        (-20, 35, 4), (-30, 25, 3), (-30, 10, 3),
        (-20, 0, 4), (-10, 0, 4), (0, 0, 4),
        (10, 0, 2), (20, 0, 0.5, 4), (30, 0, 3),
        (40, 0, 4), (50, 0, 4), (60, 0, 4),
        (70, 10, 3), (70, 25, 3), (60, 35, 4),
        (50, 35, 4), (40, 35, 4)]},
]

# two crosswalks: at x = 0 on the top street,
# and at x = 20 on the bottom one. People
# cross back and forth at WALK_SPEED m/s, and
# wait at the curb (6 m from the middle of
# the road) before they cross again. Each
# sets off at its own time (start_s)
WALK_SPEED = 1.0
CROSSWALK = [
    {"kind": "pedestrian", "loop": True,
     "start_s": 6, "route": [
         (0, 41, WALK_SPEED, 4),
         (0, 29, WALK_SPEED, 6)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 9, "route": [
         (1.2, 29, WALK_SPEED, 7),
         (1.2, 41, WALK_SPEED, 3)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 4, "route": [
         (-1, 41, WALK_SPEED * 1.3, 9),
         (-1, 29, WALK_SPEED * 1.3, 2)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 20, "route": [
         (20, -6, WALK_SPEED, 5),
         (20, 6, WALK_SPEED, 5)]},
    {"kind": "pedestrian", "loop": True,
     "start_s": 26, "route": [
         (21.5, 6, WALK_SPEED * 0.8, 8),
         (21.5, -6, WALK_SPEED * 0.8, 4)]},
]

# one person steps out across the top street
# at x = 0, from the curb on the car's right,
# as soon as the car is 20 m from them
SUDDEN_CROSSING = [
    {"kind": "pedestrian", "speed": 1.4,
     "trigger_m": 20, "route": [(0, 29), (0, 42)]},
]

SCENARIOS = {
    "Stop and go": STOP_AND_GO,
    "Crosswalk": CROSSWALK,
    "Sudden crossing": SUDDEN_CROSSING,
}
moving_obstacles = SCENARIOS[SCENARIO]
