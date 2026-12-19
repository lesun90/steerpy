# world_config.py

# the middle of the road:
# points (x, y), in meters.
# The car starts at the first one.
# Part 4a's road.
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

# things that move: each one a kind
# ("car" or "pedestrian") and a route
# of points (x, y, speed) it follows,
# speed in m/s. SCENE picks one of the
# two scenes below
SCENE = "FOLLOW"

# a car ahead, around and around the
# road, 30 m ahead at the start. It
# slows down and speeds up: its speed
# at each waypoint, from (30, 35) on
LEAD_SPEEDS = [4, 4, 3, 2, 2, 3, 3, 3,
               4, 4, 4, 3, 1.5, 1.5,
               3, 4, 4, 3, 3, 4, 4, 4]
FOLLOW = [
    {"kind": "car", "loop": True,
     "route": [(x, y, speed) for (x, y), speed
               in zip(waypoints[3:] + waypoints[:3],
                      LEAD_SPEEDS)]},
]

# three pedestrians crossing the road
# at x = 0, from the car's right, one
# after another, at about 1 m/s. They
# set off when the car comes within
# CROSSING_TRIGGER meters of them
CROSSING_TRIGGER = 20
CROSSING = [
    {"kind": "pedestrian", "speed": 1.0,
     "route": [(0, 41), (0, 29)],
     "trigger_m": CROSSING_TRIGGER},
    {"kind": "pedestrian", "speed": 0.9,
     "route": [(1.2, 42), (1.2, 29)],
     "trigger_m": CROSSING_TRIGGER,
     "start_s": 1.5},
    {"kind": "pedestrian", "speed": 1.1,
     "route": [(-1, 43.5), (-1, 29)],
     "trigger_m": CROSSING_TRIGGER,
     "start_s": 3},
]

if SCENE == "FOLLOW":
    moving_obstacles = FOLLOW
else:
    moving_obstacles = CROSSING
