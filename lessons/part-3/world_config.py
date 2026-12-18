# world_config.py

# the middle of the road:
# points (x, y), in meters.
# The car starts at the first one.
waypoints = [
    (20, 35),
    (-10, 35),
    (-20, 25),
    (-20, 10),
    (-10, 0),
    (0, 0),
    (10, 0),
    (20, 0),
    (30, 10),
    (30, 25),
]
road_width = 8
loop = True    # back to the first point

# things to crash into:
# (x, y, length, width, angle).
# The road bends gently through the
# waypoints, so between (20, 35) and
# (-10, 35) its middle is at y = 36:
# the first obstacle stands right on
# it, with room on both sides.
# The other two stand on the bottom
# straight, 16 m apart. Each leans to
# one side of the planner path, so the
# car only fits past on the other
# side: right of the second, left of
# the third.
obstacles = [
    (4, 36, 4.5, 2, 0),
    (-2, 1, 4.5, 2, 0),
    (14, -1.8, 4.5, 2, 0),
]
