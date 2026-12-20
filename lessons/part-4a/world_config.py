# world_config.py

# the middle of the road:
# points (x, y), in meters.
# The car starts at the first one. A point
# every 10 m keeps the two long straights
# straight. The road is 12 m wide
# (Part 3's: 8 m), so that two lanes fit by
# the divider.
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
road_width = 12  # meters
loop = True    # back to the first point

# things to crash into:
# (x, y, length, width, angle).
# The car drives toward -x on the top
# straight, so its left is -y.
# The divider: five obstacles end to end
# along the road, at y = 34, 1 m left of the
# middle. The lane on its right looks wider.
# At its end, one obstacle turned across that
# lane:
# the dead end.
obstacles = [
    (35, 34, 4.5, 2, 0),
    (30.5, 34, 4.5, 2, 0),
    (26, 34, 4.5, 2, 0),
    (21.5, 34, 4.5, 2, 0),
    (17, 34, 4.5, 2, 0),
    (13.75, 38, 4.5, 2, 90),
]
