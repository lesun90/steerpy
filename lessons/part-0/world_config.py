# world_config.py

# the middle of the road:
# points (x, y), in meters
waypoints = [
    (0, 0),
    (40, 0),
    (70, 20),
    (70, 55),
    (40, 80),
    (0, 80),
    (-28, 68),
    (-40, 40),
    (-28, 12),
]
road_width = 12
loop = True    # back to the first point

# where the car starts:
# x, y, angle, wheel, speed
car_init = [0, 0, 0, 0, 0]

# things to crash into:
# (x, y, length, width, angle)
obstacles = []
