# world_config.py

waypoints = [
    # Bottom curve (smooth, wide arc)
    (-50, -30), (-30, -45), (0, -50), (30, -45), (50, -30),
    # First turn - sharp up and left
    (62, -20), (68, -5), (65, 10),
    # Second turn - sharp down and right
    (55, 22), (40, 18), (28, 5),
    # Third turn - sharp up and left
    (18, 20), (12, 38), (0, 42),
    # Fourth turn - sharp down and right
    (-12, 35), (-22, 20), (-32, 5),
    # Back to bottom curve
    (-42, -10), (-48, -22),
]
road_width = 8.0
sample_distance = 1.0
loop = True
obstacles = []

# Start on the bottom curve
# x, y, heading_deg, steering_deg, speed_mps
car_init = [-30.0, -45.0, -21.0, 0.0, 0.0]
