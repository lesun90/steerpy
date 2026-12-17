# world_config.py

waypoints = [
    # Bottom side (heading east) - loop seam is here, mid-straight
    (0, -50),
    (20, -50),
    (40, -50),
    # Bottom-right corner
    (46, -47),
    (50, -40),
    # Right side (heading north)
    (50, -20),
    (50, 0),
    (50, 20),
    (50, 40),
    # Top-right corner
    (46, 47),
    (40, 50),
    # Top side (heading west)
    (20, 50),
    (0, 50),
    (-20, 50),
    (-40, 50),
    # Top-left corner
    (-46, 47),
    (-50, 40),
    # Left side (heading south)
    (-50, 20),
    (-50, 0),
    (-50, -20),
    (-50, -40),
    # Bottom-left corner
    (-46, -47),
    (-40, -50),
    # Bottom side (heading east) - back to mid-straight
    (-20, -50),
]
road_width = 8.0
sample_distance = 1.0
loop = True

obstacles = []

# x, y, heading_deg, steering_deg, speed_mps
car_init = [0.0, -50.0, 0.0, 0.0, 0.0]
