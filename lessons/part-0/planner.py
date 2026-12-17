def planner(car, world_model=None):
    # Build a simple straight-line path 5 meters ahead, 10 points
    import math
    points = []
    for i in range(1, 11):
        x = car.x + i * math.cos(math.radians(car.angle))
        y = car.y + i * math.sin(math.radians(car.angle))
        speed = 3.0  # target speed in m/s
        points.append((x, y, speed))
    return points
