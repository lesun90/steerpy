# planner.py
import math

TARGET_SPEED = 5.0  # meters per second
POINTS = 25         # how many dots


def planner(car, world_model):
    # the middle of the road, from
    # the point nearest to the car
    path = world_model.road_data["path"]
    trajectory = []
    for x, y in path[:POINTS]:
        trajectory.append((x, y, TARGET_SPEED))

    # three points along every parked car:
    # its middle, and 0.35 of its length
    # toward each end. The zone around
    # them (SAFE_DISTANCE) reaches past
    # the ends anyway.
    car.obstacle_points = []
    for obstacle in world_model.obstacles:
        angle = math.radians(obstacle["heading_deg"])
        for part in [-0.35, 0, 0.35]:
            along = part * obstacle["length"]
            car.obstacle_points.append((
                obstacle["x"] + along * math.cos(angle),
                obstacle["y"] + along * math.sin(angle)))
    return trajectory
