# planner.py

TARGET_SPEED = 5.0  # meters per second
POINTS = 15         # how many points


def planner(car, world_model):
    # the middle of the road, from
    # the point nearest to the car
    path = world_model.road_data["path"]

    trajectory = []
    for x, y in path[:POINTS]:
        trajectory.append((x, y, TARGET_SPEED))
    return trajectory
