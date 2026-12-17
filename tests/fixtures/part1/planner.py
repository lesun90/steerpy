# planner.py

def planner(car, world_model=None):
    if world_model is None:
        return []

    path = world_model.road_data.get("path", [])
    if not path:
        return []

    closest_i = min(
        range(len(path)),
        key=lambda i: (path[i][0] - car.x) ** 2 + (path[i][1] - car.y) ** 2,
    )

    trajectory = []
    horizon = 50
    for step in range(horizon):
        idx = (closest_i + step) % len(path)
        x, y = path[idx]
        target_speed = 5.0
        trajectory.append((x, y, target_speed))

    return trajectory
