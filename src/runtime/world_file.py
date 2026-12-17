# SteerPy author, 2026.
"""Change single values in the text of world_config.py and leave the rest of the file alone."""

import ast
import math

from core.reader_code import explain
from core.world_model import WorldModel

TURN_SPAN = 2    # path points on each side when measuring how tight a turn is


def with_path(source, waypoints, closed=True):
    """New waypoints, with the car at the first one and facing along the path."""
    waypoints = [(round(float(x), 2), round(float(y), 2)) for x, y in waypoints]
    rows = "".join(f"    ({x:g}, {y:g}),\n" for x, y in waypoints)
    source = _set(source, "waypoints", f"[\n{rows}]")
    if _find(source, "car_init"):
        (x0, y0), (x1, y1) = path_through(waypoints, closed)[:2]
        heading = math.degrees(math.atan2(y1 - y0, x1 - x0))
        source = _set(source, "car_init", f"[{x0:g}, {y0:g}, {heading:.1f}, 0.0, 0.0]")
    return source


def with_obstacles(source, obstacles):
    """obstacles: [(x, y, length, width, heading_deg), ...]"""
    if not obstacles:
        return _set(source, "obstacles", "[]") if _find(source, "obstacles") else source
    rows = "".join("    (" + ", ".join(f"{value:g}" for value in row) + "),\n" for row in obstacles)
    return _set(source, "obstacles", f"[\n{rows}]")


def with_terrain(source, kind):
    """Smooth is the normal ground, so for that the terrain line is removed."""
    found = _find(source, "terrain")
    if kind != "smooth":
        return _set(source, "terrain", f'"{kind}"', before=("road_width", "waypoints"))
    if found:
        lines = _lines(source)
        del lines[found.lineno - 1:found.end_lineno]
        source = b"".join(lines).decode()
    return source


def path_through(waypoints, closed=True, spacing=1.0):
    world = WorldModel()
    world.set_scenario({"waypoints": waypoints, "sample_distance": spacing}, [], closed)
    return world.road_data["path"]


def tightest_turn(path, closed=True):
    """Radius of the tightest turn, in meters. None when the path is straight."""
    n = len(path)
    inner = range(n) if closed else range(TURN_SPAN, n - TURN_SPAN)
    radii = [_radius(path[i - TURN_SPAN], path[i], path[(i + TURN_SPAN) % n]) for i in inner]
    radius = min(radii, default=math.inf)
    return None if radius == math.inf else radius


def car_turn(limits):
    """Radius of the tightest circle the car can follow, in meters."""
    steer = min(abs(limits["min_steering_angle_deg"]), abs(limits["max_steering_angle_deg"]))
    return limits["wheelbase"] / math.tan(math.radians(max(1.0, steer)))


def _radius(a, b, c):
    """Radius of the circle through three points."""
    area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
    if area2 < 1e-6:
        return math.inf
    return math.dist(a, b) * math.dist(b, c) * math.dist(a, c) / (2.0 * area2)


def _lines(source):
    return source.encode().splitlines(keepends=True)    # ast counts columns in bytes


def _find(source, name):
    """The last top-level `name = ...`, which is the one that counts."""
    try:
        body = ast.parse(source, "world_config.py").body
    except SyntaxError as error:
        raise explain(error, {"world_config.py": {}}) from error
    found = None
    for statement in body:
        if isinstance(statement, ast.Assign):
            targets = statement.targets
        elif isinstance(statement, (ast.AnnAssign, ast.AugAssign)):
            targets = [statement.target]
        else:
            continue
        if [getattr(target, "id", None) for target in targets] == [name]:
            # after `name += ...` only a new line at the end can set the value
            found = None if isinstance(statement, ast.AugAssign) or not statement.value else statement
    return found


def _set(source, name, value, before=()):
    """Replace the value of `name`, or add a line for it: before one of these names, else at the end."""
    lines = _lines(source)
    found = _find(source, name)
    if found:
        old = found.value
        first, last = old.lineno - 1, old.end_lineno - 1
        # a value in parentheses keeps them: ast leaves them out of its position
        lines[first:last + 1] = [
            lines[first][:old.col_offset] + value.encode() + lines[last][old.end_col_offset:]
        ]
        return b"".join(lines).decode()

    line = f"{name} = {value}\n"
    for other in before:
        place = _find(source, other)
        if place:
            lines.insert(place.lineno - 1, line.encode())
            return b"".join(lines).decode()
    return source + ("" if source.endswith("\n") else "\n") + line
