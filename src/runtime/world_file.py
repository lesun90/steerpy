# SteerPy author, 2026.
"""Change single values in the text of world_config.py and leave the rest of the file alone."""

import ast
import json
import math

from core.movers import KINDS as MOVER_KINDS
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
    return _with_rectangles(source, "obstacles", obstacles)


def with_crosswalks(source, crosswalks):
    """crosswalks: [(x, y, length, width, heading_deg), ...], length across the road"""
    return _with_rectangles(source, "crosswalks", crosswalks)


def _with_rectangles(source, name, rows):
    if not rows:
        return _set(source, name, "[]") if _find(source, name) else source
    text = "".join("    (" + ", ".join(f"{value:g}" for value in row) + "),\n" for row in rows)
    return _set(source, name, f"[\n{text}]")


# the keys of a moving obstacle, in the order they are written; those at their usual value are left out
MOVER_KEYS = ("kind", "route", "speed", "length", "width", "start_s", "trigger_m", "loop")


def with_moving_obstacles(source, movers):
    """movers: dicts with a kind and a route of (x, y, speed) points, as config.read_world makes them.
    A point's speed is written only where it differs from the mover's own speed."""
    if not movers:
        return _set(source, "moving_obstacles", "[]") if _find(source, "moving_obstacles") else source
    rows = "".join(f"    {_mover_text(mover)},\n" for mover in movers)
    return _set(source, "moving_obstacles", f"[\n{rows}]")


def _mover_text(mover):
    length, width, speed = MOVER_KINDS[mover["kind"]]
    usual = {"speed": speed, "length": length, "width": width, "start_s": 0, "trigger_m": None, "loop": False}
    own = mover.get("speed", speed)
    parts = []
    for key in MOVER_KEYS:
        value = mover.get(key, usual.get(key))
        if key == "kind":
            text = f'"{value}"'
        elif key == "route":
            points = [[round(float(v), 2) for v in point] for point in value]
            text = "[" + ", ".join("(" + ", ".join(f"{v:g}" for v in _point(p, own)) + ")" for p in points) + "]"
        elif value == usual[key]:
            continue
        elif isinstance(value, bool):
            text = str(value)
        else:
            text = f"{float(value):g}"
        parts.append(f'"{key}": {text}')
    return "{" + ", ".join(parts) + "}"


def _point(point, own_speed):
    """The values to write for a route point: (x, y), its speed where it differs, and its wait where it waits."""
    if len(point) > 3 and point[3] > 0:
        return point[:4]
    if len(point) < 3 or point[2] == own_speed:
        return point[:2]
    return point[:3]


def with_scenario(source, name):
    """Choose one of the file's SCENARIOS."""
    return _set(source, "SCENARIO", json.dumps(name))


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
