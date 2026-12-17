# SteerPy author, 2026.
"""Turn whatever a reader passes to drawLine() into a list of [x, y] or [x, y, speed] points."""

import math


def _number(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _point(value):
    speed = None
    if isinstance(value, dict):
        speed = value.get("speed", value.get("target_speed", value.get("v")))
        value = value["xy"] if "xy" in value else (value.get("x"), value.get("y"))
    if not isinstance(value, (list, tuple)) or len(value) < 2:
        return None

    x, y = _number(value[0]), _number(value[1])
    if x is None or y is None:
        return None
    if len(value) >= 3:
        speed = value[2]
    speed = _number(speed)
    return [x, y] if speed is None else [x, y, speed]


def normalize_line(line):
    if isinstance(line, dict):
        if all(key in line for key in ("x1", "y1", "x2", "y2")):
            line = [(line["x1"], line["y1"]), (line["x2"], line["y2"])]
        else:
            line = line.get("points", line.get("line"))
    if not isinstance(line, (list, tuple)):
        return []

    # [x1, y1, x2, y2]
    if len(line) == 4 and all(_number(value) is not None for value in line):
        line = [(line[0], line[1]), (line[2], line[3])]
    return [point for point in map(_point, line) if point is not None]
