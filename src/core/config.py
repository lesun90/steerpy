# SteerPy author, 2026.
"""Read the values that world_config.py and car_config.py define."""

import math
import re
from dataclasses import dataclass, field

from .movers import KINDS as MOVER_KINDS
from .reader_code import ReaderError
from .terrain import KINDS, SMOOTH

WORLD_FILE = "world_config.py"
CAR_FILE = "car_config.py"

DEFAULT_ROAD_WIDTH = 9.0
DEFAULT_SAMPLE_DISTANCE = 1.0
# how obstacles look; only the picture changes, every one is still a rectangle to crash into
OBSTACLE_TYPES = ("crates", "concrete", "plastic", "hay", "tires", "drums", "striped")
DEFAULT_OBSTACLE_TYPE = "crates"

LIMITS = {
    "width": 2.0,
    "length": 4.5,
    "wheelbase": 2.8,
    "min_speed": -2.0,
    "max_speed": 10.0,
    "min_accel": 0.0,
    "max_accel": 12.0,
    "min_steering_angle_deg": -40.0,
    "max_steering_angle_deg": 40.0,
    "min_steering_speed_deg_s": -200.0,
    "max_steering_speed_deg_s": 200.0,
}
# older names that saved car_config.py files may still use
LIMIT_ALIASES = {
    "min_speed": "speed_min",
    "max_speed": "speed_max",
    "min_accel": "accel_min",
    "max_accel": "accel_max",
    "min_steering_angle_deg": "steering_angle_min_deg",
    "max_steering_angle_deg": "steering_angle_max_deg",
    "min_steering_speed_deg_s": "steering_speed_min_deg_s",
    "max_steering_speed_deg_s": "steering_speed_max_deg_s",
}


@dataclass
class WorldConfig:
    waypoints: list
    road_width: float = DEFAULT_ROAD_WIDTH
    sample_distance: float = DEFAULT_SAMPLE_DISTANCE
    loop: bool = True
    terrain: str = SMOOTH
    obstacles: list = field(default_factory=list)
    obstacle_type: str = DEFAULT_OBSTACLE_TYPE
    # painted on the road: rectangles like obstacles, which nothing crashes into
    crosswalks: list = field(default_factory=list)
    # roads that cross or meet the road, for looks: lines of (x, y) points, as wide as the road
    side_roads: list = field(default_factory=list)
    moving_obstacles: list = field(default_factory=list)
    start: dict = field(default_factory=dict)


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _line_of(source, name):
    match = re.search(rf"^{name}\s*=", source, re.M)
    return source.count("\n", 0, match.start()) + 1 if match else None


def read_world(names, source, current=None):
    """Build a WorldConfig from the names a world file defined.

    A file without `waypoints` keeps the `current` road, so a snippet that only sets
    `obstacles` (as in Part 0) adds them to the road already there.
    """
    def fail(name, message):
        raise ReaderError(WORLD_FILE, _line_of(source, name), message)

    def positive(name, default):
        if name not in names:
            return default
        number = _finite(names[name])
        if number is None or number <= 0:
            fail(name, f"{name} must be a number above 0")
        return number

    if "waypoints" in names:
        try:
            waypoints = [(_finite(p[0]), _finite(p[1])) for p in names["waypoints"]]
        except (TypeError, IndexError, KeyError):
            fail("waypoints", "waypoints must be a list of (x, y) points")
        if any(x is None or y is None for x, y in waypoints):
            fail("waypoints", "every waypoint needs two numbers: (x, y)")
        if len(set(waypoints)) < 2:
            fail("waypoints", "waypoints needs at least 2 different points")
        base = WorldConfig(waypoints)
    elif current is not None:
        base = current
    else:
        fail("waypoints", "waypoints is not defined. Add waypoints = [(x, y), ...]")

    terrain = names.get("terrain", base.terrain)
    if terrain not in KINDS:
        fail("terrain", f'terrain must be "smooth" or "bumpy", not {terrain!r}')

    obstacle_type = names.get("obstacle_type", base.obstacle_type)
    if obstacle_type not in OBSTACLE_TYPES:
        choices = ", ".join(f'"{name}"' for name in OBSTACLE_TYPES)
        fail("obstacle_type", f"obstacle_type must be one of {choices}, not {obstacle_type!r}")

    return WorldConfig(
        waypoints=list(base.waypoints),
        road_width=positive("road_width", base.road_width),
        sample_distance=positive("sample_distance", base.sample_distance),
        loop=bool(names.get("loop", base.loop)),
        terrain=terrain,
        obstacles=_read_obstacles(names.get("obstacles"), fail),
        obstacle_type=obstacle_type,
        crosswalks=_read_obstacles(names.get("crosswalks"), fail, "crosswalks", "crosswalk"),
        side_roads=_read_side_roads(names.get("side_roads"), lambda message: fail("side_roads", message)),
        moving_obstacles=_read_movers(names.get("moving_obstacles"), lambda message: fail("moving_obstacles", message)),
        start=_read_start(names.get("car_init"), fail),
    )


def _read_obstacles(raw, fail, name="obstacles", one="obstacle"):
    """Rectangles: obstacles, or crosswalks, which have the same shape."""
    keys = ("x", "y", "length", "width", "heading_deg")
    obstacles = []
    try:
        for item in raw or []:
            values = [item.get(k, 0.0) for k in keys] if isinstance(item, dict) else list(item)
            numbers = [_finite(v) for v in values[:5]]
            if len(numbers) < 4 or None in numbers:
                raise ValueError
            obstacles.append(dict(zip(keys, numbers + [0.0])))
    except (TypeError, ValueError):
        fail(name, f"each {one} must be (x, y, length, width, heading_deg)")
    return obstacles


def _read_side_roads(raw, fail):
    """side_roads: a list of lines, each a list of at least 2 (x, y) points."""
    roads = []
    try:
        for line in raw or []:
            points = [(_finite(p[0]), _finite(p[1])) for p in line]
            if len(set(points)) < 2 or any(None in point for point in points):
                raise ValueError
            roads.append(points)
    except (TypeError, ValueError, IndexError, KeyError):
        fail("each side road must be a list of at least 2 different (x, y) points")
    return roads


def _read_movers(raw, fail):
    """moving_obstacles: a list of dicts, each with a kind and a route, as the README says."""
    movers = []
    if not isinstance(raw, (list, tuple)) and raw is not None:
        fail("moving_obstacles must be a list of dicts")
    for n, item in enumerate(raw or [], 1):
        if not isinstance(item, dict):
            fail(f"moving obstacle {n} must be a dict, such as {{\"kind\": \"car\", \"route\": [(0, 0), (50, 0)]}}")
        kind = item.get("kind")
        if kind not in MOVER_KINDS:
            choices = ", ".join(f'"{name}"' for name in MOVER_KINDS)
            fail(f"moving obstacle {n}: kind must be one of {choices}, not {kind!r}")
        length, width, speed = MOVER_KINDS[kind]

        def number(name, default, low=0.0, n=n):
            # None only where it is the usual value, as for trigger_m
            value = item.get(name, default)
            if value is None and default is None:
                return None
            result = _finite(value)
            if result is None or result < low:
                fail(f"moving obstacle {n}: {name} must be a number of at least {low:g}")
            return result

        speed = number("speed", speed)
        route = []
        try:
            for point in item.get("route") or []:
                values = [_finite(v) for v in list(point)[:4]]
                if len(values) < 2 or None in values:
                    raise ValueError
                # (x, y, speed), and the seconds it waits there, only where it waits
                values += [speed] if len(values) == 2 else []
                route.append(tuple(values) if len(values) == 4 and values[3] > 0 else tuple(values[:3]))
                if len(values) == 4 and values[3] < 0:
                    fail(f"moving obstacle {n}: a wait in route must not be below 0")
        except (TypeError, ValueError):
            fail(f"moving obstacle {n}: route must be a list of (x, y), (x, y, speed) or (x, y, speed, wait_s) points")
        loop = bool(item.get("loop", False))
        if len({point[:2] for point in route}) < 2:
            fail(f"moving obstacle {n}: route needs at least 2 different points")
        if any(point[2] < 0 for point in route):
            fail(f"moving obstacle {n}: a speed in route must not be below 0")
        movers.append({
            "kind": kind,
            "route": route,
            "speed": speed,
            "length": max(0.2, number("length", length)),
            "width": max(0.2, number("width", width)),
            "start_s": number("start_s", 0.0),
            "trigger_m": number("trigger_m", None),
            "loop": loop,
        })
    return movers


def _read_start(raw, fail):
    """car_init is [x, y, heading_deg, steering_deg, speed_mps], or a dict with those names."""
    if raw is None:
        return {}
    names = {
        "x": ("x",),
        "y": ("y",),
        "heading_deg": ("heading_deg", "heading", "angle_deg", "angle"),
        "steering_deg": ("steering_deg", "steering", "steer_angle_deg", "steer_angle"),
        "speed": ("speed_mps", "speed"),
    }
    if isinstance(raw, dict):
        found = {key: next((raw[n] for n in options if n in raw), None) for key, options in names.items()}
    elif isinstance(raw, (list, tuple)):
        found = dict(zip(names, raw))
    else:
        found = {}

    start = {key: _finite(value) for key, value in found.items() if value is not None}
    if not start or None in start.values():
        fail("car_init", "car_init must be [x, y, heading_deg, steering_deg, speed_mps]")
    return start


def read_car_limits(raw, current=None):
    """Car limits from a car_config dict: unknown or bad values keep the current ones."""
    limits = dict(current or LIMITS)
    for name in LIMITS:
        value = _finite(raw.get(name, raw.get(LIMIT_ALIASES.get(name))))
        if value is not None:
            limits[name] = value

    for kind in ("speed", "accel", "steering_angle_deg", "steering_speed_deg_s"):
        low, high = f"min_{kind}", f"max_{kind}"
        if limits[low] > limits[high]:
            limits[low], limits[high] = limits[high], limits[low]

    limits["width"] = max(0.5, limits["width"])
    limits["length"] = max(0.5, limits["length"])
    limits["wheelbase"] = max(1.2, min(max(1.2, limits["length"] - 0.4), limits["wheelbase"]))
    limits["min_accel"] = max(0.0, limits["min_accel"])
    limits["max_accel"] = max(limits["min_accel"], limits["max_accel"])
    if limits["max_steering_speed_deg_s"] <= 0:
        limits["max_steering_speed_deg_s"] = 1.0
    if limits["min_steering_speed_deg_s"] >= 0:
        limits["min_steering_speed_deg_s"] = -1.0
    return limits
