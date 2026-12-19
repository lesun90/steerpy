# SteerPy author, 2026.
"""Read the values that world_config.py and car_config.py define."""

import math
import re
from dataclasses import dataclass, field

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
        start=_read_start(names.get("car_init"), fail),
    )


def _read_obstacles(raw, fail):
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
        fail("obstacles", "each obstacle must be (x, y, length, width, heading_deg)")
    return obstacles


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
