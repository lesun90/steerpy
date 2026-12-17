# SteerPy author, 2026.
"""Make a random loop track with obstacles, as the text of a world_config.py file."""

import math
import random


def _as_num(v, default):
    try:
        n = float(v)
        if math.isfinite(n):
            return n
    except (TypeError, ValueError):
        pass
    return float(default)


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _range(settings, name, default_low, default_high, low, high):
    """Read "<name>Min" and "<name>Max", clamped and in order."""
    a = _clamp(_as_num(settings.get(name + "Min"), default_low), low, high)
    b = _clamp(_as_num(settings.get(name + "Max"), default_high), low, high)
    return min(a, b), max(a, b)


def _catmull_rom_chain(pts, closed, segs_per_span=12):
    n = len(pts)
    if n < 2:
        return list(pts)

    def get_p(i):
        if closed:
            return pts[i % n]
        return pts[max(0, min(n - 1, i))]

    spans = n if closed else n - 1
    out = []
    for s in range(spans):
        p0 = get_p(s - 1)
        p1 = get_p(s)
        p2 = get_p(s + 1)
        p3 = get_p(s + 2)
        for k in range(segs_per_span):
            t = k / segs_per_span
            t2 = t * t
            t3 = t2 * t
            x = 0.5 * (
                (2 * p1[0])
                + (-p0[0] + p2[0]) * t
                + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2
                + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3
            )
            y = 0.5 * (
                (2 * p1[1])
                + (-p0[1] + p2[1]) * t
                + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2
                + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3
            )
            out.append((x, y))
    if not closed:
        out.append(pts[-1])
    return out


def random_world(settings, rng=None):
    """Waypoints, obstacles and road size. `rng` makes it repeatable in tests."""
    rng = rng or random.Random()   # its own generator: a restart seeds the shared one
    counts = _range(settings, "obs", 4, 10, 0, 60)
    sizes = _range(settings, "obsSize", 3.0, 6.0, 1.0, 20.0)
    lengths = _range(settings, "roadLen", 70.0, 140.0, 20.0, 400.0)
    widths = _range(settings, "roadWidth", 7.0, 12.0, 4.0, 30.0)

    road_length = rng.uniform(*lengths)
    road_width = rng.uniform(*widths)
    sample_distance = 1.0

    half_x = max(12.0, road_length * rng.uniform(0.30, 0.42))
    half_y = max(8.0, road_length * rng.uniform(0.18, 0.30))
    jitter_x = max(1.0, road_length * 0.05)
    jitter_y = max(0.8, road_length * 0.04)

    waypoints = [
        (-half_x + rng.uniform(-jitter_x, jitter_x), -half_y + rng.uniform(-jitter_y, jitter_y)),
        (-(half_x * 0.35) + rng.uniform(-jitter_x, jitter_x), -half_y + rng.uniform(-jitter_y, jitter_y)),
        (half_x + rng.uniform(-jitter_x, jitter_x), -(half_y * 0.35) + rng.uniform(-jitter_y, jitter_y)),
        (half_x + rng.uniform(-jitter_x, jitter_x), half_y + rng.uniform(-jitter_y, jitter_y)),
        (half_x * 0.2 + rng.uniform(-jitter_x, jitter_x), half_y + rng.uniform(-jitter_y, jitter_y)),
        (-half_x + rng.uniform(-jitter_x, jitter_x), half_y * 0.25 + rng.uniform(-jitter_y, jitter_y)),
    ]

    closed = True
    path = _catmull_rom_chain(waypoints, closed, 12)
    target_count = rng.randint(round(counts[0]), round(counts[1]))
    obstacles = []

    if len(path) >= 10 and target_count > 0:
        n = len(path)
        lane_half = road_width * 0.5
        start_idx = rng.randrange(n)
        step = max(1.0, n / float(target_count))

        # Stratified placement: one obstacle per longitudinal slot with small jitter.
        # This keeps distribution visually uniform while preserving randomness.
        slot_indices = [int((start_idx + i * step) % n) for i in range(target_count)]

        for i, slot_idx in enumerate(slot_indices):
            placed = False
            for _try in range(36):
                spread = step * min(0.45, 0.15 + 0.08 * _try)
                idx = int((slot_idx + rng.uniform(-spread, spread)) % n)

                a = path[(idx - 1 + n) % n]
                b = path[(idx + 1) % n]
                base = path[idx]
                h_rad = math.atan2(b[1] - a[1], b[0] - a[0])
                nx = -math.sin(h_rad)
                ny = math.cos(h_rad)

                side = -1.0 if (i % 2 == 0) else 1.0
                if rng.random() < 0.25:
                    side *= -1.0
                lateral_mag = rng.uniform(road_width * 0.10, road_width * 0.30)
                lateral_jitter = rng.uniform(-road_width * 0.03, road_width * 0.03)
                lateral = _clamp(side * lateral_mag + lateral_jitter, -lane_half * 0.85, lane_half * 0.85)

                x = base[0] + nx * lateral
                y = base[1] + ny * lateral
                obs_size = rng.uniform(*sizes)
                length = rng.uniform(max(1.8, obs_size * 0.8), max(2.2, obs_size * 1.4))
                width = rng.uniform(max(1.0, obs_size * 0.4), max(1.3, obs_size * 0.85))
                heading = h_rad * 180.0 / math.pi + rng.uniform(-35.0, 35.0)

                if math.hypot(x - waypoints[0][0], y - waypoints[0][1]) < 9.0:
                    continue

                min_sep = max(2.0, length * 0.7)
                too_close = False
                for o in obstacles:
                    if math.hypot(x - o[0], y - o[1]) < (min_sep + o[2] * 0.5):
                        too_close = True
                        break
                if too_close:
                    continue

                obstacles.append((x, y, length, width, heading))
                placed = True
                break
            if not placed:
                continue

    return {
        "waypoints": waypoints,
        "obstacles": obstacles,
        "road_width": road_width,
        "loop": closed,
        "sample_distance": sample_distance,
        "road_length": road_length,
    }


def random_world_source(settings, rng=None):
    """Return (world_config.py text, one-line summary)."""
    world = random_world(settings, rng)

    def row(values, digits):
        return "    (" + ", ".join(f"{round(v, d):g}" for v, d in zip(values, digits)) + "),"

    waypoints = "\n".join(row(p, (2, 2)) for p in world["waypoints"])
    obstacles = "\n".join(row(o, (2, 2, 2, 2, 1)) for o in world["obstacles"])
    source = f"""# World units are meters.
# Auto-generated random world.
waypoints = [
{waypoints}
]
road_width = {round(world["road_width"], 2):g}
sample_distance = {world["sample_distance"]:g}
loop = {world["loop"]}

# obstacles: (cx, cy, length, width, heading_deg)
obstacles = [
{obstacles or "    # (x, y, length, width, heading_deg)"}
]
"""
    summary = (
        f"length {world['road_length']:.1f} m, width {world['road_width']:.1f} m, "
        f"{len(world['obstacles'])} obstacles"
    )
    return source, summary
