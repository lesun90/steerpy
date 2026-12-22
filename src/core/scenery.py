# SteerPy author, 2026.
"""Rocks, cacti and hills in the desert around the road. Always the same for the same world.

The car cannot drive through them, but the reader's code is not told about them: they all stand off the road.
Inside a road that is a loop there are none, so that a car that leaves it there has room to drive.
"""

import math
from functools import cached_property

from .geometry import rectangle

AREA_M2 = 28000.0        # on ground of this size, PER_AREA rocks and as many cacti are tried
PER_AREA = 110
MAX_ROCKS, MAX_CACTI = 600, 200
BORDER_M = 5.0           # none this close to the edge of the ground
BIG_ROCK = 0.6
ROCK_REACH = 0.95        # of its size: a rock is a lump, and this circle is about its outline
CACTUS_BOX = (0.04, 1.5, 0.4)      # of its size: middle, length and width of the trunk with its arms
CLEAR_M = 1.0            # between the road's edge and the nearest of them, at least

HILLS = 26
HILL_FOOT = 1.2          # of its radius: how far the foot of a hill reaches
FOOT_POINTS = 16
CELL_M = 10.0


def make_random(seed):
    """The same sequence every time, so the desert does not change between visits."""
    while True:
        seed = seed * 16807 % 2147483647
        yield seed / 2147483647


class Scenery:
    """rocks: (x, y, size, angle). cacti: the same. hills: dicts, with the outline as (angle, share of radius).
    Made when first asked for: a car that stays on the road never needs them."""

    def __init__(self, road, terrain):
        self.road = road
        self.terrain = terrain

    @cached_property
    def rocks(self):
        return self._scattered[0]

    @cached_property
    def cacti(self):
        return self._scattered[1]

    def near(self, x, y, reach):
        """What the car could touch when it is within `reach` meters of (x, y), as collision.resolve() takes it."""
        found = {}
        for cell in _cells(x, y, reach):
            for solid in self._solids.get(cell, ()):
                found[solid] = True
        return list(found)

    def drawn(self):
        """What the page needs to draw them."""
        return {"rocks": self.rocks, "cacti": self.cacti, "hills": self.hills}

    @cached_property
    def _solids(self):
        """Circles (x, y, radius) and rectangles, by the squares of CELL_M that they reach."""
        solids = [((x, y, size * ROCK_REACH), size) for x, y, size, _ in self.rocks]
        middle, length, width = CACTUS_BOX
        for x, y, size, angle in self.cacti:
            box = rectangle(x + math.cos(angle) * middle * size, y + math.sin(angle) * middle * size,
                            math.degrees(angle), length * size, width * size)
            solids.append((box, length * size))
        solids += [((hill["x"], hill["y"], hill["foot"]), hill["foot"]) for hill in self.hills]
        cells = {}
        for solid, reach in solids:
            for cell in _cells(solid[0], solid[1], reach):
                cells.setdefault(cell, []).append(solid)
        return cells

    @cached_property
    def _scattered(self):
        x0, y0, width, height = self.terrain.area()
        random = make_random(7)
        road, side_points = self.road, self.terrain.side_road_points(1.0)

        def anywhere():
            return (x0 + BORDER_M + next(random) * (width - 2 * BORDER_M),
                    y0 + BORDER_M + next(random) * (height - 2 * BORDER_M))

        def clear(x, y, distance):
            limit = distance + road.width / 2.0
            rough, error = self.terrain.rough_distance(x, y)
            if rough < limit - error or (road.closed and _inside(road.path, x, y)):
                return False
            return rough > limit + error or (
                road.closest_point(x, y)[0] > limit
                and all(math.hypot(px - x, py - y) > limit for px, py in side_points)
            )

        share = width * height / AREA_M2          # so that a larger world is not emptier
        rocks, cacti = [], []
        for _ in range(math.ceil(min(MAX_ROCKS, PER_AREA * share))):
            (x, y), size, angle = anywhere(), 0.3 + next(random) ** 2.4 * 2.1, next(random) * 6
            if clear(x, y, size + (6.0 if size > BIG_ROCK else CLEAR_M)):
                rocks.append((x, y, size, angle))
        for _ in range(math.ceil(min(MAX_CACTI, PER_AREA * share))):
            (x, y), size, angle = anywhere(), 0.7 + next(random) * 0.8, next(random) * 6
            if clear(x, y, 4.0):
                cacti.append((x, y, size, angle))
        return rocks, cacti

    @cached_property
    def hills(self):
        """Banded hills in a ring around the ground."""
        x0, y0, width, height = self.terrain.area()
        nearest = math.hypot(width, height) / 2.0 + 45.0
        random = make_random(11)
        hills = []
        for i in range(HILLS):
            angle = i / HILLS * math.pi * 2 + next(random) * 0.16
            distance = nearest + next(random) * 190
            radius, tall = 14 + next(random) * 26, 12 + next(random) * 30
            sides = 8 + math.floor(next(random) * 4)
            outline = [(k / sides * math.pi * 2, 0.72 + next(random) * 0.42) for k in range(sides)]
            x = x0 + width / 2.0 + math.cos(angle) * distance
            y = y0 + height / 2.0 + math.sin(angle) * distance
            foot = radius * HILL_FOOT
            around = [k / FOOT_POINTS * math.pi * 2 for k in range(FOOT_POINTS)]
            hills.append({
                "x": x, "y": y, "radius": radius, "height": tall, "foot": foot,
                # it stands on the lowest ground around it, so that no part of its foot hangs in the air
                "z": min(self.terrain.height(x + math.cos(a) * foot, y + math.sin(a) * foot) for a in around),
                "outline": outline, "layers": 3 + math.floor(next(random) * 3),
            })
        return hills


def _inside(polygon, x, y):
    inside = False
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        if (ay > y) != (by > y) and x < ax + (bx - ax) * (y - ay) / (by - ay):
            inside = not inside
    return inside


def _cells(x, y, reach):
    columns = range(math.floor((x - reach) / CELL_M), math.floor((x + reach) / CELL_M) + 1)
    rows = range(math.floor((y - reach) / CELL_M), math.floor((y + reach) / CELL_M) + 1)
    return [(i, j) for i in columns for j in rows]
