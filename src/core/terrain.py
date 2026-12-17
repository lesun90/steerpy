# SteerPy author, 2026.
"""Ground height. Always the same for the same world: there is no random state here."""

import math

SMOOTH = "smooth"
ROCKY = "rocky"
KINDS = (SMOOTH, ROCKY)

STONE_CELL_M = 2.4
DUNE_START_M = 3.0   # beyond the road edge, so the road itself stays level
DUNE_FULL_M = 30.0
MARGIN_M = 40.0
MAX_CELLS = 220


def _hash01(i, j, k):
    """A repeatable pseudo-random number in [0, 1) for a grid cell."""
    n = (i * 374761393) ^ (j * 668265263) ^ (k * 2147483647)
    n &= 0xFFFFFFFF
    n = ((n ^ (n >> 13)) * 1274126177) & 0xFFFFFFFF
    return (n ^ (n >> 16)) / 4294967296.0


def _smoothstep(low, high, value):
    t = max(0.0, min(1.0, (value - low) / (high - low)))
    return t * t * (3.0 - 2.0 * t)


class Terrain:
    """Dunes away from the road. On rocky ground, also bumps and stones everywhere."""

    def __init__(self, road, kind=SMOOTH):
        self.road = road
        self.kind = kind
        self.flat_half_width = road.width / 2.0 + DUNE_START_M
        self._stones = {}
        self._field = None

    @property
    def rocky(self):
        return self.kind == ROCKY

    def height(self, x, y, on_road=False):
        """Ground height in meters. Pass on_road=True when the point is known to be near the road."""
        z = 0.0 if on_road else self._dunes(x, y, self._distance_to_path(x, y))
        return z + self._bumps(x, y) if self.rocky else z

    def stones_near(self, x, y):
        """Stones that can affect this point, as (x, y, height, radius)."""
        a, b = math.floor(x / STONE_CELL_M), math.floor(y / STONE_CELL_M)
        return [
            stone
            for i in (a - 1, a, a + 1)
            for j in (b - 1, b, b + 1)
            if (stone := self._stone(i, j)) is not None
        ]

    def grid(self, spacing=1.0):
        """Heights on a regular grid, row by row from the lowest y, for drawing."""
        x0, y0, x1, y1 = self._bounds()
        columns = int((x1 - x0) / spacing) + 1
        rows = int((y1 - y0) / spacing) + 1
        heights = [
            self.height(x0 + i * spacing, y0 + j * spacing)
            for j in range(rows)
            for i in range(columns)
        ]
        return {
            "x0": x0, "y0": y0, "spacing": spacing,
            "columns": columns, "rows": rows, "heights": heights,
        }

    def _dunes(self, x, y, distance):
        fade = _smoothstep(self.flat_half_width, self.road.width / 2.0 + DUNE_FULL_M, distance)
        if fade == 0.0:
            return 0.0
        return fade * (
            1.5 * math.sin(x * 0.055 + 1.0) * math.cos(y * 0.05)
            + 0.7 * math.sin(x * 0.11 + y * 0.09)
            + 0.5
        )

    def _bumps(self, x, y):
        z = 0.13 * math.sin(x * 0.62 + y * 0.2) * math.cos(y * 0.55 - 0.3)
        z += 0.07 * math.sin(x * 1.3 - y * 0.9)
        for sx, sy, height, radius in self.stones_near(x, y):
            e = ((x - sx) ** 2 + (y - sy) ** 2) / (radius * radius)
            if e < 3.0:
                z += height * math.exp(-2.0 * e)
        return z

    def _stone(self, i, j):
        key = (i, j)
        if key not in self._stones:
            self._stones[key] = None if _hash01(i, j, 1) > 0.62 else (
                (i + 0.15 + 0.7 * _hash01(i, j, 2)) * STONE_CELL_M,
                (j + 0.15 + 0.7 * _hash01(i, j, 3)) * STONE_CELL_M,
                0.07 + 0.15 * _hash01(i, j, 4) ** 1.4,
                0.42 + 0.4 * _hash01(i, j, 5),
            )
        return self._stones[key]

    def _bounds(self):
        xs = [p[0] for p in self.road.path]
        ys = [p[1] for p in self.road.path]
        return min(xs) - MARGIN_M, min(ys) - MARGIN_M, max(xs) + MARGIN_M, max(ys) + MARGIN_M

    def _distance_to_path(self, x, y):
        if self._field is None:
            self._field = self._build_field()
        x0, y0, cell, columns, rows, values = self._field
        u = max(0.0, min(columns - 1.001, (x - x0) / cell))
        v = max(0.0, min(rows - 1.001, (y - y0) / cell))
        i, j = int(u), int(v)
        a, b = u - i, v - j
        k = j * columns + i
        return (
            (values[k] * (1 - a) + values[k + 1] * a) * (1 - b)
            + (values[k + columns] * (1 - a) + values[k + columns + 1] * a) * b
        )

    def _build_field(self):
        """Distance to the path on a coarse grid.

        Each cell learns its nearest path point from its neighbours in two sweeps. Checking
        every cell against every path point would take seconds.
        """
        path = self.road.path
        x0, y0, x1, y1 = self._bounds()
        cell = max(1.0, max(x1 - x0, y1 - y0) / MAX_CELLS)
        columns = int((x1 - x0) / cell) + 2
        rows = int((y1 - y0) / cell) + 2
        best = [math.inf] * (columns * rows)   # squared distances
        owner = [None] * (columns * rows)

        for point in path:
            i = int((point[0] - x0) / cell + 0.5)
            j = int((point[1] - y0) / cell + 0.5)
            d2 = (x0 + i * cell - point[0]) ** 2 + (y0 + j * cell - point[1]) ** 2
            k = j * columns + i
            if d2 < best[k]:
                best[k], owner[k] = d2, point

        def sweep(row_order, column_order, neighbours):
            for j in row_order:
                y = y0 + j * cell
                for i in column_order:
                    k = j * columns + i
                    x = x0 + i * cell
                    for di, dj in neighbours:
                        ni, nj = i + di, j + dj
                        if 0 <= ni < columns and 0 <= nj < rows:
                            point = owner[nj * columns + ni]
                            if point is not None:
                                d2 = (x - point[0]) ** 2 + (y - point[1]) ** 2
                                if d2 < best[k]:
                                    best[k], owner[k] = d2, point

        left_right, right_left = range(columns), range(columns - 1, -1, -1)
        for j in range(rows):
            sweep((j,), left_right, ((-1, 0), (-1, -1), (0, -1), (1, -1)))
            sweep((j,), right_left, ((1, 0),))
        for j in range(rows - 1, -1, -1):
            sweep((j,), right_left, ((1, 0), (1, 1), (0, 1), (-1, 1)))
            sweep((j,), left_right, ((-1, 0),))
        return x0, y0, cell, columns, rows, [math.sqrt(d2) for d2 in best]
