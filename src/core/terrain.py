# SteerPy author, 2026.
"""Ground height. Always the same for the same world: there is no random state here."""

import math

SMOOTH = "smooth"
BUMPY = "bumpy"
KINDS = (SMOOTH, BUMPY)

# On bumpy ground, each square of this size near the road has at most one bump or rock.
SQUARE_M = 6.0
BUMP_SHARE = 0.12    # of the squares
ROCK_SHARE = 0.09
EDGE = 3.0           # they end where (distance / radius)^2 is this much
NEAR_ROAD_M = 4.0    # how far beyond the road edge they go

GRID_M = 2.0         # for drawing: coarse everywhere,
PATCH_STEPS = 4      # and this many times finer at bumps and rocks
DUNE_START_M = 3.0   # beyond the road edge, so the road itself stays level
DUNE_FULL_M = 30.0
MARGIN_M = 40.0
FADE_M = 170.0       # past the grid, the heights at its edge sink to level ground over this distance
FIELD_CELL_M = 1.5    # distances to the path are stored this far apart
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
    """Dunes away from the road. On bumpy ground, also a few bumps and rocks on and near the road.
    side_roads: lines of (x, y) points, as wide as the road, which are level like it."""

    def __init__(self, road, kind=SMOOTH, side_roads=()):
        self.road = road
        self.kind = kind
        self.side_roads = [list(line) for line in side_roads]
        self.flat_half_width = road.width / 2.0 + DUNE_START_M
        self._features = {}
        self._field = None
        self._area = None

    @property
    def bumpy(self):
        return self.kind == BUMPY

    def height(self, x, y, on_road=False):
        """Ground height in meters. Pass on_road=True when the point is known to be near the road."""
        if not on_road:
            x0, y0, width, length = self.area()
            outside = max(x0 - x, x - x0 - width, y0 - y, y - y0 - length)
            if outside > 0.0:
                if outside >= FADE_M:
                    return 0.0
                # the page draws no more than the grid's edge here, so there is nothing else to drive on
                x, y = max(x0, min(x0 + width, x)), max(y0, min(y0 + length, y))
                return self.height(x, y) * (1.0 - outside / FADE_M)
        z = 0.0 if on_road else self._dunes(x, y, self._distance_to_path(x, y))
        return z + self._bumps(x, y) if self.bumpy else z

    def area(self):
        """The ground that grid() covers, as (x0, y0, size along x, size along y)."""
        if self._area is None:
            x0, y0, columns, rows = self._grid_size(GRID_M)
            self._area = x0, y0, (columns - 1) * GRID_M, (rows - 1) * GRID_M
        return self._area

    def features(self):
        """All bumps and rocks, as (x, y, height, radius, is_rock)."""
        if not self.bumpy:
            return []
        x0, y0, x1, y1 = (math.floor(edge / SQUARE_M) for edge in self._bounds())
        found = (self._feature(i, j) for i in range(x0, x1 + 1) for j in range(y0, y1 + 1))
        return [feature for feature in found if feature]

    def fine_cells(self):
        """Which cells of grid(GRID_M) need a patch(): those that a bump or rock reaches."""
        x0, y0, columns, rows = self._grid_size(GRID_M)
        cells = set()
        for x, y, _, radius, _ in self.features():
            reach = radius * math.sqrt(EDGE)
            for j in range(int((y - reach - y0) / GRID_M), int((y + reach - y0) / GRID_M) + 1):
                for i in range(int((x - reach - x0) / GRID_M), int((x + reach - x0) / GRID_M) + 1):
                    cells.add(j * columns + i)
        return sorted(cells)

    def patch(self, cell):
        """Finer heights inside one grid cell, edges included, row by row."""
        x0, y0, columns, _ = self._grid_size(GRID_M)
        x, y = x0 + cell % columns * GRID_M, y0 + cell // columns * GRID_M
        step = GRID_M / PATCH_STEPS
        return [
            round(self.height(x + i * step, y + j * step), 3)
            for j in range(PATCH_STEPS + 1)
            for i in range(PATCH_STEPS + 1)
        ]

    def _grid_size(self, spacing):
        x0, y0, x1, y1 = self._bounds()
        return x0, y0, math.ceil((x1 - x0) / spacing) + 1, math.ceil((y1 - y0) / spacing) + 1

    def grid(self, spacing=GRID_M):
        """Heights on a regular grid, row by row from the lowest y, for drawing."""
        x0, y0, columns, rows = self._grid_size(spacing)
        heights = [
            round(self.height(x0 + i * spacing, y0 + j * spacing), 3)
            for j in range(rows)
            for i in range(columns)
        ]
        return {
            "x0": x0, "y0": y0, "spacing": spacing,
            "columns": columns, "rows": rows, "heights": heights, "fade": FADE_M,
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
        a, b = math.floor(x / SQUARE_M), math.floor(y / SQUARE_M)
        z = 0.0
        for i in (a - 1, a, a + 1):
            for j in (b - 1, b, b + 1):
                feature = self._feature(i, j)
                if feature:
                    fx, fy, height, radius, _ = feature
                    e = ((x - fx) ** 2 + (y - fy) ** 2) / (radius * radius)
                    if e < EDGE:
                        z += height * math.exp(-2.0 * e)
        return z

    def _feature(self, i, j):
        """The bump or rock in one square, or None."""
        key = (i, j)
        if key not in self._features:
            kind = _hash01(i, j, 1)
            x = (i + 0.15 + 0.7 * _hash01(i, j, 2)) * SQUARE_M
            y = (j + 0.15 + 0.7 * _hash01(i, j, 3)) * SQUARE_M
            size = _hash01(i, j, 4)
            feature = None
            if kind < BUMP_SHARE + ROCK_SHARE and self._distance_to_path(x, y) < self.road.width / 2.0 + NEAR_ROAD_M:
                if kind < BUMP_SHARE:
                    feature = (x, y, 0.17 + 0.13 * size, 1.5 + 0.8 * size, False)
                else:
                    feature = (x, y, 0.1 + 0.12 * size, 0.45 + 0.35 * size, True)
            self._features[key] = feature
        return self._features[key]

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

    def _level_points(self):
        """The path, and the side roads with a point about every FIELD_CELL_M."""
        return self.road.path + self.side_road_points(FIELD_CELL_M)

    def side_road_points(self, spacing):
        points = []
        for line in self.side_roads:
            for (ax, ay), (bx, by) in zip(line, line[1:]):
                count = max(1, math.ceil(math.dist((ax, ay), (bx, by)) / spacing))
                points += [(ax + (bx - ax) * k / count, ay + (by - ay) * k / count) for k in range(count + 1)]
        return points

    def rough_distance(self, x, y):
        """(distance to the path or a side road, how far off that can be), without a look at every point."""
        distance = self._distance_to_path(x, y)
        return distance, 2.0 * self._field[2]

    def _build_field(self):
        """Distance to the path (or a side road) on a coarse grid.

        Each cell learns its nearest path point from its neighbours in two sweeps. Checking
        every cell against every path point would take seconds.
        """
        path = self._level_points()
        x0, y0, x1, y1 = self._bounds()
        cell = max(FIELD_CELL_M, max(x1 - x0, y1 - y0) / MAX_CELLS)
        columns = int((x1 - x0) / cell) + 2
        rows = int((y1 - y0) / cell) + 2
        best = [math.inf] * (columns * rows)   # squared distances
        owner = [None] * (columns * rows)

        for point in path:
            i = int((point[0] - x0) / cell + 0.5)
            j = int((point[1] - y0) / cell + 0.5)
            if not (0 <= i < columns and 0 <= j < rows):
                continue        # a side road goes on past the ground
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
