"""Edits that the track controls make to the text of world_config.py."""

import math
import pathlib
import unittest

from core.config import LIMITS, read_world
from core.reader_code import ReaderError, run_file
from runtime import world_file
from tests.helpers import HZ, PART1, simulate

LESSONS = pathlib.Path(__file__).resolve().parent.parent / "lessons"
SQUARE = [(0, 0), (40, 0), (40, 40), (0, 40)]


def read(source):
    return read_world(run_file("world_config.py", source), source)


class PathEdits(unittest.TestCase):
    def test_only_the_path_and_the_start_change(self):
        for folder in LESSONS.iterdir():
            with self.subTest(folder.name):
                before = (folder / "world_config.py").read_text(encoding="utf-8")
                after = world_file.with_path(before, SQUARE)
                self.assertEqual(read(after).waypoints, SQUARE)
                self.assertEqual(read(after).road_width, read(before).road_width)
                # the text around the last `waypoints = ...`, the one that counts, stays as it was
                found = world_file._find(before, "waypoints")
                lines = before.splitlines(keepends=True)
                above = "".join(lines[:found.lineno - 1])
                below = "".join(lines[found.end_lineno:]).split("car_init")[0]
                self.assertTrue(after.startswith(above))
                self.assertIn(below, after)

    def test_the_car_starts_on_the_path_and_faces_along_it(self):
        source = world_file.with_path(PART1["world_config.py"], SQUARE)
        sim = simulate({**PART1, "world_config.py": source})
        self.assertLess(sim.off_middle, 0.01)
        (x0, y0), (x1, y1) = sim.road.path[:2]
        self.assertAlmostEqual(sim.car.angle, math.degrees(math.atan2(y1 - y0, x1 - x0)), delta=0.1)
        sim.run(20 * HZ)
        self.assertLess(sim.off_middle, 4.0)

    def test_other_ways_to_write_waypoints(self):
        for source in (
            "import math\nwaypoints = [(10 * math.cos(i), 10 * math.sin(i)) for i in range(6)]  # circle\nloop = True\n",
            "waypoints = (\n    [(0, 0),  # é]\n     (9, 9)]\n)\n",
            "waypoints: list = [(0, 0), (9, 9)]",
            "waypoints = [(0, 0)]\nwaypoints += [(9, 9)]\n",
            "points = [(0, 0), (9, 9)]\nwaypoints, loop = points, True\n",
            "def track():\n    waypoints = 3\n    return [(0, 0), (9, 9)]\nwaypoints = track()",
        ):
            with self.subTest(source):
                self.assertEqual(read(world_file.with_path(source, SQUARE)).waypoints, SQUARE)

    def test_a_file_with_a_mistake_is_reported(self):
        with self.assertRaises(ReaderError) as caught:
            world_file.with_path("road_width = 8\nwaypoints = [(0, 0)\n", SQUARE)
        self.assertEqual((caught.exception.filename, caught.exception.line), ("world_config.py", 2))


class TerrainEdits(unittest.TestCase):
    def test_bumpy_and_back_gives_the_same_file(self):
        for source in (PART1["world_config.py"], "waypoints = [(0, 0), (9, 9)]", "x = 1\nwaypoints = [(0, 0), (9, 9)]\n"):
            bumpy = world_file.with_terrain(source, "bumpy")
            self.assertEqual(read(bumpy).terrain, "bumpy")
            self.assertEqual(world_file.with_terrain(bumpy, "bumpy"), bumpy)
            self.assertEqual(world_file.with_terrain(bumpy, "smooth"), source)


class Turns(unittest.TestCase):
    def test_radius_of_a_circle(self):
        circle = [(12 * math.cos(math.radians(a)), 12 * math.sin(math.radians(a))) for a in range(0, 360, 5)]
        self.assertAlmostEqual(world_file.tightest_turn(circle), 12.0, places=6)

    def test_straight_road_has_no_turn(self):
        self.assertIsNone(world_file.tightest_turn([(x, 0) for x in range(20)], closed=False))

    def test_car_turn(self):
        self.assertAlmostEqual(world_file.car_turn(LIMITS), 2.8 / math.tan(math.radians(40)))


if __name__ == "__main__":
    unittest.main()
