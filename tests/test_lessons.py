"""Every lesson must load, and drive the way its post says."""

import json
import pathlib
import unittest

from core.simulation import CAR_MODELS
from tests.helpers import simulate

LESSONS = pathlib.Path(__file__).resolve().parent.parent / "lessons"
FILES = {"world_config.py", "planner.py", "controller.py"}


def lesson(name, **changes):
    files = {path.name: path.read_text(encoding="utf-8") for path in (LESSONS / name).glob("*.py")}
    return simulate({**files, **changes})


def drive(sim, seconds):
    """Run and return the farthest the car was from the path."""
    farthest = 0.0
    for _ in range(round(seconds * 60)):
        sim.step()
        farthest = max(farthest, sim.off_path)
    return farthest


class LessonTest(unittest.TestCase):
    def test_every_lesson_is_complete(self):
        for folder in LESSONS.iterdir():
            with self.subTest(folder.name):
                manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
                self.assertEqual(set(manifest), {"title", "post", "model", "expect"})
                self.assertIn(manifest["model"], CAR_MODELS)
                self.assertEqual({path.name for path in folder.glob("*.py")}, FILES)
                self.assertRegex(folder.name, r"^[\w-]+$")

    def test_part_0_leaves_the_road(self):
        sim = lesson("part-0")
        self.assertLess(drive(sim, 1), sim.road.width / 2)
        self.assertGreater(drive(sim, 3), sim.road.width / 2)

    def test_part_1_laps_at_5_mps(self):
        sim = lesson("part-1")
        self.assertLess(drive(sim, 80), 1.1)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.1)

    def test_part_2_holds_the_road(self):
        sim = lesson("part-2")
        self.assertLess(drive(sim, 5), 1.0)
        self.assertGreater(sim.car.speed, 5.5)

    def test_part_2_passes_the_point_where_the_loop_closes(self):
        world = (LESSONS / "part-2" / "world_config.py").read_text(encoding="utf-8")
        near_the_end = world + "\ncar_init = [-42, -10, -120, 0, 5]\n"
        sim = lesson("part-2", **{"world_config.py": near_the_end})
        self.assertLess(drive(sim, 7), 1.0)
        self.assertGreater(sim.car.x, -40)


if __name__ == "__main__":
    unittest.main()
