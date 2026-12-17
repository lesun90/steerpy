"""Every lesson must load, and drive the way its post says."""

import json
import pathlib
import re
import unittest

from core.simulation import CAR_MODELS
from tests.helpers import simulate

LESSONS = pathlib.Path(__file__).resolve().parent.parent / "lessons"
FILES = {"world_config.py", "planner.py", "controller.py"}


def lesson(name, **changes):
    files = {path.name: path.read_text(encoding="utf-8") for path in (LESSONS / name).glob("*.py")}
    return simulate({**files, **changes})


def suggestion(name, number):
    """The lesson after one of its "Try this" buttons, which change a constant like the page does."""
    change = json.loads((LESSONS / name / "manifest.json").read_text(encoding="utf-8"))["try"][number]
    before = (LESSONS / name / change["file"]).read_text(encoding="utf-8")
    line = re.compile(rf"^([ \t]*{change['name']}[ \t]*=[ \t]*)[^#\n]*?([ \t]*(?:#.*)?)$", re.M)
    after, count = line.subn(rf"\g<1>{change['value']}\g<2>", before)
    assert count == 1 and after != before, change
    return lesson(name, **{change["file"]: after})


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
                self.assertEqual(set(manifest), {"title", "model", "expect", "try"})
                self.assertIn(manifest["model"], CAR_MODELS)
                self.assertEqual({path.name for path in folder.glob("*.py")}, FILES)
                self.assertRegex(folder.name, r"^[\w-]+$")

    def test_part_0_leaves_the_road(self):
        sim = lesson("part-0")
        self.assertLess(drive(sim, 6), sim.road.width / 2)
        self.assertAlmostEqual(sim.car.speed, 10.0, delta=0.1)
        self.assertGreater(drive(sim, 1), sim.road.width / 2)

    def test_part_1_laps_at_5_mps(self):
        sim = lesson("part-1")
        self.assertLess(drive(sim, 80), 1.1)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.1)

    def test_part_1_suggestions_do_what_they_say(self):
        low, high, corners = (suggestion("part-1", number) for number in range(3))
        drive(low, 40)
        self.assertLess(low.car.speed, 4.9)
        top = 0.0
        for _ in range(40 * 60):
            high.step()
            top = max(top, high.car.speed)
        self.assertGreater(top, 5.8)
        self.assertAlmostEqual(high.car.speed, 5.0, delta=0.1)
        self.assertGreater(drive(corners, 80), 2.5)

    def test_part_0_suggestions_do_what_they_say(self):
        circle, slow, back = (suggestion("part-0", number) for number in range(3))
        self.assertGreater(drive(circle, 3), circle.road.width / 2)
        drive(circle, 23)
        self.assertLess(abs(circle.car.x) + abs(circle.car.y), 5, "back at the start after one circle")
        drive(slow, 3)
        self.assertLess(slow.car.speed, 6)
        drive(back, 3)
        self.assertAlmostEqual(back.car.speed, -2.0)

    def test_part_0_stays_on_a_round_road(self):
        world = (LESSONS / "part-0" / "world_config.py").read_text(encoding="utf-8")
        for before, after in {"(40, 0)": "(28, 12)", "(70, 20)": "(40, 40)", "(70, 55)": "(34, 62)", "(40, 80)": "(20, 74)"}.items():
            self.assertIn(before, world)
            world = world.replace(before, after)
        controller = (LESSONS / "part-0" / "controller.py").read_text(encoding="utf-8").replace("STEER = 0.0", "STEER = -0.1")
        sim = lesson("part-0", **{"world_config.py": world, "controller.py": controller})
        self.assertLess(drive(sim, 60), sim.road.width / 2)

    def test_part_2_suggestions_do_what_they_say(self):
        shaky, loose, fast = (suggestion("part-2", number) for number in range(3))
        turned = []
        for sim in (shaky, loose):
            angles = []
            for _ in range(300):
                sim.step()
                angles.append(sim.car.steer_angle)
            turned.append(sum(abs(b - a) for a, b in zip(angles, angles[1:])))
        self.assertGreater(turned[0], 10 * turned[1])
        self.assertLess(drive(fast, 5), fast.road.width / 2)
        self.assertGreater(fast.car.speed, 8)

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
