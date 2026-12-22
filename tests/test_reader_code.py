"""Errors, and keeping the reader's files apart."""

import unittest

from core.reader_code import ReaderError
from tests.helpers import HZ, PART1, STRAIGHT_ROAD, part1, simulate, state


class Errors(unittest.TestCase):
    def failure(self, action, *args):
        with self.assertRaises(ReaderError) as caught:
            action(*args)
        return caught.exception

    def test_runtime_error_names_file_and_line(self):
        broken = PART1["controller.py"].replace("speed_integral += error * dt", "speed_integral += eror * dt")
        line = broken.splitlines().index("    speed_integral += eror * dt") + 1
        sim = part1(controller=broken)
        error = self.failure(sim.step)
        self.assertEqual((error.filename, error.line), ("controller.py", line))
        self.assertIn("'eror' is not defined", error.message)
        self.assertIn("Did you mean: 'error'?", error.message)

    def test_syntax_error(self):
        error = self.failure(part1().apply_code, {"planner.py": "def planner(car):\n    return [\n"})
        self.assertEqual(error.filename, "planner.py")
        self.assertEqual(error.line, 2)

    def test_error_while_loading(self):
        error = self.failure(part1().apply_code, {"planner.py": "x = 1\ny = x / 0\n"})
        self.assertEqual((error.filename, error.line), ("planner.py", 2))

    def test_error_in_library_code_points_at_the_reader(self):
        source = "import math\ndef controller(car, trajectory):\n    return [math.sqrt(-1), 0]\n"
        error = self.failure(part1(controller=source).step)
        self.assertEqual((error.filename, error.line), ("controller.py", 3))

    def test_exit_is_an_error_not_a_crash(self):
        error = self.failure(part1(controller="def controller(car, trajectory):\n    exit()\n").step)
        self.assertEqual(error.line, 2)

    def test_not_a_number(self):
        source = "def controller(car, trajectory):\n    return [float('nan'), 0]\n"
        self.assertIn("not a number", self.failure(part1(controller=source).step).message)

    def test_missing_function(self):
        error = self.failure(part1(controller="x = 1\n").step)
        self.assertEqual(error.filename, "controller.py")
        self.assertIn("must define controller", error.message)

    def test_failed_step_changes_nothing(self):
        source = "n = 0\ndef controller(car, trajectory):\n    global n\n    n += 1\n    car.x = 99\n    return [1, 1 / (n - 31)]\n"
        sim = part1(controller=source)
        sim.run(30)
        before = state(sim), sim.frame, sim.lines
        self.failure(sim.step)
        self.assertEqual((state(sim), sim.frame, sim.lines), before)

    def test_bad_code_keeps_the_old_code_running(self):
        sim = part1()
        sim.run(HZ)
        self.failure(sim.apply_code, {"controller.py": "def controller(:\n"})
        self.failure(sim.restart, {"world_config.py": "waypoints = 3\n"})
        self.assertEqual(sim.frame, HZ)
        sim.run(HZ)

    def test_model_error(self):
        source = "def step(state, dt):\n    state.x = 1 / 0\n"
        sim = part1()
        sim.apply_model("custom", source)
        error = self.failure(sim.step)
        self.assertEqual((error.filename, error.line), ("car_models.py", 2))


class SeparateFiles(unittest.TestCase):
    def test_same_name_in_two_files(self):
        sim = part1(
            world_config=PART1["world_config.py"] + "KP_SPEED = -1\n",
            planner=PART1["planner.py"] + "KP_SPEED = -1\n",
        )
        sim.run(5 * HZ)
        self.assertGreater(sim.car.speed, 4.0)

    def test_using_a_name_from_another_file_explains_itself(self):
        sim = part1(
            planner=PART1["planner.py"] + "CRUISE = 5\n",
            controller="def controller(car, trajectory):\n    return [CRUISE, 0]\n",
        )
        with self.assertRaises(ReaderError) as caught:
            sim.step()
        self.assertEqual(caught.exception.line, 2)
        self.assertIn("defined in planner.py", caught.exception.message)

    def test_dataclasses_work(self):
        source = "\n".join([
            "from __future__ import annotations",
            "from dataclasses import dataclass",
            "@dataclass",
            "class Gains:",
            "    kp: float = 0.5",
            "def controller(car, trajectory):",
            "    return [Gains().kp, 0]",
        ])
        part1(controller=source).run(5)


class WorldFile(unittest.TestCase):
    def message(self, source):
        with self.assertRaises(ReaderError) as caught:
            simulate({"world_config.py": source})
        self.assertEqual(caught.exception.filename, "world_config.py")
        return caught.exception

    def test_bad_values_are_explained(self):
        cases = {
            "x = 1\n": "waypoints is not defined",
            "waypoints = [(0, 0)]\n": "at least 2",
            "waypoints = [(0, 0), (0, 0)]\n": "at least 2",
            "waypoints = [(0, 0), (1, 'a')]\n": "two numbers",
            STRAIGHT_ROAD + "road_width = 0\n": "above 0",
            STRAIGHT_ROAD + "terrain = 'icy'\n": "smooth",
            STRAIGHT_ROAD + "car_init = 'here'\n": "car_init must be",
            STRAIGHT_ROAD + "obstacles = [(1, 2)]\n": "each obstacle",
            STRAIGHT_ROAD + "obstacle_type = 'crate'\n": "obstacle_type must be one of",
        }
        for source, expected in cases.items():
            with self.subTest(source):
                self.assertIn(expected, self.message(source).message)

    def test_error_has_the_line(self):
        self.assertEqual(self.message(STRAIGHT_ROAD + "\nterrain = 'icy'\n").line, 5)


if __name__ == "__main__":
    unittest.main()
