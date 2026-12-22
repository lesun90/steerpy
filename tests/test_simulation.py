"""Motion, restart and applying code."""

import json
import math
import unittest
from unittest.mock import patch

from core.simulation import default_source
from tests.helpers import FIXTURES, HZ, NO_PLANNER, PART1, STRAIGHT_ROAD, part1, simulate, state

GOLDEN = json.loads((FIXTURES / "golden_part1.json").read_text())


def at_rates(planner_hz=10, controller_hz=100):
    """SteerPy's simulate_one_step.py, with the planner and the controller at these rates."""
    source = default_source("simulate_one_step.py")
    source = source.replace("PLANNER_RATE_HZ = 10", f"PLANNER_RATE_HZ = {planner_hz}")
    return source.replace("CONTROLLER_RATE_HZ = 100", f"CONTROLLER_RATE_HZ = {controller_hz}")


class MatchesTheOriginalSimulator(unittest.TestCase):
    """golden_part1.json was recorded with the code as it was before the refactor,
    when the planner ran on every frame, and a frame was 1/60 s."""

    @patch("core.simulation.DT", 1 / 60)
    def test_every_car_model(self):
        for model, rows in GOLDEN.items():
            with self.subTest(model):
                sim = simulate({**PART1, "simulate_one_step.py": at_rates(planner_hz=60)}, model=model)
                for second, expected in enumerate(rows, 1):
                    sim.run(60)
                    car = sim.car
                    actual = (car.x, car.y, car.angle, car.speed, car.steer_angle)
                    for a, b in zip(actual, expected):
                        self.assertAlmostEqual(a, b, places=6, msg=f"after {second} s")


class Part1(unittest.TestCase):
    def drive(self, sim, seconds=90):
        path = sim.road.path
        track = sum(math.dist(a, b) for a, b in zip(path, path[1:] + path[:1]))
        driven = farthest = 0.0
        for _ in range(seconds * HZ):
            sim.step()
            driven += sim.car.speed / HZ
            farthest = max(farthest, sim.off_middle)
        return driven / track, farthest

    def test_finishes_a_lap_on_the_road_at_5_mps(self):
        sim = part1()
        laps, farthest = self.drive(sim)
        self.assertGreater(laps, 1.0)
        self.assertLess(farthest, 4.0)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.05)

    def test_finishes_a_lap_on_bumpy_ground(self):
        sim = part1(world_config=PART1["world_config.py"] + '\nterrain = "bumpy"\n')
        laps, farthest = self.drive(sim)
        self.assertGreater(laps, 1.0)
        self.assertLess(farthest, 4.0)


class Rates(unittest.TestCase):
    COUNTING_PLANNER = "def planner(car, world):\n    car.plans = getattr(car, 'plans', 0) + 1\n    return [(0, 0), (1, 0)]\n"
    COUNTING_CONTROLLER = "def controller(car, line):\n    car.controls = getattr(car, 'controls', 0) + 1\n    return [1.0, 0.3]\n"

    def drive(self, planner_hz, controller_hz, frames=HZ):
        sim = simulate({
            "world_config.py": STRAIGHT_ROAD,
            "planner.py": self.COUNTING_PLANNER,
            "controller.py": self.COUNTING_CONTROLLER,
            "simulate_one_step.py": at_rates(planner_hz, controller_hz),
        })
        sim.run(frames)
        return sim

    def test_each_runs_at_its_own_rate(self):
        sim = self.drive(planner_hz=10, controller_hz=20)
        self.assertEqual((sim.car.plans, sim.car.controls), (10, 20))

    def test_the_car_keeps_the_last_commands_between_controller_runs(self):
        self.assertEqual(state(self.drive(10, 20)), state(self.drive(10, 100)))

    def test_what_the_planner_draws_stays_until_its_next_run(self):
        planner = "def planner(car, world):\n    drawLine([(0, 0), (1, 1)], color='red')\n    return []\n"
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "planner.py": planner, "simulate_one_step.py": at_rates(10)})
        for _ in range(10):
            sim.step()
            self.assertEqual([line["color"] for line in sim.lines], ["red"])


class OffMiddle(unittest.TestCase):
    def test_the_max_is_the_farthest_of_this_run(self):
        sim = part1()
        offs = [sim.off_middle]
        for _ in range(15 * HZ):
            sim.step()
            offs.append(sim.off_middle)
        shown = sim.snapshot()
        self.assertEqual(shown["off_middle_max"], max(offs))
        self.assertGreater(shown["off_middle_max"], shown["off_middle"])
        sim.restart()
        self.assertEqual(sim.off_middle_max, sim.off_middle)


class Restart(unittest.TestCase):
    def test_restart_matches_a_fresh_load(self):
        sim = part1()
        sim.run(10 * HZ)
        sim.restart()
        fresh = part1()
        self.assertEqual(state(sim), state(fresh))
        sim.run(10 * HZ)
        fresh.run(10 * HZ)
        self.assertEqual(state(sim), state(fresh))

    def test_restart_clears_reader_state(self):
        sim = part1()
        sim.run(10 * HZ)
        self.assertNotEqual(sim._behavior["files"]["controller.py"]["speed_integral"], 0.0)
        sim.restart()
        self.assertEqual(sim._behavior["files"]["controller.py"]["speed_integral"], 0.0)

    def test_random_numbers_repeat(self):
        noisy = "import random\ndef controller(car, trajectory):\n    return [random.random(), random.uniform(-1, 1)]\n"
        sim = part1(controller=noisy)
        sim.run(2 * HZ)
        first = state(sim)
        sim.restart()
        sim.run(2 * HZ)
        self.assertEqual(state(sim), first)

    def test_restart_keeps_changed_limits(self):
        sim = part1()
        sim.set_limits({"max_speed": 3.0})
        sim.restart()
        self.assertEqual(sim.car.max_speed, 3.0)


class ApplyingCode(unittest.TestCase):
    def test_new_controller_keeps_the_car_in_place(self):
        sim = part1()
        sim.run(5 * HZ)
        before = state(sim)
        sim.apply_code({"controller.py": "def controller(car, trajectory):\n    return [-1, 0]\n"})
        self.assertEqual(state(sim), before)
        sim.run(HZ)
        self.assertLess(sim.car.speed, before[3])

    def test_world_moves_the_car_to_the_start(self):
        sim = part1()
        sim.run(5 * HZ)
        sim.apply_world(STRAIGHT_ROAD)
        self.assertEqual((sim.car.x, sim.car.y, sim.car.angle, sim.car.speed), (0, 0, 0, 0))
        self.assertEqual(sim.frame, 0)

    def test_removing_car_init_removes_the_old_start(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD + "car_init = [30, 1, 90, 5, 2]\n"})
        car = sim.car
        self.assertEqual((car.x, car.y, car.angle, car.steer_angle, car.speed), (30, 1, 90, 5, 2))
        sim.apply_world(STRAIGHT_ROAD)
        self.assertEqual((sim.car.x, sim.car.y, sim.car.angle, sim.car.speed), (0, 0, 0, 0))

    def test_obstacles_alone_keep_the_current_road(self):
        # Part 0 asks readers to paste only this
        sim = simulate({"world_config.py": STRAIGHT_ROAD})
        sim.apply_world("obstacles = [(40, -2, 4.5, 2.0, 0)]\n")
        self.assertEqual(sim.road.path[-1], (100.0, 0.0))
        self.assertFalse(sim.road.closed)
        self.assertEqual(len(sim.world_model.obstacles), 1)

    def test_manual_driving_overrides_the_controller(self):
        sim = part1()
        sim.manual = (1.0, 0.0)
        sim.run(HZ)
        self.assertGreater(sim.car.speed, 8.0)
        self.assertTrue(sim.lines, "the planner's line should still show")

    def test_commands_are_limited(self):
        sim = part1(controller="def controller(car, trajectory):\n    return [9, 9]\n")
        sim.run(HZ)
        self.assertEqual(sim.car.steer_angle, 40.0)


class WhatReadersSee(unittest.TestCase):
    """The objects passed to reader code."""

    def test_loop_path_starts_at_the_car(self):
        sim = part1()
        sim.run(20 * HZ)
        x, y = sim.car.x, sim.car.y
        sim.step()
        px, py = sim.world_model.road_data["path"][0]
        self.assertLess((px - x) ** 2 + (py - y) ** 2, 1.0)

    def test_time_step_is_fixed(self):
        sim = part1()
        sim.run(3)
        self.assertEqual(sim.world_model.dt, 1 / 100)
        self.assertEqual(sim.world_model.frame_id, 3)

    def test_three_argument_entry_point(self):
        source = "def simulate_one_step(car, sensors, world_model):\n    car.accel_cmd = 1.0 if sensors.front > 1 else 0.5\n"
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "simulate_one_step.py": source})
        sim.run(HZ)
        self.assertGreater(sim.car.speed, 5)

    def test_draw_line_formats(self):
        draw = "\n".join([
            "def controller(car, trajectory):",
            "    drawLine([(0, 0), (1, 1)], 0.2, 'red')",
            "    drawLine([0, 0, 1, 1])",
            "    drawLine([{'x': 0, 'y': 0, 'speed': 3}, {'xy': (1, 1)}])",
            "    car.drawLine({'x1': 0, 'y1': 0, 'x2': 1, 'y2': 1})",
            "    drawLine([(0, 0)])",
            "    return [0, 0]",
        ])
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "planner.py": NO_PLANNER, "controller.py": draw})
        sim.step()
        points = [line["points"] for line in sim.lines]
        self.assertEqual(points, [
            [[0, 0], [1, 1]],
            [[0, 0], [1, 1]],
            [[0, 0, 3], [1, 1]],
            [[0, 0], [1, 1]],
        ])
        self.assertEqual(sim.lines[0]["color"], "red")

    def test_a_line_drawn_again_shows_what_it_holds_now(self):
        # the same objects every frame: a kept line of tuples, and lists that change in place
        draw = "\n".join([
            "kept = [(0, 0), (1, 1)]",
            "trail = [[0, 0], [1, 1]]",
            "grows = [(0, 0), (1, 1)]",
            "def controller(car, trajectory):",
            "    trail[1][0] += 1",
            "    grows[1] = (grows[1][0] + 1, 1)",
            "    grows.append((9, 9))",
            "    drawLine(kept)",
            "    drawLine(trail)",
            "    drawLine(grows)",
            "    return [0, 0]",
        ])
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "planner.py": NO_PLANNER, "controller.py": draw})
        for _ in range(3):
            sim.step()
            now = sim._behavior["files"]["controller.py"]
            self.assertEqual([line["points"] for line in sim.lines],
                             [[list(map(float, point)) for point in now[name]] for name in ("kept", "trail", "grows")])

    def test_draw_line_in_a_panel(self):
        draw = "\n".join([
            "def controller(car, trajectory):",
            "    drawLine([(0, -6), (50, -6)], panel='SL', axes=('s', 'l'))",
            "    car.drawLine([(0, 6), (50, 6)], 0.2, 'red', panel='SL')",
            "    drawLine([(0, 0), (8, 40)], panel='ST', axes=('t', 's'))",
            "    drawLine([(0, 0), (1, 1)])",
            "    return [0, 0]",
        ])
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "planner.py": NO_PLANNER, "controller.py": draw})
        sim.step()
        # a panel's lines stay out of the top view, and each panel keeps its axes
        self.assertEqual([line["points"] for line in sim.lines], [[[0, 0], [1, 1]]])
        panels = sim.snapshot()["panels"]
        self.assertEqual(list(panels), ["SL", "ST"])
        self.assertEqual(panels["SL"]["axes"], ["s", "l"])
        self.assertEqual([line["color"] for line in panels["SL"]["lines"]][1], "red")
        self.assertEqual(panels["ST"]["axes"], ["t", "s"])
        json.dumps(sim.snapshot())

    def test_a_panel_keeps_its_newest_lines(self):
        draw = "\n".join([
            "def controller(car, trajectory):",
            "    for i in range(600):",
            "        drawLine([(i, 0), (i, 1)], panel='SL')",
            "    return [0, 0]",
        ])
        sim = simulate({"world_config.py": STRAIGHT_ROAD, "planner.py": NO_PLANNER, "controller.py": draw})
        sim.step()
        lines = sim.panels["SL"]["lines"]
        self.assertEqual(len(lines), 500)
        self.assertEqual(lines[-1]["points"][0][0], 599)
        self.assertEqual(sim.lines, [], "the top view has its own budget")

    def test_snapshot_is_plain_data(self):
        sim = part1()
        sim.run(10)
        json.dumps(sim.snapshot())


if __name__ == "__main__":
    unittest.main()
