"""The JSON interface the web page uses, and the random track generator."""

import json
import random
import unittest

from core.config import read_world
from core.reader_code import run_file
from runtime.bridge import Bridge
from simulation_apis.random_world_generator import random_world_source
from tests.helpers import PART1, STRAIGHT_ROAD, simulate

SETTINGS = {"accel_force": 12.0, "friction": 0.16, "lidar_beams": 24, "lidar_range": 30}
BROKEN = "def controller(car, trajectory):\n    return [oops, 0]\n"


class Requests(unittest.TestCase):
    def setUp(self):
        self.bridge = Bridge()
        self.started = self.ask("start", files=PART1, model="kinematic", settings=SETTINGS)

    def ask(self, kind, **request):
        return json.loads(self.bridge.handle(json.dumps({"type": kind, **request})))

    def test_start_describes_the_world(self):
        self.assertNotIn("error", self.started)
        self.assertEqual(self.started["world"]["width"], 8.0)
        self.assertEqual(self.started["world"]["terrain"], "smooth")
        self.assertEqual(self.started["limits"]["max_speed"], 10.0)
        self.assertEqual(self.started["state"]["frame"], 0)

    def test_steps_match_the_simulation(self):
        for _ in range(60):
            reply = self.ask("step", count=5)
        sim = simulate(PART1)
        sim.run(300)
        self.assertEqual(reply["state"]["x"], sim.car.x)
        self.assertEqual(len(reply["samples"]), 5)
        self.assertNotIn("lidar", reply["state"])

    def test_lidar_only_when_asked(self):
        reply = self.ask("step", count=1, lidar=True)
        self.assertEqual(len(reply["state"]["lidar"]), 24)

    def test_error_in_a_step_reports_the_steps_before_it(self):
        self.ask("apply_code", files={"controller.py": BROKEN})
        reply = self.ask("step", count=5)
        self.assertEqual(reply["samples"], [])
        self.assertEqual((reply["error"]["file"], reply["error"]["line"]), ("controller.py", 2))

    def test_a_slow_controller_ends_the_batch_early(self):
        slow = "import time\ndef controller(car, trajectory):\n    time.sleep(0.03)\n    return [0, 0]\n"
        self.ask("apply_code", files={"controller.py": slow})
        self.assertLess(len(self.ask("step", count=8)["samples"]), 4)

    def test_start_with_a_broken_file_still_shows_the_world(self):
        files = {**PART1, "planner.py": "def planner(:\n"}
        reply = self.ask("start", files=files, model="bicycle", settings=SETTINGS)
        self.assertEqual(reply["error"]["file"], "planner.py")
        self.assertEqual(reply["world"]["width"], 8.0)
        self.assertEqual(reply["model"], "bicycle")
        self.assertNotIn("error", self.ask("step", count=1))

    def test_settings_return_repaired_limits(self):
        reply = self.ask("settings", settings={"limits": {"min_speed": 8, "max_speed": 2}})
        self.assertEqual((reply["limits"]["min_speed"], reply["limits"]["max_speed"]), (2, 8))

    def test_manual_driving(self):
        reply = self.ask("step", count=8, manual=[1, 0])
        self.assertEqual(reply["state"]["accel_cmd"], 1)


class RandomWorld(unittest.TestCase):
    def test_source_is_a_valid_world_file(self):
        for seed in range(30):
            settings = {"obsMin": 5, "obsMax": 12, "obsSizeMin": 1, "obsSizeMax": 2, "roadWidthMin": 9, "roadWidthMax": 9}
            source, summary = random_world_source(settings, random.Random(seed))
            world = read_world(run_file("world_config.py", source), source)
            self.assertEqual(world.road_width, 9.0)
            self.assertLessEqual(len(world.obstacles), 12)
            self.assertIn("obstacles", summary)

    def test_restart_does_not_make_the_next_world_the_same(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD})
        first = random_world_source({})[0]
        sim.restart()
        self.assertNotEqual(first, random_world_source({})[0])


if __name__ == "__main__":
    unittest.main()
