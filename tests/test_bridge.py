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
        self.assertEqual(self.started["world"]["obstacle_type"], "crates")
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

    def test_samples_have_what_the_plots_need(self):
        reply = self.ask("step", count=2)
        time, speed, steer, target, x, y, heading = reply["samples"][-1]
        state = reply["state"]
        self.assertEqual([time, speed, steer, x, y, heading], [state[k] for k in ("time", "speed", "steer_angle_deg", "x", "y", "heading_deg")])
        self.assertEqual((target, state["target_speed"]), (5.0, 5.0))
        self.assertGreater(reply["step_ms"], 0)

    def test_no_target_speed_without_a_line_that_has_one(self):
        plain = "def planner(car, world):\n    return [(0, 0), (1, 1)]\ndef controller(car, line):\n    return [0, 0]\n"
        self.ask("apply_code", files={"planner.py": plain, "controller.py": plain})
        self.assertIsNone(self.ask("step", count=1)["state"]["target_speed"])

    def test_world_file_chooses_how_obstacles_look(self):
        source = PART1["world_config.py"] + '\nobstacle_type = "tires"\n'
        self.assertEqual(self.ask("restart", files={"world_config.py": source})["world"]["obstacle_type"], "tires")

    def test_ground_arrives_in_parts(self):
        smooth = self.ask("ground")
        self.assertEqual((smooth["patches"], smooth["next"], smooth["features"]), ([], None, []))

        source = self.ask("edit_world", source=PART1["world_config.py"], terrain="bumpy")["source"]
        self.ask("restart", files={"world_config.py": source})
        reply = first = self.ask("ground")
        patches = dict(first["patches"])
        while reply["next"] is not None:
            reply = self.ask("ground", start=reply["next"])
            patches.update(reply["patches"])
        terrain = self.bridge.sim.terrain
        self.assertEqual(sorted(patches), terrain.fine_cells())
        self.assertEqual(first["features"], [list(feature) for feature in terrain.features()])

        grid, cell = first["grid"], terrain.fine_cells()[50]
        corner = grid["heights"][cell], grid["heights"][cell + 1 + grid["columns"]]
        self.assertEqual((patches[cell][0], patches[cell][-1]), corner)
        x = grid["x0"] + cell % grid["columns"] * grid["spacing"]
        y = grid["y0"] + cell // grid["columns"] * grid["spacing"]
        self.assertAlmostEqual(patches[cell][7], terrain.height(x + 1.0, y + 0.5), places=3)

    def test_path_edits(self):
        square = [[0, 0], [40, 0], [40, 40], [0, 40]]
        preview = self.ask("preview_path", waypoints=square)
        source = self.ask("edit_world", source="obstacles = [(1, 2, 3, 4, 5)]\n", waypoints=square, obstacles=[])["source"]
        self.assertEqual(self.ask("restart", files={"world_config.py": source})["world"]["path"], preview["path"])
        self.assertEqual(self.bridge.sim.road.obstacles, [])
        self.assertGreater(preview["tightest_turn"], preview["car_turn"])
        self.assertEqual(self.ask("edit_world", source="waypoints = [", waypoints=square)["error"]["line"], 1)

    def test_track_of_a_file_is_what_the_world_becomes(self):
        rows = [[30, 2, 2.5, 1.25, -136.2], [10, 0, 2, 1, 0]]
        source = self.ask("edit_world", source="waypoints = [(0, 0), (40, 0), (40, 40)]\n", obstacles=rows)["source"]
        self.assertEqual(self.ask("track", source=source),
                         {"waypoints": [[0, 0], [40, 0], [40, 40]], "obstacles": rows, "crosswalks": [], "moving_obstacles": []})
        world = self.ask("restart", files={"world_config.py": source})["world"]
        self.assertEqual([list(obstacle.values()) for obstacle in world["obstacles"]], rows)

    def test_crosswalks_are_written_and_drawn_but_nothing_hits_them(self):
        rows = [[20, 0, 9, 4, 90]]
        source = self.ask("edit_world", source="waypoints = [(0, 0), (40, 0), (40, 40)]\n", crosswalks=rows)["source"]
        self.assertIn("crosswalks = [\n    (20, 0, 9, 4, 90),\n]", source)
        self.assertEqual(self.ask("track", source=source)["crosswalks"], rows)
        world = self.ask("restart", files={"world_config.py": source})["world"]
        self.assertEqual([list(crosswalk.values()) for crosswalk in world["crosswalks"]], rows)
        self.assertEqual(world["obstacles"], [])
        cleared = self.ask("edit_world", source=source, crosswalks=[])["source"]
        self.assertIn("crosswalks = []", cleared)
        self.assertEqual(self.ask("edit_world", source="crosswalks = [(1, 2)]\n")["source"], "crosswalks = [(1, 2)]\n")
        error = self.ask("restart", files={"world_config.py": "waypoints = [(0, 0), (40, 0)]\ncrosswalks = [(1, 2)]\n"})
        self.assertEqual(error["error"]["line"], 2)
        self.assertIn("each crosswalk must be", error["error"]["message"])

    def test_side_roads_are_only_drawn(self):
        source = "waypoints = [(0, 0), (40, 0), (40, 40)]\nside_roads = [[(20, -30), (20, 30)]]\n"
        world = self.ask("restart", files={"world_config.py": source})["world"]
        self.assertEqual(world["side_roads"], [[[20, -30], [20, 30]]])
        self.assertEqual(world["path"], self.ask("restart", files={"world_config.py": source.split("side")[0]})["world"]["path"])
        error = self.ask("restart", files={"world_config.py": source.replace("(20, 30)", "(20, -30)")})["error"]
        self.assertEqual(error["line"], 2)
        self.assertIn("each side road must be", error["message"])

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
