"""Moving obstacles: their routes, when they start, and what they do to the car and the sensors."""

import json
import math
import unittest

from core.config import read_world
from core.reader_code import ReaderError, run_file
from runtime import world_file
from runtime.bridge import Bridge
from tests.helpers import HZ, NO_PLANNER, STRAIGHT_ROAD, simulate

STAND_STILL = "def controller(car, trajectory):\n    return [0.0, 0.0]\n"
FULL_GAS = "def controller(car, trajectory):\n    return [1.0, 0.0]\n"


def world(movers, car_init="[0, 0, 0]"):
    return STRAIGHT_ROAD + f"moving_obstacles = {movers}\ncar_init = {car_init}\n"


def sim_with(movers, controller=STAND_STILL, car_init="[0, 0, 0]"):
    return simulate({
        "world_config.py": world(movers, car_init),
        "planner.py": NO_PLANNER,
        "controller.py": controller,
    })


def read(source):
    return read_world(run_file("world_config.py", source), source)


class Routes(unittest.TestCase):
    def test_a_car_drives_its_route_at_its_speed(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 3), (90, 3)], "speed": 4}]')
        sim.run(5 * HZ)
        mover = sim.movers[0]
        self.assertAlmostEqual(mover.walked, 4 * 5.0, delta=0.1)
        self.assertAlmostEqual(mover.y, 3.0)
        self.assertAlmostEqual(mover.speed, 4.0)

    def test_speeds_change_from_point_to_point(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 3, 4), (40, 3, 2), (90, 3, 2)]}]')
        mover = sim.movers[0]
        self.assertAlmostEqual(mover.speed_at(10), 3.0, delta=0.05)
        sim.run(HZ * 20)
        self.assertAlmostEqual(mover.speed, 2.0, delta=0.01)

    def test_it_stops_at_the_end_of_its_route(self):
        sim = sim_with('[{"kind": "pedestrian", "route": [(30, -6), (30, 6)]}]')
        sim.run(HZ * 15)
        mover = sim.movers[0]
        self.assertAlmostEqual(mover.y, 6.0)
        self.assertEqual(mover.speed, 0.0)
        self.assertAlmostEqual(mover.heading_deg, 90.0)

    def test_a_loop_goes_round_and_round(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 20), (60, 20), (60, 60), (20, 60)], "loop": True, "speed": 10}]')
        total = sim.movers[0].total
        sim.run(round(HZ * total / 10) + HZ // 2)
        self.assertGreater(sim.movers[0].walked, total)
        self.assertLess(math.dist((sim.movers[0].x, sim.movers[0].y), (20, 20)), 6)

    def test_it_waits_at_a_point_with_a_wait(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 3), (40, 3, 4, 2), (90, 3)], "speed": 4}]')
        mover = sim.movers[0]
        sim.run(HZ * 5 + HZ // 2)                 # 20 m in 5 s, then half a second of its wait
        self.assertAlmostEqual(mover.walked, 20.0, delta=0.01)
        self.assertEqual(mover.speed, 0.0)
        sim.run(HZ * 2)                           # the wait is over: on again
        self.assertAlmostEqual(mover.speed, 4.0)
        self.assertGreater(mover.walked, 20.0)

    def test_two_points_that_loop_go_back_and_forth(self):
        sim = sim_with('[{"kind": "pedestrian", "route": [(30, -6, 1, 1), (30, 6, 1, 1)], "loop": True}]')
        mover = sim.movers[0]
        sim.run(HZ * 6)                           # 12 m out: halfway, walking up
        self.assertAlmostEqual(mover.y, 0.0, delta=0.2)
        self.assertAlmostEqual(mover.heading_deg, 90.0, delta=1)
        sim.run(HZ * 13)                          # at the top, a second's wait, then halfway back
        self.assertAlmostEqual(mover.y, 0.0, delta=0.2)
        self.assertAlmostEqual(abs(mover.heading_deg), 90.0, delta=1)
        self.assertLess(mover.heading_deg, 0)

    def test_same_motion_on_every_run(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 3), (40, 0, 2), (90, 3)]}]')
        sim.run(500)
        first = sim.movers[0].drawn()
        sim.restart()
        self.assertEqual(sim.movers[0].walked, 0.0)
        sim.run(500)
        self.assertEqual(sim.movers[0].drawn(), first)


class Starting(unittest.TestCase):
    def test_start_s_waits(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 3), (90, 3)], "start_s": 2}]')
        sim.run(HZ * 2 - 1)
        self.assertEqual(sim.movers[0].walked, 0.0)
        sim.run(HZ)
        self.assertGreater(sim.movers[0].walked, 3.0)

    def test_trigger_m_waits_for_the_car(self):
        movers = '[{"kind": "pedestrian", "route": [(60, -6), (60, 6)], "trigger_m": 20}]'
        sim = sim_with(movers)
        sim.run(5 * HZ)
        self.assertEqual(sim.movers[0].walked, 0.0, "the car stands 60 m away")
        sim = sim_with(movers, FULL_GAS)
        sim.run(5 * HZ)
        self.assertGreater(sim.movers[0].walked, 0.5, "the car came close")


class EachOther(unittest.TestCase):
    """Movers see each other: cars yield, wait at stop lines, and nobody walks or drives into anyone."""
    FAR = "[-60, 60, 0]"     # the car, far from everything

    def test_a_car_stops_short_of_someone_in_its_way(self):
        standing = '{"kind": "pedestrian", "speed": 0, "route": [(40, 0), (40, 1)]}'
        sim = sim_with(f'[{{"kind": "car", "route": [(0, 0), (90, 0)]}}, {standing}]', car_init=self.FAR)
        sim.run(HZ * 15)
        car = sim.movers[0]
        self.assertEqual(car.speed, 0.0)
        gap = 40 - 0.35 - (car.x + 2.25)
        self.assertGreater(gap, 1.0)
        self.assertLess(gap, 2.5)

    def test_it_goes_again_gently_once_they_are_gone(self):
        crossing = '{"kind": "pedestrian", "route": [(40, -6), (40, 6)], "speed": 1.0}'
        sim = sim_with(f'[{{"kind": "car", "route": [(0, 0), (90, 0)]}}, {crossing}]', car_init=self.FAR)
        speeds = []
        for _ in range(HZ * 25):
            sim.step()
            speeds.append(sim.movers[0].speed)
        stopped = speeds.index(0.0)
        self.assertGreater(sim.movers[0].x, 50, "it went on")
        steps = [later - earlier for earlier, later in zip(speeds[stopped:], speeds[stopped + 1:])]
        self.assertLessEqual(max(steps), 2.0 / HZ + 1e-9, "no faster than YIELD_ACCEL")

    def test_a_car_at_a_stop_line_waits_while_the_car_is_near(self):
        side = '[{"kind": "car", "route": [(30, -40), (30, -8, 5, 1), (30, 40)]}]'
        waiting = sim_with(side, car_init="[18, 0, 0]")
        waiting.run(HZ * 20)
        self.assertAlmostEqual(waiting.movers[0].y, -8, delta=0.01)
        clear = sim_with(side, car_init=self.FAR)
        clear.run(HZ * 20)
        self.assertGreater(clear.movers[0].y, 30)

    def test_a_car_queued_behind_one_at_a_stop_line_does_not_hold_it(self):
        ahead = '[{"kind": "car", "route": [(25, 0), (30, 0, 5, 1), (90, 0)]}]'
        sim = sim_with(ahead, car_init="[18, 0, 0]")
        sim.run(HZ * 12)
        self.assertGreater(sim.movers[0].x, 60)

    def test_a_pedestrian_does_not_walk_into_a_car(self):
        parked = '{"kind": "car", "speed": 0, "route": [(30, 0), (31, 0)]}'
        walker = '{"kind": "pedestrian", "route": [(30, -8), (30, 8)]}'
        sim = sim_with(f'[{parked}, {walker}]', car_init=self.FAR)
        sim.run(HZ * 15)
        walker = sim.movers[1]
        self.assertLess(walker.y, -0.95 - 0.25 + 0.05)
        self.assertEqual(walker.speed, 0.0)


class TheCar(unittest.TestCase):
    def test_a_mover_waits_rather_than_push_the_car(self):
        sim = sim_with('[{"kind": "pedestrian", "route": [(30, -6), (30, 6)]}]', car_init="[30, 1, 0]")
        sim.run(HZ * 12)
        mover = sim.movers[0]
        self.assertLess(mover.y, 1 - 0.9)
        self.assertEqual(mover.speed, 0.0)
        self.assertAlmostEqual(sim.car.y, 1.0)
        self.assertIsNone(sim.last_contact)

    def test_driving_into_a_mover_is_a_hit(self):
        logs = []
        sim = sim_with('[{"kind": "car", "route": [(30, 0), (90, 0)], "start_s": 100}]', FULL_GAS)
        sim.on_log = logs.append
        sim.run(HZ * 6)
        self.assertIsNotNone(sim.last_contact)
        self.assertLess(sim.car.x, 30 - 2.25 - 2.25 + 0.1)
        self.assertTrue(any("hit an obstacle" in line for line in logs))

    def test_lidar_sees_a_mover(self):
        sim = sim_with('[{"kind": "car", "route": [(20, 0), (90, 0)], "start_s": 100}]', car_init="[10, 0, 0]")
        self.assertAlmostEqual(sim.sensors.front, 20 - 2.25 - 10, delta=0.01)

    def test_the_planner_sees_where_it_is_now(self):
        seen = []
        planner = "def planner(car, world_model):\n    seen.append(world_model.moving_obstacles)\n    return []\n"
        sim = simulate({
            "world_config.py": world('[{"kind": "car", "route": [(20, 3), (90, 3)], "speed": 4}]'),
            "planner.py": planner,
            "controller.py": STAND_STILL,
        })
        sim._behavior["files"]["planner.py"]["seen"] = seen
        sim.run(HZ + 1)
        car = seen[-1][0]
        self.assertEqual(car["kind"], "car")
        self.assertAlmostEqual(car["x"], 20 + 4 * 1.0, delta=0.1)
        self.assertAlmostEqual(car["speed"], 4.0)
        self.assertEqual(set(car), {"kind", "x", "y", "length", "width", "heading_deg", "speed"})
        car["x"] = 0.0
        sim.run(1)
        self.assertGreater(sim.movers[0].x, 20, "changing what the planner sees changes nothing")


class WorldFile(unittest.TestCase):
    def test_mistakes_are_explained(self):
        for movers, words in [
            ('[{"kind": "bus", "route": [(0, 0), (9, 0)]}]', "kind must be one of"),
            ('[{"kind": "car", "route": [(0, 0)]}]', "at least 2 different points"),
            ('[{"kind": "car", "route": [(0, 0), (5, 0), (9, 0)], "loop": True, "speed": -1}]', "speed must be"),
            ('[{"kind": "car", "route": [(0, 0), (9, 0, -2)]}]', "must not be below 0"),
            ('[{"kind": "car", "route": [(0, 0), (9, 0, 2, -1)]}]', "wait in route must not be below 0"),
            ('[{"kind": "car", "route": [(0, 0), (9, 0)], "length": None}]', "length must be"),
            ('[{"kind": "pedestrian", "route": [(0, 0), (9, 0)], "speed": None}]', "speed must be"),
            ('[("car", 0, 0)]', "must be a dict"),
        ]:
            with self.subTest(movers):
                with self.assertRaises(ReaderError) as caught:
                    read(world(movers))
                self.assertIn(words, caught.exception.message)
                self.assertEqual(caught.exception.line, 4)

    def test_writing_them_back_keeps_them(self):
        movers = ('[{"kind": "car", "route": [(20, 3), (40, 0, 2), (90.25, 3)], "speed": 3.5, "start_s": 1},'
                  ' {"kind": "pedestrian", "route": [(60, -6), (60, 6)], "trigger_m": 25, "width": 0.9},'
                  ' {"kind": "pedestrian", "route": [(70, -6, 1.4, 3), (70, 6, 1, 2.5)], "loop": True}]')
        before = read(world(movers)).moving_obstacles
        source = world_file.with_moving_obstacles(world("[]"), before)
        self.assertEqual(read(source).moving_obstacles, before)
        self.assertIn('{"kind": "car", "route": [(20, 3), (40, 0, 2), (90.25, 3)], "speed": 3.5, "start_s": 1}', source)
        self.assertIn('{"kind": "pedestrian", "route": [(70, -6, 1.4, 3), (70, 6, 1, 2.5)], "loop": True}', source)
        self.assertEqual(read(world_file.with_moving_obstacles(source, [])).moving_obstacles, [])

    def test_the_page_gets_them(self):
        bridge = Bridge()
        movers = '[{"kind": "pedestrian", "route": [(60, -6), (60, 6)]}]'
        start = {"type": "start", "files": {"world_config.py": world(movers)}, "model": "kinematic", "settings": {}}
        reply = json.loads(bridge.handle(json.dumps(start)))
        self.assertEqual(reply["world"]["moving_obstacles"][0]["route"], [[60, -6, 1.4], [60, 6, 1.4]])
        self.assertEqual(reply["state"]["movers"], [[60, -6, 90, 0, 0]])
        step = json.loads(bridge.handle(json.dumps({"type": "step", "count": HZ})))
        self.assertAlmostEqual(step["state"]["movers"][0][1], -6 + 1.4, delta=0.05)
        edited = json.loads(bridge.handle(json.dumps({
            "type": "edit_world", "source": world("[]"), "moving_obstacles": reply["world"]["moving_obstacles"],
        })))
        track = json.loads(bridge.handle(json.dumps({"type": "track", "source": edited["source"]})))
        self.assertEqual(track["moving_obstacles"], reply["world"]["moving_obstacles"])


if __name__ == "__main__":
    unittest.main()
