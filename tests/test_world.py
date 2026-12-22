"""Road distances, LiDAR, terrain and suspension."""

import math
import pathlib
import random
import unittest

from core.collision import _contact
from core.config import LIMITS, read_car_limits
from core.geometry import Road, rectangle
from core.scenery import Scenery, _inside
from core.suspension import front_wheel_angles
from core.terrain import FADE_M, Terrain
from tests.helpers import HZ, PART1, STRAIGHT_ROAD, part1, simulate, state

BUMPY = '\nterrain = "bumpy"\n'


def marched_ray(road, x, y, heading_deg, max_range, step):
    """The way index.html measures: walk along the ray until it leaves the road or hits something."""
    dx, dy = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    travelled = step
    while travelled < max_range:
        px, py = x + dx * travelled, y + dy * travelled
        if road.closest_point(px, py)[0] >= road.width / 2:
            return travelled
        for o in road.obstacles:
            c, s = math.cos(math.radians(o["heading_deg"])), math.sin(math.radians(o["heading_deg"]))
            rx, ry = px - o["x"], py - o["y"]
            if abs(c * rx + s * ry) < o["length"] / 2 and abs(c * ry - s * rx) < o["width"] / 2:
                return travelled
        travelled += step
    return -1.0


class Lidar(unittest.TestCase):
    def test_distances_on_a_straight_road(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD + "obstacles = [(20, 0, 4, 2, 0)]\ncar_init = [10, 0, 0]\n"})
        sensors = sim.sensors
        self.assertAlmostEqual(sensors.front, 8.0)
        self.assertAlmostEqual(sensors.left, 5.0)
        self.assertAlmostEqual(sensors.right, 5.0)
        self.assertAlmostEqual(sensors.rear, 15.0)      # the road ends in a half circle
        self.assertAlmostEqual(sensors.front_left, 5.0 * math.sqrt(2))
        self.assertEqual(len(sensors.lidar), 72)
        self.assertIs(sensors.lidar, sensors.lidar)

    def test_clear_beam_is_minus_one(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD + "car_init = [40, 0, 0]\n"})
        self.assertEqual(sim.sensors.front, -1.0)

    def test_beams_turn_counterclockwise_with_the_car(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD + "car_init = [40, 2, 90]\n"})
        self.assertAlmostEqual(sim.sensors.front, 3.0)
        self.assertAlmostEqual(sim.sensors.rear, 7.0)

    def test_matches_marching_along_each_ray(self):
        obstacles = [(30, -49, 4, 2, 20), (49, 10, 3, 1, 80), (-20, 51, 2, 2, 45)]
        road = simulate({**PART1, "world_config.py": PART1["world_config.py"] + f"\nobstacles = {obstacles}\n"}).road
        choose = random.Random(1)
        step = 0.05
        for _ in range(12):
            px, py = choose.choice(road.path)
            x, y = px + choose.uniform(-3, 3), py + choose.uniform(-3, 3)
            heading = choose.uniform(0, 360)
            for i, exact in enumerate(road.scan(x, y, heading, 12, 22.0)):
                marched = marched_ray(road, x, y, heading + 30 * i, 22.0, step)
                if marched < 0 or exact < 0:
                    self.assertGreater(max(marched, exact) if marched != exact else 22, 22 - 2 * step)
                else:
                    self.assertAlmostEqual(exact, marched, delta=1.01 * step)

    def test_sensors_are_measured_only_when_read(self):
        sim = part1()
        calls = []
        scan = sim.road.scan
        sim.road.scan = lambda *args: calls.append(args[-1]) or scan(*args)
        sim.run(10)
        self.assertEqual(calls, [])
        reads = "def controller(car, trajectory):\n    return [car.sensors.front > 0, car.sensors.left > 50]\n"
        sim.apply_code({"controller.py": reads})
        sim.run(10)
        self.assertEqual(calls, [[0], [18]] * 10, "one beam each, not all 72")
        calls.clear()
        sim.apply_code({"controller.py": reads.replace("return", "car.sensors.lidar\n    return")})
        sim.run(10)
        self.assertEqual(calls, [None] * 10, "all of them once, and front and left come from there")

    def test_one_beam_is_the_same_as_in_the_full_scan(self):
        road = part1().road
        x, y = road.path[7]
        full = road.scan(x + 1, y - 1, 33, 72, 22.0)
        self.assertEqual([road.scan(x + 1, y - 1, 33, 72, 22.0, [i])[0] for i in range(72)], full)


class Ground(unittest.TestCase):
    def test_smooth_road_is_flat(self):
        terrain = part1().terrain
        for x, y in terrain.road.path:
            self.assertEqual(terrain.height(x, y + 2.0), 0.0)

    def test_side_roads_are_level_too(self):
        road = part1().road
        side = [(0, -80), (0, 80)]          # crosses the whole track
        level, plain = Terrain(road, side_roads=[side]), Terrain(road)
        hills = [y for y in range(-75, 76, 5) if plain.height(0, y) != 0.0]
        self.assertTrue(hills, "the line runs over dunes without it")
        for y in hills:
            self.assertEqual(level.height(0, y), 0.0)
            self.assertEqual(level.height(1.5, y), 0.0)

    def test_near_road_shortcut_gives_the_same_height(self):
        terrain = Terrain(part1().road, "bumpy")
        for x, y in terrain.road.path[::7]:
            self.assertEqual(terrain.height(x, y + 3.0), terrain.height(x, y + 3.0, on_road=True))

    def test_distance_grid_is_close_to_the_true_distance(self):
        terrain = part1().terrain
        choose = random.Random(2)
        for _ in range(200):
            x, y = choose.uniform(-85, 85), choose.uniform(-85, 85)
            true = terrain.road.closest_point(x, y)[0]
            if true > 3:
                self.assertAlmostEqual(terrain._distance_to_path(x, y), true, delta=0.4)

    def test_grid_covers_the_track(self):
        grid = part1().terrain.grid(spacing=4.0)
        self.assertEqual(len(grid["heights"]), grid["columns"] * grid["rows"])
        self.assertGreater(max(grid["heights"]), 0.5)

    def test_bumpy_run_repeats_and_differs_from_smooth(self):
        bumpy = PART1["world_config.py"] + BUMPY
        first, second, smooth = part1(world_config=bumpy), part1(world_config=bumpy), part1()
        for sim in (first, second, smooth):
            sim.run(10 * HZ)
        self.assertEqual(state(first), state(second))
        self.assertNotEqual(state(first), state(smooth))

    def test_part_1_finishes_a_lap_on_bumpy_ground(self):
        sim = part1(world_config=PART1["world_config.py"] + BUMPY)
        farthest = 0.0
        for _ in range(85 * HZ):
            sim.step()
            farthest = max(farthest, sim.off_middle)
        self.assertLess(farthest, sim.road.width / 2)

    def test_bumps_and_rocks_are_few_and_not_steep(self):
        terrain = Terrain(part1().road, "bumpy")
        road = terrain.road
        length = math.dist(road.path[0], road.path[1]) * len(road.path)
        on_road = [f for f in terrain.features() if road.closest_point(*f[:2])[0] < road.width / 2]
        rocks = [f for f in on_road if f[4]]
        self.assertGreater(len(rocks), 3)
        self.assertGreater(len(on_road) - len(rocks), 3)
        self.assertLess(len(on_road), length / 8)       # more than 8 m of road for each
        level = [terrain.height(x, y, on_road=True) == 0.0 for x, y in road.path]
        self.assertGreater(sum(level), 0.6 * len(level))

    def test_parked_car_stays_put_on_bumpy_ground(self):
        sim = simulate({"world_config.py": PART1["world_config.py"] + BUMPY})
        start = state(sim)
        sim.run(5 * HZ)
        self.assertEqual(state(sim), start)


class PastTheGrid(unittest.TestCase):
    def test_ground_goes_on_from_the_grid_and_sinks_to_level(self):
        for kind in ("smooth", "bumpy"):
            terrain = Terrain(part1().road, kind)
            x0, y0, width, _ = terrain.area()
            edge = terrain.height(x0 + width, y0 + 30.0)
            self.assertNotEqual(edge, 0.0)
            self.assertAlmostEqual(terrain.height(x0 + width + 0.01, y0 + 30.0), edge, places=3)
            self.assertAlmostEqual(terrain.height(x0 + width + FADE_M / 2, y0 + 30.0), edge / 2)
            self.assertEqual(terrain.height(x0 + width + FADE_M, y0 + 30.0), 0.0)


class Desert(unittest.TestCase):
    """The rocks, cacti and hills around the road."""

    def drive_at(self, x, y, reach, heading=0.0):
        """Full gas towards (x, y), from 8 m before its edge."""
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        start = f"car_init = [{x - (reach + 8) * c}, {y - (reach + 8) * s}, {heading}, 0, 0]\n"
        sim = part1(world_config=PART1["world_config.py"] + "\n" + start)
        sim.manual = (1.0, 0.0)
        sim.run(4 * HZ)
        return sim

    def test_the_car_cannot_drive_through_them(self):
        desert = part1().scenery
        rock = max(desert.rocks, key=lambda rock: rock[2])
        hill, (x, y, size, angle) = desert.hills[0], desert.cacti[0]
        for name, place in {
            "rock": rock[:3],
            "cactus": (x, y, size, math.degrees(angle) + 90.0),
            "hill": (hill["x"], hill["y"], hill["foot"]),
        }.items():
            with self.subTest(name):
                sim = self.drive_at(*place)
                self.assertIsNotNone(sim.last_contact)
                car = sim.car
                box = rectangle(car.x, car.y, car.angle, car.length, car.width)
                for solid in sim.scenery.near(car.x, car.y, 3.0):
                    self.assertTrue((contact := _contact(box, solid)) is None or contact[2] < 0.01)

    def test_none_stand_on_a_road_or_inside_a_loop(self):
        road = part1().road
        side = [(0, -80), (0, 80)]
        desert = Scenery(road, Terrain(road, side_roads=[side]))
        self.assertGreater(len(desert.rocks), 20)
        self.assertGreater(len(desert.cacti), 20)
        for x, y, size, _ in desert.rocks + desert.cacti:
            self.assertGreater(road.closest_point(x, y)[0], road.width / 2 + size)
            self.assertGreater(abs(x), road.width / 2 + size)
            self.assertFalse(_inside(road.path, x, y))

    def test_the_same_every_time(self):
        self.assertEqual(part1().scenery.drawn(), part1().scenery.drawn())


class Springs(unittest.TestCase):
    def movement(self, sim):
        heights = []
        for _ in range(80 * HZ):
            sim.step()
            springs = sim.suspension
            for (along, side), ground in zip(springs.corners(sim.car), springs.ground):
                heights.append(ground - springs.height - along * springs.pitch - side * springs.roll)
        return max(map(abs, heights))

    def test_wheels_move_more_on_bumpy_ground(self):
        smooth = self.movement(part1())
        bumpy = self.movement(part1(world_config=PART1["world_config.py"] + BUMPY))
        self.assertGreater(bumpy, 1.4 * smooth)
        self.assertGreater(smooth, 0.01)
        self.assertLess(bumpy, 0.3)

    def test_body_squats_when_accelerating_and_leans_out_of_turns(self):
        sim = simulate({"world_config.py": STRAIGHT_ROAD})
        sim.manual = (1.0, 0.0)
        sim.run(20)
        self.assertGreater(sim.suspension.pitch, 0.005)   # nose up
        sim.manual = (1.0, -0.4)
        sim.run(HZ)
        self.assertGreater(sim.suspension.roll, 0.005)    # left side up in a left turn


    def test_inner_front_wheel_turns_more_with_ackermann_steering(self):
        sim = simulate(model="ackermann")
        for steer in (20.0, -20.0):
            sim.car.steer_angle = steer
            left, right = front_wheel_angles(sim.car)
            inner, outer = (right, left) if steer > 0 else (left, right)
            self.assertGreater(abs(inner), 20.0)
            self.assertLess(abs(outer), 20.0)
            self.assertGreater(inner * steer, 0)


class CarLimits(unittest.TestCase):
    def test_defaults_and_old_names(self):
        self.assertEqual(read_car_limits({}), LIMITS)
        self.assertEqual(read_car_limits({"speed_max": 7})["max_speed"], 7.0)

    def test_impossible_values_are_repaired(self):
        limits = read_car_limits({"min_speed": 5, "max_speed": -1, "wheelbase": 99, "length": 4, "min_steering_speed_deg_s": 3})
        self.assertEqual((limits["min_speed"], limits["max_speed"]), (-1.0, 5.0))
        self.assertEqual(limits["wheelbase"], 3.6)
        self.assertEqual(limits["min_steering_speed_deg_s"], -1.0)
        self.assertEqual(read_car_limits({"length": "long"}), LIMITS)


if __name__ == "__main__":
    unittest.main()
