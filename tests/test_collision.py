import math
import random
import unittest

from core import collision
from core.simulation import CAR_MODELS
from core.geometry import rectangle
from tests.helpers import HZ, NO_PLANNER, simulate

ROAD = "waypoints = [(0, 0), (200, 0)]\nroad_width = 10\nloop = False\n"


def drive_into(obstacle, start="[0, 0, 0]", model="kinematic", log=None):
    world = ROAD + f"obstacles = [{obstacle}]\ncar_init = {start}\n"
    sim = simulate({"world_config.py": world, "planner.py": NO_PLANNER}, model=model)
    if log is not None:
        sim.on_log = sim.car._on_log = log.append
    sim.manual = (1.0, 0.0)
    return sim


def overlap(sim):
    """How deep the car is inside an obstacle."""
    car = sim.car
    box = rectangle(car.x, car.y, car.angle, car.length, car.width)
    return max((c[2] for o in sim.road.rectangles if (c := collision._contact(box, o))), default=0.0)


class Collision(unittest.TestCase):
    def test_car_stops_at_an_obstacle(self):
        log = []
        sim = drive_into((20, 0, 4, 2, 0), log=log)
        sim.run(5 * HZ)
        self.assertAlmostEqual(sim.car.x + sim.car.length / 2, 18.0, places=3)
        self.assertAlmostEqual(sim.car.speed, 0.0, places=6)
        self.assertAlmostEqual(sim.last_contact, sim.time)
        self.assertEqual(len(log), 1, log)
        self.assertRegex(log[0], r"^The car hit an obstacle at \d+\.\d m/s$")

    def test_the_first_touch_is_logged_however_soft_it_is(self):
        log = []
        sim = drive_into((20, 0, 4, 2, 0), log=log)
        sim.manual = (0.0, 0.0)
        while sim.last_contact is None:         # creep up to it, nearly without speed
            sim.car.speed, sim.car.vx, sim.car.vy = 0.2, 0.2, 0.0
            sim.step()
        for _ in range(3 * HZ):                 # leaning on it is no news
            sim.car.speed, sim.car.vx, sim.car.vy = 0.2, 0.2, 0.0
            sim.step()
        self.assertEqual(log, ["The car touched an obstacle"])

    def test_car_can_back_away(self):
        sim = drive_into((20, 0, 4, 2, 0))
        sim.run(5 * HZ)
        sim.manual = (-1.0, 0.0)
        sim.run(HZ)
        self.assertLess(sim.car.x + sim.car.length / 2, 17.0)
        self.assertGreater(sim.time - sim.last_contact, 0.9)

    def test_a_scrape_turns_the_car_and_keeps_most_of_its_speed(self):
        sim = drive_into((30, 1.9, 50, 2, 0), start="[0, -0.8, 5]")
        while sim.last_contact is None:
            before = sim.car.speed
            sim.step()
        self.assertGreater(sim.car.speed, 0.8 * before)
        x = sim.car.x
        sim.run(HZ)
        self.assertLess(sim.car.angle, 5.0)
        self.assertGreater(sim.car.x, x + 5.0)

    def test_a_hit_off_center_swings_the_car(self):
        sim = drive_into((20, 1.5, 2, 2, 0))
        sim.run(4 * HZ)
        self.assertGreater(sim.car.angle, 1.0, "the left corner is stopped, so the car swings left")

    def test_every_car_model_stays_outside_at_any_angle(self):
        choose = random.Random(3)
        for model in CAR_MODELS:
            for _ in range(8):
                angle, side = choose.uniform(0, 180), choose.uniform(-1.5, 1.5)
                with self.subTest(model=model, angle=angle, side=side):
                    sim = drive_into((9, side, 2.5, 1.2, angle), model=model)
                    for step in range(4 * HZ):
                        sim.manual = (1.0, 0.0 if sim.last_contact is None else math.sin(step / 40))
                        sim.step()
                        self.assertLess(overlap(sim), 0.01)
                    self.assertIsNotNone(sim.last_contact)

    def test_nothing_changes_without_contact(self):
        near = drive_into((20, 3.0, 4, 2, 0))        # 1 m to the side
        free = drive_into((150, 3.0, 4, 2, 0))
        near.run(5 * HZ)
        free.run(5 * HZ)
        self.assertIsNone(near.last_contact)
        self.assertEqual((near.car.x, near.car.y, near.car.speed), (free.car.x, free.car.y, free.car.speed))

    def test_a_car_that_starts_inside_an_obstacle_is_pushed_out(self):
        sim = drive_into((1, 0.5, 2, 2, 30))
        sim.run(2)
        self.assertLess(overlap(sim), 0.01)

    def test_every_car_model_stays_outside_a_circle(self):
        choose = random.Random(4)
        for model in CAR_MODELS:
            for _ in range(4):
                circle = (9, choose.uniform(-1.5, 1.5), choose.uniform(0.3, 3.0))
                with self.subTest(model=model, circle=circle):
                    sim = drive_into((150, 0, 1, 1, 0), model=model)
                    sim.road.rectangles.append(circle)
                    for step in range(4 * HZ):
                        sim.manual = (1.0, 0.0 if sim.last_contact is None else math.sin(step / 40))
                        sim.step()
                        self.assertLess(overlap(sim), 0.01)
                    self.assertIsNotNone(sim.last_contact)

    def test_a_car_that_starts_on_a_circle_is_pushed_out(self):
        for x, y in ((0.3, 0.2), (-1.9, 0.0), (0.0, 0.0)):
            sim = drive_into((150, 0, 1, 1, 0))
            sim.road.rectangles.append((x, y, 0.5))
            sim.run(2)
            self.assertLess(overlap(sim), 0.01)

    def test_the_body_does_not_flip(self):
        sim = drive_into((60, 0, 4, 2, 0))
        tilt = 0.0
        for _ in range(15 * HZ):
            sim.step()
            tilt = max(tilt, abs(math.degrees(sim.suspension.pitch)))
        self.assertGreater(tilt, 1.0, "a hit can be seen")
        self.assertLess(tilt, 12.0)


if __name__ == "__main__":
    unittest.main()
