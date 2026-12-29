"""Every lesson must load, and drive the way its post says."""

import json
import math
import pathlib
import re
import unittest
from statistics import mean

from core.simulation import CAR_MODELS
from tests.helpers import HZ, simulate

LESSONS = pathlib.Path(__file__).resolve().parent.parent / "lessons"
FILES = {"world_config.py", "planner.py", "controller.py"}


def lesson(name, **changes):
    files = {path.name: path.read_text(encoding="utf-8") for path in (LESSONS / name).glob("*.py")}
    files = {**files, **changes}
    # a lesson that asks for new random numbers on every run (Part 3) gets the same ones in a test
    files = {file: code.replace("random.seed()", "random.seed(0)") for file, code in files.items()}
    return simulate(files)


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
    for _ in range(round(seconds * HZ)):
        sim.step()
        farthest = max(farthest, sim.off_middle)
    return farthest


class LessonTest(unittest.TestCase):
    def test_every_lesson_is_complete(self):
        for folder in LESSONS.iterdir():
            with self.subTest(folder.name):
                manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
                self.assertEqual(set(manifest) - {"edits"}, {"title", "model", "expect", "try"})
                for edit in manifest.get("edits", {}).values():
                    self.assertEqual(set(edit), {"file", "find", "replace"})
                    self.assertEqual((folder / edit["file"]).read_text(encoding="utf-8").count(edit["find"]), 1)
                self.assertIn(manifest["model"], CAR_MODELS)
                self.assertEqual({path.name for path in folder.glob("*.py")}, FILES)
                self.assertRegex(folder.name, r"^[\w-]+$")

    def test_part_0_leaves_the_road(self):
        sim = lesson("part-0")
        self.assertLess(drive(sim, 6), sim.road.width / 2)
        self.assertAlmostEqual(sim.car.speed, 10.0, delta=0.1)
        self.assertGreater(drive(sim, 1), sim.road.width / 2)

    def test_part_0_drives_with_its_edits(self):
        edits = json.loads((LESSONS / "part-0" / "manifest.json").read_text(encoding="utf-8"))["edits"]

        def edited(name, **values):
            edit = edits[name]
            code = (LESSONS / "part-0" / edit["file"]).read_text(encoding="utf-8").replace(edit["find"], edit["replace"])
            for value, (before, after) in values.items():
                code = code.replace(f"{value} = {before}", f"{value} = {after}")
            return {edit["file"]: code}

        follows = lesson("part-0", **edited("follow the road"))
        self.assertLess(drive(follows, 60), 0.5)
        self.assertAlmostEqual(follows.car.speed, 10.0, delta=0.1)
        obeys = lesson("part-0", **edited("obey the plan"))
        self.assertLess(drive(obeys, 60), 0.5)
        self.assertAlmostEqual(obeys.car.speed, 5.0, delta=0.1)

    def test_part_0_goes_where_the_points_say(self):
        edits = json.loads((LESSONS / "part-0" / "manifest.json").read_text(encoding="utf-8"))["edits"]

        def with_second_point(point):
            planner = (LESSONS / "part-0" / "planner.py").read_text(encoding="utf-8")
            for name in ("the road's planner steps aside", "points by hand"):
                planner = planner.replace(edits[name]["find"], edits[name]["replace"])
            self.assertIn("(30, -2, 5)", planner)
            follow = edits["go from point to point"]
            controller = (LESSONS / "part-0" / "controller.py").read_text(encoding="utf-8").replace(follow["find"], follow["replace"])
            return lesson("part-0", **{"planner.py": planner.replace("(30, -2, 5)", str(point)), "controller.py": controller})

        for x, y, speed in ((30, -2, 5), (30, 3, 5), (30, -2, 1)):
            with self.subTest(point=(x, y, speed)):
                sim = with_second_point((x, y, speed))
                while sim.car.x < x:
                    sim.step()
                self.assertAlmostEqual(sim.car.y, y, delta=1.2)
                self.assertAlmostEqual(sim.car.speed, speed, delta=0.3)
                drive(sim, 12)
                self.assertLess(math.dist((sim.car.x, sim.car.y), (60, 10)), 0.5, "stops at the last point")
                self.assertAlmostEqual(sim.car.speed, 0, delta=0.05)

    def test_part_1_laps_at_5_mps(self):
        sim = lesson("part-1")
        self.assertLess(drive(sim, 80), 1.1)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.1)

    def test_part_1_suggestions_do_what_they_say(self):
        low, high, corners = (suggestion("part-1", number) for number in range(3))
        drive(low, 40)
        self.assertLess(low.car.speed, 4.9)
        top = 0.0
        for _ in range(40 * HZ):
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

    def test_part_0_on_a_round_road(self):
        edits = json.loads((LESSONS / "part-0" / "manifest.json").read_text(encoding="utf-8"))["edits"]

        def circle(*names, model="kinematic", **values):
            """The two fixed numbers of the circle, on the round road, with these edits too."""
            files = {name: (LESSONS / "part-0" / name).read_text(encoding="utf-8") for name in ("controller.py", "world_config.py")}
            for name in ("a round road", *names):
                file, find = edits[name]["file"], edits[name]["find"]
                self.assertEqual(files[file].count(find), 1, name)
                files[file] = files[file].replace(find, edits[name]["replace"])
            code = "\n".join(files.values())
            for name, value in {"STEER": -0.1, **values}.items():
                self.assertIn(f"{name} = ", code)
                for file in files:
                    files[file] = re.sub(rf"^{name} = [^#\n]*", f"{name} = {value}  ", files[file], flags=re.M)
            sim = lesson("part-0", **files)
            if model != "kinematic":
                sim.restart(model=model)
            return sim

        self.assertLess(drive(circle(), 27), 1.5)
        self.assertGreater(drive(circle(model="drift"), 5.6), 6, "the sliding car leaves it")
        self.assertGreater(drive(circle("bumpy ground"), 10), 3.5)
        crates = [(40, 40, 4.5, 2, 90)]
        for brake_at, hits in ((4, True), (6, True), (7, False), (8, False)):
            with self.subTest(BRAKE_AT=brake_at):
                sim = circle("brake for what is ahead", obstacles=crates, BRAKE_AT=brake_at)
                drive(sim, 9)
                self.assertEqual(sim.last_contact is not None, hits)

    def test_part_2_goes_around_the_obstacle(self):
        sim = lesson("part-2")
        self.assertLess(drive(sim, 8), sim.road.width / 2)
        self.assertIsNone(sim.last_contact, "never touches the obstacle")
        self.assertLess(sim.car.x, 0, "past the obstacle at (7, 36)")
        drive(sim, 10)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.3)

    def test_part_2_holds_an_empty_road(self):
        world = (LESSONS / "part-2" / "world_config.py").read_text(encoding="utf-8")
        empty = re.sub(r"^obstacles = .*$", "obstacles = []", world, flags=re.M)
        self.assertNotEqual(empty, world)
        sim = lesson("part-2", **{"world_config.py": empty})
        self.assertLess(drive(sim, 60), 0.5)
        self.assertAlmostEqual(sim.car.speed, 5.0, delta=0.3)

    def test_part_2_suggestions_do_what_they_say(self):
        waits, short, guess = (suggestion("part-2", number) for number in range(3))
        self.assertLess(drive(waits, 10), 0.5)
        self.assertLess(abs(waits.car.speed), 0.2, "waits behind the obstacle")
        self.assertGreater(waits.car.x, 5)

        drive(short, 4)
        self.assertIsNotNone(short.last_contact, "drives into the obstacle")

        turned = []
        for sim in (lesson("part-2"), guess):
            angles = []
            for _ in range(10 * HZ):
                sim.step()
                angles.append(sim.car.steer_angle)
            turned.append(sum(abs(b - a) for a, b in zip(angles, angles[1:])))
        self.assertGreater(turned[1], 3 * turned[0])

    def test_part_3_gets_past_all_three_obstacles(self):
        for score in ("closer is worse", "touch or not"):
            with self.subTest(score):
                controller = (LESSONS / "part-3" / "controller.py").read_text(encoding="utf-8")
                sim = lesson("part-3", **{"controller.py": controller.replace(
                    'OBSTACLE_SCORE = "closer is worse"', f'OBSTACLE_SCORE = "{score}"')})
                self.assertLess(drive(sim, 25), sim.road.width / 2)
                self.assertIsNone(sim.last_contact, "never touches an obstacle")
                self.assertGreater(sim.car.x, 14, "past the third obstacle at (14, -1.8)")
                self.assertLess(sim.car.y, 10, "on the bottom straight or after it")

    def test_part_3_suggestions_do_what_they_say(self):
        still, cold, _ = (suggestion("part-3", number) for number in range(3))
        drive(still, 3)
        self.assertEqual(still.car.speed, 0.0, "no noise, no news: it does not move")

        turned = []
        for sim in (lesson("part-3"), cold):
            angles = []
            for _ in range(10 * HZ):
                sim.step()
                angles.append(sim.car.steer_angle)
            turned.append(sum(abs(b - a) for a, b in zip(angles, angles[1:])))
        self.assertGreater(turned[1], 1.5 * turned[0], "a cold vote saws")

    def test_part_4a_takes_the_narrow_lane(self):
        sim = lesson("part-4a")
        self.assertLess(drive(sim, 20), sim.road.width / 2)
        self.assertIsNone(sim.last_contact, "never touches the divider or the dead end")
        self.assertGreater(sim.car.y, 5, "past the first straight and round the bend")

    def test_part_4a_suggestions_do_what_they_say(self):
        short, late, enough, one, slow = (suggestion("part-4a", number) for number in range(5))
        drive(short, 20)
        self.assertIsNotNone(short.last_contact)
        self.assertLess(short.car.x, 40, "stuck in the dead end")
        self.assertLess(short.car.y, 0, "on the wide lane's side")
        drive(late, 20)
        self.assertLess(late.last_contact, 8, "clips the divider's nose")
        self.assertGreater(late.car.y, 5, "and still gets round")
        drive(enough, 20)
        self.assertIsNone(enough.last_contact, "40 m is just far enough")
        drive(one, 20)
        self.assertIsNotNone(one.last_contact)
        self.assertLess(one.car.x, 20, "stopped at the divider")
        drive(slow, 12)
        self.assertIsNotNone(slow.last_contact, "one join of 50 m changes lanes too late")
        self.assertLess(slow.car.y, 0, "on the wide lane's side")

    def test_part_4a_two_mistakes_in_a_mirrored_trap(self):
        mirrored = [[15, -1, 4.5, 2, 0], [19.5, -1, 4.5, 2, 0], [24, -1, 4.5, 2, 0], [28.5, -1, 4.5, 2, 0], [33, -1, 4.5, 2, 0],
                    [36.25, 3, 4.5, 2, 90]]
        for horizon, buffer, passes in ((20, 2.5, False), (50, 2.5, False), (20, 1, False), (50, 1, True), (100, 1, False)):
            with self.subTest(horizon=horizon, buffer=buffer):
                sim = part_4a(mirrored, PATH_PLANNING_HORIZON=horizon, BOUNDARY_BUFFER=buffer)
                drive(sim, 10)
                self.assertEqual(sim.last_contact is None, passes)

    def test_part_4a_lane_keep(self):
        for weight, widest, last in ((0, 4, 4), (1, 3.7, 0), (20, 2, 0)):
            with self.subTest(weight):
                sim = part_4a([[14, 0.5, 4.5, 2, 0]], WEIGHT_LANE_KEEP=weight)
                self.assertAlmostEqual(drive(sim, 10), widest, delta=0.3)
                self.assertAlmostEqual(sim.off_middle, last, delta=0.3)
                self.assertIsNone(sim.last_contact)

    def test_part_4b_follows_the_car_ahead(self):
        sim = lesson("part-4b")               # SCENARIO = "Stop and go"
        gaps, speeds = follow(sim, 60)
        self.assertIsNone(sim.last_contact)
        self.assertGreater(min(gaps), 3, "keeps a gap, even behind the car ahead when it stops")
        self.assertLess(min(speeds[10 * HZ:]), 1, "slows down to a crawl when the car ahead stops")

    def test_part_4b_stops_for_the_pedestrians(self):
        for number, seconds in ((1, 40), (3, 30)):      # "Crosswalk", "Sudden crossing"
            sim = suggestion("part-4b", number)
            stopped = 0.0
            for _ in range(seconds * HZ):
                sim.step()
                if abs(sim.car.speed) < 0.1:
                    stopped += 1 / HZ
            with self.subTest(number):
                self.assertIsNone(sim.last_contact)
                self.assertGreater(stopped, 2, "stands still while someone is in the lane")
                self.assertGreater(sim.car.x, 45, "and goes on once they are across")

    def test_part_4b_suggestions_do_what_they_say(self):
        blind, close = suggestion("part-4b", 0), suggestion("part-4b", 2)
        follow(blind, 30)
        self.assertIsNotNone(blind.last_contact, "one speed runs into the car ahead")
        gaps, _ = follow(close, 30, moving=2.5)
        self.assertIsNone(close.last_contact)
        default_gaps, _ = follow(lesson("part-4b"), 30, moving=2.5)
        self.assertLess(mean(gaps), mean(default_gaps) - 1.5, "a shorter TIME_GAP follows closer")


def part_4a(obstacles, **values):
    """Part 4a's lesson with these obstacles and these values in its planner."""
    code = {name: (LESSONS / "part-4a" / name).read_text(encoding="utf-8") for name in ("planner.py", "world_config.py")}
    for name, value in values.items():
        code["planner.py"], count = re.subn(rf"^{name} = .*$", f"{name} = {value}", code["planner.py"], flags=re.M)
        assert count == 1, name
    code["world_config.py"] = re.sub(r"^obstacles = \[.*?^\]", f"obstacles = {obstacles}", code["world_config.py"], flags=re.M | re.S)
    return lesson("part-4a", **code)


def follow(sim, seconds, moving=None):
    """Run, and return the gap to the car ahead (meters between their middles, less half of each
    length) and the car's speed, at every step; with moving, only after 10 s and while the car
    ahead drives faster than that (m/s)."""
    gaps, speeds = [], []
    for step in range(round(seconds * HZ)):
        sim.step()
        ahead = sim.movers[0]
        if moving is not None and (step < 10 * HZ or ahead.speed <= moving):
            continue
        gaps.append(math.dist((sim.car.x, sim.car.y), (ahead.x, ahead.y)) - (sim.car.length + ahead.length) / 2)
        speeds.append(sim.car.speed)
    return gaps, speeds


if __name__ == "__main__":
    unittest.main()
