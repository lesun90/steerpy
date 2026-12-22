"""Shared test setup: Part 1's files and a quiet simulation."""

import pathlib

from core.simulation import DT, Simulation

HZ = round(1 / DT)          # steps per simulated second

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"

PART1 = {path.name: path.read_text(encoding="utf-8") for path in (FIXTURES / "part1").glob("*.py")}

# a planner that plans nothing, for tests that must see only their own lines and logs
NO_PLANNER = "def planner(car, world_model):\n    return []\n"

STRAIGHT_ROAD = "waypoints = [(0, 0), (50, 0), (100, 0)]\nroad_width = 10.0\nloop = False\n"


def simulate(files=None, **options):
    options.setdefault("on_log", lambda message: None)
    return Simulation(files, **options)


def part1(**changes):
    """Part 1 with extra files replaced, e.g. part1(controller="...")."""
    return simulate({**PART1, **{f"{name}.py": source for name, source in changes.items()}})


def state(sim):
    car = sim.car
    return (car.x, car.y, car.angle, car.speed, car.vx, car.vy, car.steer_angle)
