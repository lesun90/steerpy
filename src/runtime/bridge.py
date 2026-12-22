# SteerPy author, 2026.
"""What the web page talks to: one JSON request in, one JSON reply out."""

import json
import time

from core.config import read_world
from core.movers import KINDS as MOVER_KINDS
from core.reader_code import ReaderError, run_file
from core.simulation import Simulation
from runtime import world_file
from simulation_apis.random_world_generator import random_world_source

# A slow controller must not hold back a whole batch of steps, so that one
# endless step can be told apart from many slow ones.
STEP_BUDGET_S = 0.04
GROUND_BUDGET_S = 0.012   # ground heights are sent in parts, between steps

SETTINGS = ("accel_force", "friction", "lidar_beams", "lidar_range")


class Bridge:
    def __init__(self):
        self.sim = None

    def handle(self, request):
        request = json.loads(request)
        action = getattr(self, "on_" + request.pop("type"))
        try:
            return json.dumps(action(**request))
        except ReaderError as error:
            return json.dumps({"error": _describe(error)})

    def on_start(self, files, model, settings):
        """Build the simulation. A file that fails is replaced by SteerPy's own and reported,
        so the reader sees a world and can fix the mistake."""
        files = dict(files)
        first_error = None
        while True:
            try:
                self.sim = Simulation(files, model)
                break
            except ReaderError as error:
                if error.filename not in files:
                    raise
                first_error = first_error or error
                del files[error.filename]
        self._set(settings)
        reply = {**self._car(), "world": self._world()}
        if first_error:
            reply["error"] = _describe(first_error)
        return reply

    def on_restart(self, files, model=None):
        self.sim.restart(files, model)
        return {**self._car(), "world": self._world()}

    def on_apply_code(self, files):
        self.sim.apply_code(files)
        return self._car()

    def on_apply_car_config(self, source):
        self.sim.apply_car_config(source)
        return self._car()

    def on_apply_model(self, model, source):
        self.sim.apply_model(model, source)
        return self._car()

    def on_settings(self, settings):
        self._set(settings)
        return self._car()

    def on_random_world(self, settings):
        source, summary = random_world_source(settings)
        return {"source": source, "summary": summary}

    def on_edit_world(self, source, waypoints=None, terrain=None, obstacles=None, moving_obstacles=None, scenario=None,
                      crosswalks=None):
        """Change only these values in the text of a world file."""
        if scenario is not None:
            source = world_file.with_scenario(source, scenario)
        if waypoints is not None:
            source = world_file.with_path(source, waypoints, self.sim.road.closed)
        if obstacles is not None:
            source = world_file.with_obstacles(source, obstacles)
        if crosswalks is not None:
            source = world_file.with_crosswalks(source, crosswalks)
        if moving_obstacles is not None:
            source = world_file.with_moving_obstacles(source, moving_obstacles)
        if terrain is not None:
            source = world_file.with_terrain(source, terrain)
        return {"source": source}

    def on_track(self, source):
        """The track of a world file. A file with SCENARIOS (a dict) and SCENARIO also names them all."""
        names = run_file("world_config.py", source)
        config = read_world(names, source)
        reply = {
            "waypoints": config.waypoints,
            "obstacles": [list(o.values()) for o in config.obstacles],
            "crosswalks": [list(c.values()) for c in config.crosswalks],
            "moving_obstacles": config.moving_obstacles,
        }
        if isinstance(names.get("SCENARIOS"), dict) and names.get("SCENARIO") in names["SCENARIOS"]:
            reply["scenarios"] = list(names["SCENARIOS"])
            reply["scenario"] = names["SCENARIO"]
        return reply

    def on_preview_path(self, waypoints):
        """The path through these waypoints, and whether the car can steer along it."""
        sim = self.sim
        path = world_file.path_through(waypoints, sim.road.closed)
        return {
            "path": path,
            "tightest_turn": world_file.tightest_turn(path, sim.road.closed),
            "car_turn": world_file.car_turn(sim.limits),
        }

    def on_ground(self, start=0):
        """Ground heights for drawing. Ask again with start=next until next is null."""
        terrain = self.sim.terrain
        reply = {"patches": [], "next": None}
        if start == 0:
            reply["grid"] = terrain.grid()
            reply["features"] = terrain.features()
            reply["scenery"] = self.sim.scenery.drawn()
            self._fine_cells = terrain.fine_cells()
        stop_at = time.perf_counter() + GROUND_BUDGET_S
        for k in range(start, len(self._fine_cells)):
            cell = self._fine_cells[k]
            reply["patches"].append([cell, terrain.patch(cell)])
            if time.perf_counter() > stop_at and k + 1 < len(self._fine_cells):
                reply["next"] = k + 1
                break
        return reply

    def on_step(self, count, manual=None, lidar=False):
        """Run up to `count` steps and report each one, for the plots."""
        sim = self.sim
        sim.manual = tuple(manual) if manual else None
        samples, error = [], None
        started = time.perf_counter()
        for _ in range(count):
            try:
                sim.step()
            except ReaderError as caught:
                error = _describe(caught)
                break
            car = sim.car
            samples.append([sim.time, car.speed, car.steer_angle, sim.target_speed, car.x, car.y, car.angle])
            if time.perf_counter() > started + STEP_BUDGET_S:
                break
        took = time.perf_counter() - started
        reply = {"samples": samples, "step_ms": 1000 * took / max(1, len(samples)), "state": self._state(lidar)}
        if error:
            reply["error"] = error
        return reply

    def _set(self, settings):
        for name in SETTINGS:
            if name in settings:
                setattr(self.sim, name, settings[name])
        if "limits" in settings:
            self.sim.set_limits(settings["limits"])

    def _state(self, lidar=False):
        state = self.sim.snapshot()
        if lidar:
            state["lidar"] = self.sim.lidar_scan()
        return state

    def _car(self):
        return {"state": self._state(), "limits": self.sim.limits, "model": self.sim.model}

    def _world(self):
        road = self.sim.road
        return {
            "path": road.path,
            "waypoints": self.sim.world_model.road_data["waypoints"],
            "width": road.width,
            "closed": road.closed,
            "obstacles": road.obstacles,
            "obstacle_type": self.sim.obstacle_type,
            "crosswalks": self.sim.crosswalks,
            "side_roads": self.sim.side_roads,
            "moving_obstacles": [mover.spec for mover in self.sim.movers],
            "mover_kinds": {kind: dict(zip(("length", "width", "speed"), values)) for kind, values in MOVER_KINDS.items()},
            "terrain": self.sim.terrain.kind,
        }


def _describe(error):
    return {"file": error.filename, "line": error.line, "message": error.message}
