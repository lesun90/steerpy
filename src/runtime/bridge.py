# SteerPy author, 2026.
"""What the web page talks to: one JSON request in, one JSON reply out."""

import json
import time

from core.reader_code import ReaderError
from core.simulation import Simulation
from simulation_apis.random_world_generator import random_world_source

# A slow controller must not hold back a whole batch of steps, so that one
# endless step can be told apart from many slow ones.
STEP_BUDGET_S = 0.04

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
        reply = self._everything()
        if first_error:
            reply["error"] = _describe(first_error)
        return reply

    def on_restart(self, files, model=None):
        self.sim.restart(files, model)
        return self._everything()

    def on_apply_code(self, files):
        self.sim.apply_code(files)
        return self._everything()

    def on_apply_car_config(self, source):
        self.sim.apply_car_config(source)
        return self._everything()

    def on_apply_model(self, model, source):
        self.sim.apply_model(model, source)
        return self._everything()

    def on_settings(self, settings):
        self._set(settings)
        return self._everything()

    def on_random_world(self, settings):
        source, summary = random_world_source(settings)
        return {"source": source, "summary": summary}

    def on_step(self, count, manual=None, lidar=False):
        """Run up to `count` steps and report each one, for the plots."""
        sim = self.sim
        sim.manual = tuple(manual) if manual else None
        samples, error = [], None
        stop_at = time.perf_counter() + STEP_BUDGET_S
        for _ in range(count):
            try:
                sim.step()
            except ReaderError as caught:
                error = _describe(caught)
                break
            car = sim.car
            samples.append([sim.time, car.speed, car.steer_angle, car.x, car.y])
            if time.perf_counter() > stop_at:
                break
        reply = {"samples": samples, "state": self._state(lidar)}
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

    def _everything(self):
        sim = self.sim
        return {
            "state": self._state(),
            "limits": sim.limits,
            "model": sim.model,
            "world": {
                "path": sim.road.path,
                "waypoints": sim.world_model.road_data["waypoints"],
                "width": sim.road.width,
                "closed": sim.road.closed,
                "obstacles": sim.road.obstacles,
                "terrain": sim.terrain.kind,
            },
        }


def _describe(error):
    return {"file": error.filename, "line": error.line, "message": error.message}
