# SteerPy author, 2026.
"""The simulator: one fixed step at a time, with no clock, screen or browser."""

import math
import operator
import pathlib
import random
import sys

from . import collision
from .car import Car
from .config import LIMITS, read_car_limits, read_world
from .draw_lines import normalize_line
from .geometry import Road, rectangle
from .movers import Mover
from .reader_code import ReaderError, entry_point, explain, run_file
from .scenery import CLEAR_M, Scenery
from .sensors import ScannedSensors
from .suspension import GRAVITY, Suspension, front_wheel_angles
from .terrain import Terrain
from .world_model import WorldModel

DT = 1.0 / 100.0

BEHAVIOR_FILES = ("planner.py", "controller.py", "simulate_one_step.py")
MODEL_FILE = "car_models.py"
CAR_MODELS = ("kinematic", "bicycle", "ackermann", "drift", "custom")

STATE = ("x", "y", "angle", "speed", "vx", "vy", "steer_angle")
TILT_TURN_PER_S = 0.5      # how strongly sideways tilt turns the car on bumpy ground
MAX_LINES = 500            # per step, in the top view and in each panel; older lines are dropped
MAX_PANELS = 4             # panels beyond these are not drawn
PARKED_SPEED = 0.05        # below this, a car with no throttle does not roll downhill
NEW_HIT_AFTER_S = 1.0      # contact after a shorter break is still the same hit
NEW_HIT_SPEED = 0.3        # slower contact is leaning on the obstacle: only the first touch of a run is logged

_SRC = pathlib.Path(__file__).resolve().parent.parent
_DEFAULT_PATHS = {
    "planner.py": "modules/planner/planner.py",
    "controller.py": "modules/controller/controller.py",
    "simulate_one_step.py": "simulation_apis/simulate_one_step.py",
    "world_config.py": "sample_config/world_config.py",
    "car_config.py": "sample_config/car_config.py",
}


def source_path(filename, model="kinematic"):
    if filename == MODEL_FILE:
        return _SRC / "car_models" / f"{model}.py"
    return _SRC / _DEFAULT_PATHS[filename]


def default_source(filename, model="kinematic"):
    return source_path(filename, model).read_text(encoding="utf-8")


class Simulation:
    """Runs the reader's files against one car and one world.

    files: {"planner.py": source, ...}. Missing files use the ones shipped in src/.
    """

    def __init__(self, files=None, model="kinematic", on_log=print):
        self.files = {name: default_source(name) for name in _DEFAULT_PATHS}
        self.model = model
        self.on_log = on_log
        self.accel_force = 12.0
        self.friction = 0.16
        self.lidar_beams = 72
        self.lidar_range = 22.0
        self.manual = None            # (accel_cmd, steer_cmd) while the reader drives
        self._config = None
        self.limits = dict(LIMITS)
        files = dict(files or {})
        self.limits = self._read_limits(files.get("car_config.py", self.files["car_config.py"]))
        self.restart(files)

    # ---- applying code

    def restart(self, files=None, model=None):
        """Start over as if the page had just loaded: new car, world and reader state.

        If a file has an error, the running simulation is left as it was.
        """
        files = {**self.files, **(files or {})}
        self._seed_random()
        source = files["world_config.py"]
        config = read_world(run_file("world_config.py", source), source, self._config)
        name = model or self.model
        step = self._load_model(name, files.get(MODEL_FILE))
        behavior = self._load_behavior(files)

        self.files = files
        self._config = config
        self._behavior = behavior
        self.model = name
        self._model = step
        self._build_world(config)
        self._place_car(config)

    def apply_code(self, files):
        """Run new planner, controller or simulate_one_step code. The car stays where it is."""
        files = {**self.files, **files}
        self._behavior = self._load_behavior(files)
        self.files = files

    def apply_world(self, source):
        """Load a world file and put the car at its start."""
        self.restart({"world_config.py": source})

    def apply_car_config(self, source):
        self.set_limits(self._read_limits(source))
        self.files["car_config.py"] = source

    def apply_model(self, name, source=None):
        self._model = self._load_model(name, source)
        self.model = name
        self.files.pop(MODEL_FILE, None)
        if source is not None:
            self.files[MODEL_FILE] = source
        self.car.load_model(*self._model, name)

    def set_limits(self, limits):
        self.limits = read_car_limits(limits, self.limits)
        self._give_limits(self.car)

    # ---- running

    def step(self):
        """Advance exactly 1/100 s. Raises ReaderError and changes nothing if reader code fails."""
        car, world = self.car, self.world_model
        before = dict(vars(car))
        lines, self.lines = self.lines, []
        self._known_before, self._known = self._known, {}
        panels, self.panels = self.panels, {}
        self._sensor_pose = (car.x, car.y, car.angle)
        self.sensors.new_frame()

        world.set_runtime(self.frame + 1, DT)
        world.road_data["path"] = self._path_from_car()
        world.moving_obstacles = [mover.seen() for mover in self.movers]
        self.road.moving = [mover.box for mover in self.movers]
        car.dt = DT
        car.accel_force = self.accel_force
        car.friction = self.friction
        car.accel_cmd = car.steer_cmd = 0.0
        car.control_mode = "auto" if self.manual is None else "manual"
        car._did_simulate_step = False
        try:
            self._behavior["run"](car, self.sensors, world)
            if self.manual is not None:
                # reader code still runs, so its lines show, but the keyboard drives
                for name in STATE:
                    setattr(car, name, before[name])
                car.apply_control(*self.manual)
            if self.manual is not None or not car._did_simulate_step:
                car.simulate_one_step(DT, self.accel_force, self.friction)
            self._check_finite(car)
        except (Exception, SystemExit) as error:
            vars(car).clear()
            vars(car).update(before)
            self.lines = lines
            self.panels = panels
            raise explain(error, self._behavior["files"] | {MODEL_FILE: {}}) from error

        # commands the reader set after stepping are clamped like the model clamps them
        car.apply_control(car.accel_cmd, car.steer_cmd)
        self.frame += 1
        self._move_movers()
        self._stop_at_obstacles(before)
        self._move_over_ground(before)

    def run(self, steps):
        for _ in range(steps):
            self.step()

    @property
    def time(self):
        return self.frame * DT

    @property
    def target_speed(self):
        """The speed asked for at the start of the planner's line, or None if it has no speeds."""
        return next((line["points"][0][2] for line in self.lines if len(line["points"][0]) > 2), None)

    def lidar_scan(self):
        """Beam distances from where the car is now, for drawing."""
        return self._scan((self.car.x, self.car.y, self.car.angle))

    def snapshot(self):
        """Everything a screen needs, as plain numbers and lists."""
        car, springs = self.car, self.suspension
        return {
            "frame": self.frame,
            "time": self.time,
            "x": car.x,
            "y": car.y,
            "heading_deg": car.angle,
            "speed": car.speed,
            "steer_angle_deg": car.steer_angle,
            "front_wheels_deg": front_wheel_angles(car),
            "target_speed": self.target_speed,
            "accel_cmd": car.accel_cmd,
            "steer_cmd": car.steer_cmd,
            "off_middle": self.off_middle,
            "off_middle_max": self.off_middle_max,
            "middle_point": list(self.middle_point),
            "last_contact": self.last_contact,
            "body": {
                "height": springs.height,
                "pitch_deg": math.degrees(springs.pitch),
                "roll_deg": math.degrees(springs.roll),
            },
            "wheel_ground": list(springs.ground),
            "wheel_spin": springs.wheel_spin,
            "lines": self.lines,
            "panels": self.panels,
            "movers": [mover.drawn() for mover in self.movers],
        }

    # ---- internals

    @staticmethod
    def _seed_random():
        # reader code that uses random numbers repeats after a restart
        random.seed(0)
        numpy = sys.modules.get("numpy")
        if numpy is not None:
            numpy.random.seed(0)

    def _read_limits(self, source):
        raw = run_file("car_config.py", source).get("car_config")
        if not isinstance(raw, dict):
            raise ReaderError("car_config.py", None, "car_config.py must define a dict named car_config")
        return read_car_limits(raw, self.limits)

    def _load_behavior(self, files):
        names = {"drawLine": self._draw_line}
        planner = run_file("planner.py", files["planner.py"], names)
        controller = run_file("controller.py", files["controller.py"], names)
        for key, namespace in (("planner", planner), ("controller", controller)):
            if key in namespace:
                names[key] = namespace[key]

        step = run_file("simulate_one_step.py", files["simulate_one_step.py"], names)
        if not callable(step.get("simulate_one_step")):
            self.on_log("simulate_one_step.py does not define simulate_one_step(), so SteerPy's own is used")
            step = run_file("simulate_one_step.py", default_source("simulate_one_step.py"), names)
        return {
            "run": entry_point(step["simulate_one_step"]),
            "files": dict(zip(BEHAVIOR_FILES, (planner, controller, step))),
        }

    @staticmethod
    def _load_model(name, source=None):
        namespace = run_file(MODEL_FILE, default_source(MODEL_FILE, name) if source is None else source)
        step = namespace.get("step")
        if not callable(step):
            raise ReaderError(MODEL_FILE, None, "car_models.py must define step(state, dt)")
        try:
            state = namespace["State"]() if "State" in namespace else None
        except Exception as error:
            raise explain(error, {MODEL_FILE: namespace}) from error
        return step, state

    def _build_world(self, config):
        self.world_model = WorldModel()
        self.world_model.set_scenario(
            {
                "width": config.road_width,
                "sample_distance": config.sample_distance,
                "waypoints": config.waypoints,
            },
            config.obstacles,
            config.loop,
        )
        path = self.world_model.road_data["path"]
        self.road = Road(path, config.road_width, config.loop, self.world_model.obstacles)
        self.terrain = Terrain(self.road, config.terrain, config.side_roads)
        self.scenery = Scenery(self.road, self.terrain)
        self.obstacle_type = config.obstacle_type
        self.crosswalks = config.crosswalks
        self.side_roads = config.side_roads
        self.movers = [Mover(spec) for spec in config.moving_obstacles]
        self.world_model.moving_obstacles = [mover.seen() for mover in self.movers]
        self.road.moving = [mover.box for mover in self.movers]

    def _place_car(self, config):
        car = self.car = Car()
        self._give_limits(car)
        car.load_model(*self._model, self.model)
        car._on_log = self.on_log
        car._on_draw_line = self._draw_line
        self.sensors = car.sensors = ScannedSensors(
            lambda only=None: self._scan(self._sensor_pose, only), lambda: self.lidar_beams)

        (x0, y0), (x1, y1) = config.waypoints[:2]
        start = config.start
        car.x = start.get("x", x0)
        car.y = start.get("y", y0)
        car.angle = start.get("heading_deg", math.degrees(math.atan2(y1 - y0, x1 - x0)))
        car.steer_angle = start.get("steering_deg", 0.0)
        car.speed = max(car.min_speed, min(car.max_speed, start.get("speed", 0.0)))
        car.vx = math.cos(math.radians(car.angle)) * car.speed
        car.vy = math.sin(math.radians(car.angle)) * car.speed

        self.frame = 0
        self.last_contact = None      # time when the car last touched an obstacle
        self.off_middle_max = 0.0     # the largest distance from the road's middle since the start
        self.lines = []
        self.panels = {}
        # lines drawn this step and the step before, with their points: see _points()
        self._known = {}
        self._known_before = {}
        self._sensor_pose = (car.x, car.y, car.angle)
        self.suspension = Suspension()
        self._measure_position()
        self.suspension.settle(car)

    def _give_limits(self, car):
        for name, value in self.limits.items():
            setattr(car, name, value)
        car.speed = max(car.min_speed, min(car.max_speed, car.speed))
        car.steer_angle = max(
            car.min_steering_angle_deg, min(car.max_steering_angle_deg, car.steer_angle)
        )

    def _path_from_car(self):
        """The path, starting at the point nearest the car when the road is a loop."""
        path = self.road.path
        if not self.road.closed:
            return list(path)
        nearest = self.road.nearest_index(self.car.x, self.car.y)
        return path[nearest:] + path[:nearest]

    def _measure_position(self):
        """Update the distance from the road's middle and the ground under the wheels."""
        car = self.car
        self.off_middle, *self.middle_point = self.road.closest_point(car.x, car.y)
        self.off_middle_max = max(self.off_middle_max, self.off_middle)
        reach = math.hypot(car.wheelbase, car.width)
        on_road = self.off_middle + reach < self.terrain.flat_half_width
        self.suspension.read_ground(car, lambda x, y: self.terrain.height(x, y, on_road))

    def _move_movers(self):
        car = self.car
        box = rectangle(car.x, car.y, car.angle, car.length, car.width)
        for mover in self.movers:
            mover.step(self.time, DT, box, self.movers)

    def _stop_at_obstacles(self, before):
        car = self.car
        obstacles = self.road.rectangles + [mover.box for mover in self.movers]
        reach = math.hypot(car.length, car.width) / 2.0
        # off_middle is from the step before; half of CLEAR_M is more than the car moves in one
        if self.off_middle + reach > (self.road.width + CLEAR_M) / 2.0:
            obstacles += self.scenery.near(car.x, car.y, reach)
        impact = collision.resolve(car, (before["x"], before["y"]), obstacles, DT)
        if impact is None:
            return
        last, self.last_contact = self.last_contact, self.time
        if impact > NEW_HIT_SPEED and (last is None or self.time - last > NEW_HIT_AFTER_S):
            self.on_log(f"The car hit an obstacle at {impact:.1f} m/s")
        elif last is None:
            self.on_log("The car touched an obstacle")

    def _move_over_ground(self, before):
        car, springs = self.car, self.suspension
        forward_accel = (car.speed - before["speed"]) / DT
        left_accel = car.speed * math.radians(car.angle - before["angle"]) / DT
        self._measure_position()

        # Only bumpy ground changes the motion. Smooth ground must match the flat car model.
        if self.terrain.bumpy and (abs(car.speed) > PARKED_SPEED or car.accel_cmd):
            downhill = -GRAVITY * springs.slope(car)
            speed = max(car.min_speed, min(car.max_speed, car.speed + downhill * DT))
            heading = math.radians(car.angle)
            car.vx += math.cos(heading) * (speed - car.speed)
            car.vy += math.sin(heading) * (speed - car.speed)
            car.speed = speed
            car.angle -= math.degrees(TILT_TURN_PER_S * springs.tilt(car) * speed * DT)
            forward_accel -= downhill

        springs.step(car, forward_accel, left_accel, DT)

    def _scan(self, pose, only=None):
        return self.road.scan(*pose, self.lidar_beams, self.lidar_range, only)

    def _draw_line(self, line, width=0.12, color="rgba(125,249,255,.95)", panel=None, axes=None):
        """panel: the name of a plot of its own, for points that are not (x, y) on the ground, such as
        (s, l) or (t, s). axes: the names of its axes, across and up."""
        points = self._points(line)
        if len(points) < 2:
            return
        try:
            width = float(width)
        except (TypeError, ValueError):
            width = 0.12
        width = max(0.01, min(3.0, width))
        drawn = {"points": points, "width": width, "color": str(color)}
        if panel is None:
            lines = self.lines
        else:
            name = str(panel)[:24]
            if name not in self.panels and len(self.panels) >= MAX_PANELS:
                return
            plot = self.panels.setdefault(name, {"axes": None, "lines": []})
            if axes is not None:
                plot["axes"] = [str(axis)[:16] for axis in list(axes)[:2]]
            lines = plot["lines"]
        lines.append(drawn)
        if len(lines) > MAX_LINES:
            del lines[0]

    def _points(self, line):
        """normalize_line(line), remembered for a list or tuple of tuples. A planner's lines are drawn
        again on every frame until its next run, as the same objects: while a line holds the very same
        point tuples, which cannot change, its points are the same as before."""
        known = self._known.get(id(line)) or self._known_before.get(id(line))
        if known and known[0] is line and len(line) == len(known[1]) and all(map(operator.is_, line, known[1])):
            self._known[id(line)] = known
            return known[2]
        points = normalize_line(line)
        if type(line) in (list, tuple) and all(type(point) is tuple for point in line):
            self._known[id(line)] = (line, tuple(line), points)
        return points

    @staticmethod
    def _check_finite(car):
        # clamping would turn a NaN command into full throttle and hide the mistake
        bad = [n for n in ("accel_cmd", "steer_cmd", *STATE) if not math.isfinite(getattr(car, n))]
        if bad:
            raise ReaderError(
                "controller.py",
                None,
                f"car.{bad[0]} is infinite or not a number. Check the values that controller() returns.",
            )
