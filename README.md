# SteerPy 1.0 Simulator

SteerPy is a browser-based autonomous driving playground where you can write code, hit run, and watch your car make decisions in real time.

It provides:
- Python behavior editing (`planner.py`, `controller.py`, `simulate_one_step.py`)
- Configurable vehicle models (`car_models.py`)
- Vehicle limits (`car_config.py`)
- Scenario editing and random generation (`world_config.py`)
- Real-time visualization, sensors (including LiDAR), and console logs

## Why SteerPy Exists

Learning robotics often starts with a setup maze that burns your time and motivation: ROS installs break, dependencies conflict, environments drift, and you can spend days debugging tools before writing a single useful line.

SteerPy cuts straight to the fun part. Open the browser, write Python, press run, and watch the car react immediately.  
The goal is simple: make autonomous driving practice playful, practical, and centered on planners and controllers.

## Source Layout

- `lessons/`: the code of each blog post (see [Lessons](#lessons))
- `src/simulation_apis/`: simulation APIs (`simulate_one_step.py`, `random_world_generator.py`)
- `src/modules/`: behavior modules (`planner/planner.py`, `controller/controller.py`)
- `src/car_models/`: physics model scripts (`kinematic.py`, `bicycle.py`, `ackermann.py`, `drift.py`, `custom.py`)
- `src/sample_config/`: world/config samples (`world_config.py`, `car_config.py`)
- `src/core/`: the simulator itself. `simulation.py` runs it without a browser; the rest is the car, road, sensors, terrain, suspension and error reporting
- `src/runtime/bridge.py`: what the web page calls; one JSON request in, one JSON reply out
- `web/`: the page's styles and scripts (plain ES modules, no build step). `main.js` wires the page, `player.js` keeps the clock, `sim-worker.js` runs Python in a background worker
- `tools/`: desktop utilities (`steerpy_py_ui.py` — native Python viewer with auto-reload, no browser needed)
- `tests/`: run the Python tests from the repo root with `python3 -m unittest` (no packages to install)
- `tests/browser/`: uses the real page in Chrome. `cd tests/browser && npm install && npm test`

A new file in `src/` or a renamed one must also be listed in `web/js/python-files.js`. A test checks this.

## Requirements

- A modern browser (Chrome/Edge/Firefox)
- A local static web server (recommended)
- Internet access is optional, only needed if you want to fetch/update to the latest web assets

## Quick Start

1. Jump straight in and play in your browser:

```text
https://steerpy.withduong.com
```

2. Want a guided path? Follow the series at:

```text
https://work.withduong.com/posts/
```

3. Prefer local mode? Clone this repo, then run:

```bash
python3 -m http.server 8000
```

4. Open:

```text
http://localhost:8000/index.html
```

5. Wait for `Python 3.13.2 is ready` in the in-app console.
6. Tweak `planner.py` and `controller.py`, press run, and make the car do your bidding.

Features:
- Auto-reload on save for:
  - `src/simulation_apis/simulate_one_step.py`
  - `src/modules/planner/planner.py`
  - `src/modules/controller/controller.py`
  - selected `src/car_models/*.py`
  - `src/sample_config/car_config.py`
  - `src/sample_config/world_config.py`
- Simulation panel with `Pause/Resume`, `1 Step`, `Restart`, and `Auto/Manual`.

## Main Workflow

1. Edit code in one of the Python tabs.
2. Apply changes:
   - `Run` in the active tab, or
   - `Ctrl+S` to save and apply active tab.
3. Watch the simulation and logs in the right panel.
4. Repeat fast: tweak, run, observe, improve.

## Tabs and What They Do

- `simulate_one_step.py`: main per-frame entry point (`simulate_one_step(car, world_model)`).
- `planner.py`: path/trajectory generation.
- `controller.py`: steering/acceleration command from trajectory.
- `MODEL` tab (`src/car_models/*.py`): vehicle dynamics model (`step(state, dt)`), with presets.
- `car_config.py`: shared vehicle limits and dimensions.
- `world_config.py`: road, obstacles, and optional car initial state.

## Lessons

`?lesson=part-1` opens the code of a blog post and runs it. The bar at the top says what to expect, links back to the post, and `Reset to lesson` puts everything back. Changes are kept per lesson and never touch your sandbox code.

A lesson is a folder in `lessons/` named after its id:

- `world_config.py`, `planner.py`, `controller.py`: copied from the post's code blocks
- `manifest.json`: `title`, `post` (URL), `model` (car model) and `expect` (one sentence on what the reader will see)

To add one, also put `steerpy_lesson: <id>` in the post's front matter, which shows the "Open in SteerPy" button. In the blog repo, `python3 scripts/check_lessons.py` fails when a lesson and its post differ.

## Run / Apply Shortcuts

- `Ctrl+Enter`: apply `simulate_one_step.py` / `planner.py` / `controller.py`
- `Ctrl+Shift+Enter`: apply `car_models.py`
- `Ctrl+Alt+Shift+Enter`: apply `car_config.py`
- `Ctrl+Alt+Enter`: apply `world_config.py`
- `Ctrl+S` or `Cmd+S`: save + apply current active pane

## Controls (Simulation)

- `Space`: pause/resume
- `1 Step` button: when paused, advances exactly one simulation frame
- `Mode: Auto/Manual` button:
  - `Auto`: Python `simulate_one_step()` drives
  - `Manual`: arrow keys drive car
- `View: Free/Follow` button:
  - `Free`: camera can pan
  - `Follow`: camera tracks car
- Mouse wheel or `+` / `-`: zoom
- Hold left mouse button and drag: pan (in Free view)

## Exports

- `simulate_one_step.py` tab: `💾 Export simulate_one_step.py`
- `planner.py` / `controller.py` tabs: `💾 Export P+C`
- Exports download timestamped `.py` files.

## Console and Logging

- `car.log("message")` prints to simulator console.
- `print("message")` also goes to simulator console.
- Use the `Clear` button to clear logs.

## Python Data Available

### `car`

Common state and limits, including:
- pose/speed: `x`, `y`, `angle`, `speed`
- geometry: `length`, `width`, `wheelbase`
- limits: speed/accel/steering angle/steering speed bounds
- model state: `steer_angle`, `vx`, `vy`, `model`, `control_mode`

Control outputs to write each frame:
- `car.accel_cmd` in `[-1,1]`
- `car.steer_cmd` in `[-1,1]`

### `car.sensors`

- Directional distances (meters, `-1` means clear):
  - `front`, `rear`, `left`, `right`, `front_left`, `front_right`
- `lidar`: LiDAR beam list (`N` beams; runtime-configurable in World Settings via `LiDAR Range` and `LiDAR Beams`)

Turn on `Sensors` in World Settings to see the beams. Your code can read them either way.

### `world_model`

- `frame_id`, `dt`
- `road_data`:
  - `width`, `waypoints`, `path`
- `loop`:
  - `True` for loop tracks
- `obstacles`:
  - list of obstacle dicts with `x`, `y`, `length`, `width`, `heading_deg`
- methods:
  - `set_runtime(...)`, `set_road_data(...)`, `set_obstacles(...)`, `set_scenario(...)`, `snapshot()`

## `world_config.py` Format

Example:

```python
waypoints = [
    (-15, -10),
    (15, -10),
    (15, 10),
    (-15, 10),
]
road_width = 9.0
loop = True

obstacles = [
    (6, 0, 6, 2.5, 25),   # (x, y, length, width, heading_deg)
]

car_init = [-15.0, -10.0, 0.0, 0.0, 0.0]  # optional
```

## Troubleshooting

- App stuck on loading:
  - Ensure internet is available (CDN scripts must load).
- `print()`/logs not visible:
  - Check the bottom console panel.
  - Ensure your `print` outputs include newline (normal `print(...)` does).
- "Your code ran for 2 seconds without finishing":
  - One call took longer than 2 seconds, usually a loop that never ends. SteerPy stopped it and restarted Python. Fix the code and press `Run`.
- `Running at 0.50×` in the status bar:
  - Your code needs more than 1/60 s per step. The results are the same, the run only takes longer.
- `import numpy` or `import cvxpy` takes a few seconds the first time:
  - Packages are downloaded when your code first imports them.
- Car not moving:
  - Ensure simulation is not paused.
  - Ensure control mode is `Auto` when testing Python behavior.
  - Click `Run` after editing code.
