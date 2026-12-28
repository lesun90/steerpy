# SteerPy 1.0 Simulator

SteerPy is a browser-based autonomous driving playground where you can write code, hit run, and watch your car make decisions in real time.

It provides:
- Python files that you edit in the page: `planner.py`, `controller.py`, `world_config.py` and more
- A 3D view of the car, with wheels and springs that follow the ground
- A top view that shows the path, your planner's line and where the car really drove
- A path you can change by dragging points, on smooth or bumpy terrain
- Obstacles that the car can crash into
- Speed and steering plots, LiDAR and other distance sensors, and five vehicle models
- The code of each blog post, one click away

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
- `src/core/`: the simulator itself. `simulation.py` runs it without a browser; the rest is the car, road, sensors, obstacles, terrain, suspension and error reporting
- `src/runtime/`: the Python side of the web page. `bridge.py` takes one JSON request and gives one JSON reply; `world_file.py` writes path and terrain changes into `world_config.py`
- `web/`: the page's styles and scripts (plain ES modules, no build step)
  - `main.js` connects everything, `player.js` keeps the clock, `sim-worker.js` runs Python in a background worker
  - `view3d.js` and `scene3d.js` draw the 3D view, `topview.js` the top view, `follow-view.js` the small one that follows the car, `panels.js` the panels, `big-view.js` is the path editor
- `web/vendor/`: copies of three.js and the IBM Plex Mono font, with their licenses
- `tools/`: desktop utilities (`steerpy_py_ui.py`: native Python viewer with auto-reload, no browser needed)
- `tests/`: see [Tests](#tests)

A new file in `src/` or a renamed one must also be listed in `web/js/python-files.js`. A test checks this.

## Requirements

- A current browser. WebGL is needed only for the 3D view; without it, the top view takes its place.
- To run it locally: any static web server. Opening `index.html` as a file does not work.
- Internet for Python and the code editor, which come from a CDN. To work offline, run `scripts/vendor_web_assets.sh` once to download them.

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

5. Wait until the label in the top left of the 3D view says `Running`. The first visit downloads about 5 MB.
6. Change something in `planner.py` or `controller.py`, press `Run`, and make the car do your bidding.

The desktop viewer `tools/steerpy_py_ui.py` runs the same files from disk and reloads them when you save.

## Main Workflow

1. Edit code in one of the tabs.
2. Press `Run` (or `Ctrl+S`). This applies all changed files at once. The car keeps going from where it is, unless you changed `world_config.py`, which moves it back to the start.
3. Watch the 3D view, the top view and the plots. After a restart, the run before stays as a faint line, so that you can compare the two: where it drove in the top view, and the same seconds since its start on both plots. `Edit path` shows where the car drove, too. `off middle` in the top view says how far the car is from the road's middle, and `max` is the farthest since the start of this run.
4. Repeat fast: tweak, run, observe, improve.

`Ctrl+S` saves your code in this browser, and a track you choose is saved at once. In a lesson, `Run` saves too. `Reset all` puts back the original code, path and settings.

`Ctrl+F` in the editor (or the magnifier above it) searches the open file: `Enter` goes to the next match, `Shift+Enter` to the one before, `Escape` closes the box. Selected text is also marked wherever else it is in the file.

## Files and What They Do

`planner.py`, `controller.py` and `world_config.py` have tabs. The others are under `More`.

- `planner.py`: path/trajectory generation.
- `controller.py`: steering/acceleration command from trajectory.
- `world_config.py`: road, obstacles, crosswalks, side roads, terrain, and optional car initial state.
- `simulate_one_step.py`: main per-step entry point (`simulate_one_step(car, world_model)`). It runs the planner `PLANNER_RATE_HZ` times a second (10) and the controller `CONTROLLER_RATE_HZ` times a second (100); between runs, the controller follows the last plan and the car keeps the last commands.
- `car_config.py`: shared vehicle limits and dimensions.
- The physics model (`src/car_models/*.py`): vehicle dynamics (`step(state, dt)`). Choose one of five in `Settings`.

## Lessons

`?lesson=part-1` opens the code of a blog post and runs it. The page says what to expect and suggests values to try. `Reset to lesson` puts everything back. Changes are kept per lesson and never touch your sandbox code.

A lesson is a folder in `lessons/` named after its id:

- `world_config.py`, `planner.py`, `controller.py`: copied from the post's code blocks. A file that the post does not show is a copy of the sandbox's own.
- `manifest.json`:
  - `title` and `model` (car model)
  - `expect`: one sentence on what the reader will see
  - `edits` (optional): changes to the code that a value cannot say, by name, each with `file`, `find` and `replace`. A post's steps start a run with one (see below).
  - `try` (optional): values for the reader to try. Each has `file`, `name`, `value` and `effect`, and the page shows it as a button. `effect` says what to watch, such as `watch when it leaves the road`, and not the result, so that the reader can guess first. A test checks that the name is in the file.

`?lesson=part-1&embed` is for a frame in another page: it shows only the car and a few plots, and that page starts the runs with messages, which are listed in `web/js/embed.js`. The blog's step-by-step posts use it. Any page can set the lesson's constants to values and apply the lesson's `edits`; only a page of the same site can also send code to run. The frame never changes the reader's saved code. With `&look=bench` the 3D view fills the frame, and the map and the plots float over it as cards. On a phone, a card that the page puts first makes the others fold to their title, until the page shows cards without a first one; a card that the reader folded stays folded. `post-demo/` shows that look with a page around it: http://localhost:8000/post-demo/.

To add one, also put `steerpy_lesson: <id>` in the post's front matter, which shows the "Open in SteerPy" button. In the blog repo, `python3 scripts/check_lessons.py` fails when a lesson and its post differ.

## Shortcuts

- `Ctrl+S` or `Ctrl+Enter` (`Cmd` on a Mac): save and run
- `Space`: pause/resume
- `+` / `-` or the mouse wheel: zoom
- Arrow keys: drive the car, if `Who drives` is set to `Arrow keys` in `Settings`. Otherwise they turn the 3D view when it has the focus.

## Controls

- `Pause`, and `Step` to advance exactly 1/100 s
- `Restart run`: the car goes back to the start and your code stays
- `Chase` / `Side`: where the camera is. Drag to look around.
- `Track`: smooth or bumpy terrain (a few bumps and rocks), a `Scenario` (the lesson's own scenes, or a ready-made path), or `Edit path` to drag the points yourself. The same editor places obstacles: `Add obstacle` puts one in the middle of the view, drag it where you want it, drag the small square at its corner to change its size, `Turn` (or `R`, `Shift+R`) turns it 15°, and `Remove` or `Delete` takes it away. `Add crosswalk` paints one across the road where the road is nearest the middle of the view, as wide as the road; it moves, resizes and turns like an obstacle. `Add car` and `Add pedestrian` put a moving obstacle in the middle of the view, with a route of two points: drag the points, `Add point` adds one after the chosen point, and `Speed here` sets the speed at the chosen point. `Default + obstacles` is the sandbox track with ten obstacles on it. These write to `world_config.py`, so your code and the track always agree.
- Drag the top view to look around, and scroll or pinch to zoom; let go and it comes back to the car, a little ahead of it, and a double click goes back to the usual zoom. The planner's dots are green where it asks the car to speed up and red where it asks it to slow down, as is its strip in the 3D view.
- The button on the top view makes it larger. There you can drag and zoom.
- `Settings`: who drives, simulation speed, physics model, car size and limits, sensors, a random track (sandbox only), and the log

## Export and Import

`More` > `Export` saves the open file to your computer, and `Import` loads a file into it.

## Log

- `car.log("message")` and `print("message")` write to the log.
- Press `Log` next to `Run` to read it, and `Clear` to empty it.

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
- `lidar`: LiDAR beam list (`N` beams; change the number and the range in `Settings`)

Turn on `Show LiDAR in the top view` in `Settings` to see the beams. Your code can read them either way.

### `world_model`

- `frame_id`, `dt`
- `road_data`:
  - `width`, `waypoints`, `path`
- `loop`:
  - `True` for loop tracks
- `obstacles`:
  - list of obstacle dicts with `x`, `y`, `length`, `width`, `heading_deg`
- `moving_obstacles`:
  - list of dicts with `kind` (`"car"` or `"pedestrian"`), `x`, `y`, `length`, `width`, `heading_deg`, `speed`: where each one is now, not where it will go
- methods:
  - `set_runtime(...)`, `set_road_data(...)`, `set_obstacles(...)`, `set_scenario(...)`, `snapshot()`

### `drawLine`

`drawLine(points, width, color)` draws in the top view, until the next step. `points` is a list of `(x, y)`, and `width` is in meters. A line thinner than 0.1 m has no dark edges, so you can draw many of them, such as all the plans that a controller looked at. Lines have round ends, so two points a centimeter apart draw a dot.

`drawLine(points, width, color, panel="SL", axes=("s", "l"))` draws in a plot of its own instead, for points that are not `(x, y)` on the ground: a planner's `(s, l)`, or `(t, s)` for a speed planner. Each point is `(across, up)`, and each axis fits what was drawn, with numbers at round values; it stays put while the lines change a little. The pointer shows the numbers under it. The panel shows under STEERING while code draws into it, with its name as the title; `axes` names its two axes, and the last one given counts. Up to 4 panels, with 500 lines each per step, like the top view.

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
terrain = "bumpy"          # optional; "smooth" if left out

obstacles = [
    (6, 0, 6, 2.5, 25),   # (x, y, length, width, heading_deg)
]
obstacle_type = "tires"   # optional; "crates" if left out. Also "concrete", "plastic", "hay", "drums", "striped"

crosswalks = [            # optional
    (0, -10, 9, 4, 90),   # (x, y, length, width, heading_deg), length across the road
]
side_roads = [            # optional: lines of (x, y) points, as wide as the road
    [(0, -30), (0, 20)],
]

moving_obstacles = [      # optional
    {"kind": "car", "route": [(-15, -12), (15, -12, 3), (15, 8)], "speed": 5},
    {"kind": "pedestrian", "route": [(0, -16), (0, -4)], "trigger_m": 15},
]

car_init = [-15.0, -10.0, 0.0, 0.0, 0.0]  # optional
```

Obstacles are solid and do not move. A car that drives into one stops, or scrapes along it and turns. The page then shows `Hit an obstacle`, and the log has the speed of the impact. A touch slower than 0.3 m/s is logged once in a run, without a speed: `The car touched an obstacle`.

Rocks, cacti and hills stand in the desert around the road, and the car cannot drive through them. They are at least 1 m off the road, and there are none inside a road that is a loop. The top view shows them in pale colors. The car's code is not told about them. The rocks on a bumpy road are small, and the car drives over those.

Crosswalks are only paint: white bars on the road in the top view and the 3D view. Nothing crashes into them, and the car's code does not see them. A pedestrian crosses wherever its route goes. Side roads are only looks too: streets that cross or meet the road, for intersections. The car's code knows only the road; moving obstacles can drive along a side road if their route does.

A moving obstacle follows its `route`, smoothed like the road. Each point is `(x, y)`, `(x, y, speed)` or `(x, y, speed, wait_s)`; the speed changes in a straight line from point to point, and a point without one has the obstacle's `speed` (5 m/s for a car, 1.4 for a pedestrian, if left out). At a point with `wait_s` it stands that many seconds each time it gets there. It stops at the end of its route, unless `"loop": True`; a route of two points that loops goes back and forth between them. Also optional: `length` and `width` (a car is 4.5 × 1.9 m, a pedestrian 0.5 × 0.7), `start_s` (seconds to wait first) and `trigger_m` (wait until the car is this close to the route's first point). It moves the same way on every run. It is solid, like an obstacle, and the LiDAR sees it. Moving obstacles see the car and each other:

- one that would touch the car never pushes it, but waits until it can go on; so does a pedestrian who would walk into another car, and a car that would drive into anyone. One that touches someone already may still move away.
- a car slows down for anyone in its way, the car included, within 10 m along its route (or a pedestrian about to step onto it), stops about 2 m short of them, and speeds up again gently.
- a pedestrian standing at a route point (or at its first point, without `trigger_m`) does not step off while the car, or another moving car, is within 10 m of its way to the next point, as a person at the curb lets a car that is already close go first. One with `trigger_m` steps out when the car comes that close, near or not.
- a car that has waited at a route point (`wait_s`: a stop line) does not go on while the car, or another moving car, is within 20 m of its way to the next point, not counting one behind it. Put the next point past the crossing.

A world file may also name its scenes: `SCENARIOS`, a dict from a name to the scene, and `SCENARIO`, the one in use (`moving_obstacles = SCENARIOS[SCENARIO]`). The `Scenario` menu then lists them, and choosing one writes `SCENARIO` in `world_config.py`. This works for a file you paste or type on the plain page too: after `Run`, the menu lists your file's scenarios, and choosing one changes only `SCENARIO` (and the ground) in it. What `Edit path` or a ready-made path wrote over comes back from your file as you ran it; `Reset` brings back the original file and its tracks. A scene may have its own road too: make each scene a dict, and take its values in lines at the end of the file, such as `waypoints = scene.get("waypoints", waypoints)` (Part 4b does). The editor writes over the last line that sets a name, so what you draw replaces the scene's value.

## Troubleshooting

- Loading does not finish:
  - Check the internet connection. Python and the editor come from a CDN.
- No 3D view:
  - The browser has no WebGL, or `3D view` is off in `Settings`. The top view shows the same run.
- `Stopped: error`:
  - The message under the code gives the file and line. Fix it and press `Run`.
- `Stopped: too slow`:
  - One call took longer than 2 seconds, usually a loop that never ends. SteerPy stopped it and restarted Python. Fix the code and press `Run`.
- `Running at 0.5× speed`:
  - The label also says why. Either your code needs more than 1/100 s per step, or the computer is busy. The results are the same, the run only takes longer.
- `import numpy` or `import cvxpy` takes a few seconds the first time:
  - Packages are downloaded when your code first imports them.
- Car not moving:
  - Check that it is not against an obstacle. `Restart run` puts it back at the start.
  - Check that the run is not paused.
  - Check that `Who drives` is set to `My code` in `Settings`.

## Tests

```bash
python3 -m unittest                                # the simulator and the lessons; no packages needed
cd tests/browser && npm install && npm test        # the page, in Chrome
```

`npm test -- drive lessons` runs only those flows. `CHROME=/path/to/chrome` picks another Chrome, and `SHOTS=folder` saves screenshots.

GitHub runs both on every push and pull request.
