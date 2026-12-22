# SteerPy author, 2026.

# simulate_one_step.py
# simulate_one_step(car, world_model) — called every frame (100 times a second)
# Requires planner(...) from planner.py and controller(...) from controller.py
#
# The planner and the controller run side by side, each at its own rate,
# as in a real car. Between two runs, the controller follows the planner's
# last plan, and the car keeps the controller's last commands.
#
# Available state:
#   car.x, car.y, car.angle, car.speed
#   car.length, car.width, car.wheelbase
#   car.min_speed, car.max_speed
#   car.min_accel, car.max_accel
#   car.min_steering_angle_deg, car.max_steering_angle_deg
#   car.min_steering_speed_deg_s, car.max_steering_speed_deg_s
#   car.steer_angle, car.vx, car.vy, car.model, car.control_mode
#
# Sensors (meters, -1 = clear):
#   car.sensors.front, car.sensors.rear, car.sensors.left, car.sensors.right
#   car.sensors.front_left, car.sensors.front_right
#   car.sensors.lidar  # N-beam list (N is runtime-configurable; index 0 = front, increasing CCW)
#
# World model:
#   world_model.frame_id, world_model.dt
#   world_model.road_data with:
#       width, sample_distance, waypoints, path
#   world_model.loop is True for loop tracks
#   world_model.obstacles list of:
#       {x, y, length, width, heading_deg}
#   world_model.moving_obstacles list of:
#       {kind, x, y, length, width, heading_deg, speed}
#       where each one is now; kind is "car" or "pedestrian"
#
# Control API (write once per frame):
#   car.accel_cmd = -1..1
#   car.steer_cmd = -1..1
#   car.simulate_one_step()  # optional: run model step immediately in Python
#
# Helpers:
#   car.log(msg), print(msg), drawLine(line, width, color)
#   drawLine(line, width, color, panel="SL", axes=("s", "l")): in a plot of its own

# how many times a second each one runs; at most 100, one run per frame
PLANNER_RATE_HZ = 10
CONTROLLER_RATE_HZ = 100

# what each one gave last time, and what it drew
trajectory = []
planner_drawings = []
commands = [0.0, 0.0]
controller_drawings = []


def simulate_one_step(car, world_model):
    global trajectory, planner_drawings, commands, controller_drawings
    frame = world_model.frame_id
    if runs_now(PLANNER_RATE_HZ, frame, world_model.dt):
        trajectory, planner_drawings = keep_drawings(planner, car, world_model)
    if runs_now(CONTROLLER_RATE_HZ, frame, world_model.dt):
        commands, controller_drawings = keep_drawings(controller, car, trajectory)

    # lines last one frame, so they are drawn again on every frame
    redraw(planner_drawings)
    drawLine(trajectory, 0.08, "rgba(125,249,255,.9)")
    redraw(controller_drawings)

    accel_cmd, steer_cmd = commands
    car.accel_cmd = accel_cmd
    car.steer_cmd = steer_cmd
    car.simulate_one_step()

    if frame % 200 == 0 and trajectory:
        car.log(f"planner pts={len(trajectory)} accel_cmd={accel_cmd:.2f} steer_cmd={steer_cmd:.2f}")


def runs_now(rate_hz, frame, dt):
    # the first frame, then every 1 / rate_hz seconds
    frames_between = max(1, round(1 / (rate_hz * dt)))
    return (frame - 1) % frames_between == 0


def keep_drawings(function, car, *args):
    # run the planner or the controller, and keep what it draws with
    # drawLine() or car.drawLine(), to draw it again until its next run
    drawings = []

    def record(*line, **style):
        drawings.append((line, style))

    function.__globals__["drawLine"] = car.drawLine = record
    try:
        return function(car, *args), drawings
    finally:
        function.__globals__["drawLine"] = drawLine
        del car.drawLine


def redraw(drawings):
    for line, style in drawings:
        drawLine(*line, **style)
