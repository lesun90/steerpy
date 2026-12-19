# controller.py
import math
import random

# how far ahead the controller
# predicts,
# in control steps of 0.1 seconds
HORIZON = 12
# how many control steps to drive
# before thinking again
UPDATE_EVERY = 1

# what the controller cares about:
# staying on the planner path,
WEIGHT_LINE = 2
# driving at the right speed,
WEIGHT_SPEED = 2
# and keeping away from obstacles
WEIGHT_CRASH = 30
# meters from the middle of our car
# to a point of an obstacle
SAFE_DISTANCE = 2.9

# how the controller searches for
# controls:
# "gradient_descent" or "random_sampling"
SEARCH = "gradient_descent"
# random_sampling: how many guesses
SAMPLES = 200
# gradient_descent: strides downhill
ITERATIONS = 8
# how long one stride is, counted over
# all 24 numbers together
STEP_SIZE = 0.3
# how far the foot feels around
NUDGE = 0.05
# begin with the last controls?
WARM_START = True

# the model: what the controller
# knows
# about the car
MAX_STEER = 40   # degrees
ENGINE = 12      # m/s faster per s
FRICTION = 0.16  # speed lost per s
WHEELBASE = 2.8  # meters

# seconds per control step (SteerPy's
# own step is 1/60 s)
PREDICT_DT = 0.1

# the control sequence: a pedal and
# a wheel for each control step.
# Straight on, no pedal: the
# controls that assume nothing.
STRAIGHT_ON = [(0.0, 0.0)] * HORIZON
controls = STRAIGHT_ON
tried_controls = []
frame = 0


def predict(x, y, angle, speed, pedal, wheel):
    # where will the car be one
    # control step later?
    speed += pedal * ENGINE * PREDICT_DT
    speed -= speed * FRICTION * PREDICT_DT
    turn = math.tan(math.radians(wheel * MAX_STEER))
    angle -= speed / WHEELBASE * turn * PREDICT_DT
    x += math.cos(angle) * speed * PREDICT_DT
    y += math.sin(angle) * speed * PREDICT_DT
    return x, y, angle, speed


def cost(controls, car, trajectory):
    # drive the controls in the mind, and
    # add up everything that we do not like.
    # trajectory: the planner path,
    # each (x, y, speed, ...)
    x, y, speed = car.x, car.y, car.speed
    angle = math.radians(car.angle)
    total = 0.0
    nearest = 0
    for pedal, wheel in controls:
        x, y, angle, speed = predict(
            x, y, angle, speed, pedal, wheel)

        # the nearest point of the planner
        # path, looked for from the last
        # one on, and how far from it; no
        # left or right, it gets squared
        nearest = nearest_point(trajectory, nearest, x, y)
        lateral_error = math.dist((x, y), trajectory[nearest][:2])

        speed_error = trajectory[nearest][2] - speed

        total += WEIGHT_LINE * lateral_error ** 2
        total += WEIGHT_SPEED * speed_error ** 2
        for point in car.obstacle_points:
            distance = math.dist((x, y), point)
            too_close = SAFE_DISTANCE - distance
            if too_close > 0:
                total += WEIGHT_CRASH * too_close
    return total


def random_sampling(car, trajectory):
    # try random controls, keep the best
    for i in range(SAMPLES):
        controls = []
        for step in range(HORIZON):
            pedal = random.uniform(-1, 1)
            wheel = random.uniform(-1, 1)
            controls.append((pedal, wheel))
        tried_controls.append(controls)
    return lowest_cost(tried_controls, car, trajectory)


def gradient_descent(controls, car, trajectory):
    # walk downhill: make the controls better,
    # one stride at a time
    for i in range(ITERATIONS):
        tried_controls.append(controls)
        slope = gradient(controls, car, trajectory)
        # shorter strides in later iterations
        size = STEP_SIZE * (1 - i / ITERATIONS)
        controls = gradient_step(controls, slope, size)
    return controls


def gradient(controls, car, trajectory):
    # the slope: nudge each number, see
    # how much the cost changes, and
    # divide by the nudge. One way is
    # enough: if more is worse, less is
    # better. Dividing makes it the same
    # slope whichever way we nudge.
    here = cost(controls, car, trajectory)
    slope = []
    for i in range(len(controls)):
        # a copy with the pedal of control
        # step i nudged, and one with its
        # wheel nudged
        more_pedal = nudged(controls, i, NUDGE, 0.0)
        more_wheel = nudged(controls, i, 0.0, NUDGE)
        pedal_change = cost(more_pedal, car, trajectory) - here
        wheel_change = cost(more_wheel, car, trajectory) - here
        slope.append((pedal_change / NUDGE,
                      wheel_change / NUDGE))
    return slope


def gradient_step(controls, slope, size):
    # move every number against its slope.
    # Dividing by the steepness makes the
    # whole stride `size` long.
    steepness = length_of(slope) + 1e-9
    new_controls = []
    for i in range(len(controls)):
        pedal, wheel = controls[i]
        pedal_slope, wheel_slope = slope[i]
        pedal -= size / steepness * pedal_slope
        wheel -= size / steepness * wheel_slope
        new_controls.append((limit(pedal), limit(wheel)))
    return new_controls


def limit(value):
    return max(-1.0, min(1.0, value))


def draw(controls, car, width, color):
    x, y, speed = car.x, car.y, car.speed
    angle = math.radians(car.angle)
    line = [(x, y)]
    for pedal, wheel in controls:
        x, y, angle, speed = predict(
            x, y, angle, speed, pedal, wheel)
        line.append((x, y))
    drawLine(line, width, color)


# ======================================
# TOOLS: the Python behind the steps.
# You can use these without reading
# them.
# ======================================

def nearest_point(trajectory, start, x, y):
    # the index of the planner path's
    # point nearest to (x, y): from
    # point `start`, walk on while the
    # next point is no farther
    nearest = start
    distance = math.dist((x, y), trajectory[nearest][:2])
    while nearest + 1 < len(trajectory):
        next_distance = math.dist((x, y), trajectory[nearest + 1][:2])
        if next_distance > distance:
            break
        nearest += 1
        distance = next_distance
    return nearest


def lowest_cost(candidates, car, trajectory):
    # the control sequence with the
    # lowest cost (the first of them, if
    # some cost the same)
    best = candidates[0]
    best_cost = cost(best, car, trajectory)
    for controls in candidates[1:]:
        controls_cost = cost(controls, car, trajectory)
        if controls_cost < best_cost:
            best, best_cost = controls, controls_cost
    return best


def nudged(controls, i, pedal_nudge, wheel_nudge):
    # a copy of the controls, with the
    # pedal and wheel of control step i
    # moved by these two nudges
    pedal, wheel = controls[i]
    return (controls[:i] + [(pedal + pedal_nudge, wheel + wheel_nudge)]
            + controls[i + 1:])


def length_of(slope):
    # how steep the slope is, over all
    # its numbers together: the length
    # of the arrow they make (Pythagoras,
    # in 24 directions at once)
    numbers = []
    for pedal_slope, wheel_slope in slope:
        numbers.append(pedal_slope)
        numbers.append(wheel_slope)
    return math.hypot(*numbers)


def shifted(controls, steps):
    # the controls without their first
    # `steps` control steps, and their
    # last control step repeated that
    # many times at the end
    return controls[steps:] + controls[-1:] * steps


def controller(car, trajectory):
    # global: controller() changes the
    # controls and frame at the top,
    # which last from call to call
    global controls, frame
    if not trajectory:
        return [0.0, 0.0]

    # SteerPy asks 60 times per second,
    # so one control step is 6 frames.
    # The controller searches on the
    # first.
    now = frame % (6 * UPDATE_EVERY)
    if now == 0:
        tried_controls.clear()
        if SEARCH == "random_sampling":
            controls = random_sampling(car, trajectory)
        elif WARM_START:
            # last controls, minus the control
            # steps already driven; its last
            # control step is repeated
            warm_start_controls = shifted(controls, UPDATE_EVERY)
            controls = gradient_descent(
                warm_start_controls, car, trajectory)
        else:
            controls = gradient_descent(STRAIGHT_ON, car, trajectory)
    frame += 1
    step = now // 6

    if step == 0:
        for tried in tried_controls[:40]:
            draw(tried, car, 0.1, "gray")
    draw(controls[step:], car, 0.3, "orange")

    return list(controls[step])
