# controller.py
import math
import random

# how far ahead the controller predicts, in
# control steps of 0.1 seconds
HORIZON = 12
# how many control steps to drive before
# thinking again
UPDATE_EVERY = 1

# what the controller cares about:
# staying on the planner path,
WEIGHT_LINE = 2
# driving at the right speed,
WEIGHT_SPEED = 2
# and keeping away from obstacles
WEIGHT_CRASH = 30
# meters from the middle of our car to a
# point of an obstacle
SAFE_DISTANCE = 2.9

# how the controller searches for controls:
# "gradient_descent" or "random_sampling"
SEARCH = "gradient_descent"
# random_sampling: how many guesses
SAMPLES = 200
# gradient_descent: strides downhill
ITERATIONS = 8
# how long the first stride is: no pedal and
# no wheel moves farther than this in it
STEP_SIZE = 0.3
# how far the foot feels around
NUDGE = 0.05
# begin with the last controls?
WARM_START = True

# the model: what the controller knows about
# the car
MAX_STEER = 40   # degrees
ENGINE = 12      # m/s faster per s
FRICTION = 0.16  # speed lost per s
WHEELBASE = 2.8  # meters
# seconds until the car goes where its nose
# points. 0: at once, it never slides
SLIDE = 0

# seconds per control step (SteerPy's own
# step is 1/100 s)
PREDICT_DT = 0.1

# the control sequence: a pedal and a wheel
# for each control step. Straight on, no
# pedal: the controls that assume nothing.
STRAIGHT_ON = [(0.0, 0.0)] * HORIZON
controls = STRAIGHT_ON
tried_controls = []
frame = 0


def predict(x, y, angle, direction, speed, pedal, wheel):
    # where will the car be one
    # control step later?
    # the pedal adds speed, friction eats
    # some of it
    speed += pedal * ENGINE * PREDICT_DT
    speed -= speed * FRICTION * PREDICT_DT
    # the wheel turns the nose
    turn = math.tan(math.radians(wheel * MAX_STEER))
    angle -= speed / WHEELBASE * turn * PREDICT_DT
    # the car goes where its nose points, or,
    # when it slides, a bit later
    lag = SLIDE / (SLIDE + PREDICT_DT)
    direction = angle + lag * (direction - angle)
    x += math.cos(direction) * speed * PREDICT_DT
    y += math.sin(direction) * speed * PREDICT_DT
    return x, y, angle, direction, speed


def cost(controls, car, trajectory):
    # drive the controls in the mind, and add
    # up everything that we do not like.
    # trajectory: the planner path, each
    # (x, y, speed, ...)
    x, y, angle, direction, speed = state_of(car)
    total = 0.0
    nearest = 0
    for pedal, wheel in controls:
        x, y, angle, direction, speed = predict(
            x, y, angle, direction, speed, pedal, wheel)

        # the nearest point of the planner
        # path, looked for from the last one
        # on, and how far from it; no left or
        # right, it gets squared
        nearest = nearest_point(trajectory, nearest, x, y)
        lateral_error = math.dist((x, y), trajectory[nearest][:2])

        speed_error = trajectory[nearest][2] - speed

        # beside the planner path
        total += WEIGHT_LINE * lateral_error ** 2
        # too slow, or too fast
        total += WEIGHT_SPEED * speed_error ** 2
        # too close to an obstacle
        for point in car.obstacle_points:
            distance = math.dist((x, y), point)
            too_close = SAFE_DISTANCE - distance
            if too_close > 0:
                total += WEIGHT_CRASH * too_close
    return total


def random_sampling(car, trajectory):
    # try random controls, keep the best
    for i in range(SAMPLES):
        tried_controls.append(random_controls())
    return lowest_cost(
        tried_controls, car, trajectory)


def gradient_descent(controls, car, trajectory):
    # walk downhill, each stride a bit
    # shorter than the last
    for i in range(ITERATIONS):
        slope = gradient(controls, car, trajectory)
        size = STEP_SIZE * (1 - i / ITERATIONS)
        controls = gradient_step(
            controls, slope, size)
    return controls


def gradient(controls, car, trajectory):
    # the slope: nudge each number, see how
    # much the cost changes, and divide by
    # the nudge. One way is enough: if more
    # is worse, less is better. Dividing
    # makes it the same slope whichever way
    # we nudge.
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
    x, y, angle, direction, speed = state_of(car)
    line = [(x, y)]
    for pedal, wheel in controls:
        x, y, angle, direction, speed = predict(
            x, y, angle, direction, speed, pedal, wheel)
        line.append((x, y))
    drawLine(line, width, color)


# ======================================
# TOOLS: the Python behind the steps. You can
# use these without reading them.
# ======================================

def state_of(car):
    # what predict() starts from: where the
    # car is, where its nose points, which
    # way it goes, and how fast
    angle = math.radians(car.angle)
    direction = angle
    # (a car that hardly moves goes nowhere)
    if car.speed > 0.5:
        going = math.atan2(car.vy, car.vx)
        # the slide: from the nose to the way
        # it goes, the short way round
        slide = math.remainder(going - angle, 2 * math.pi)
        direction = angle + slide
    return car.x, car.y, angle, direction, car.speed


def nearest_point(trajectory, start, x, y):
    # the index of the planner path's point
    # nearest to (x, y): from point `start`,
    # walk on while the next point is no
    # farther
    nearest = start
    distance = math.dist((x, y), trajectory[nearest][:2])
    while nearest + 1 < len(trajectory):
        next_distance = math.dist((x, y), trajectory[nearest + 1][:2])
        if next_distance > distance:
            break
        nearest += 1
        distance = next_distance
    return nearest


def random_controls():
    # any pedal and any wheel, for each
    # control step
    controls = []
    for step in range(HORIZON):
        pedal = random.uniform(-1, 1)
        wheel = random.uniform(-1, 1)
        controls.append((pedal, wheel))
    return controls


def lowest_cost(candidates, car, trajectory):
    # the control sequence with the lowest
    # cost (the first of them, if some cost
    # the same)
    best = candidates[0]
    best_cost = cost(best, car, trajectory)
    for controls in candidates[1:]:
        controls_cost = cost(controls, car, trajectory)
        if controls_cost < best_cost:
            best, best_cost = controls, controls_cost
    return best


def nudged(controls, i, pedal_nudge, wheel_nudge):
    # a copy of the controls, with the pedal
    # and wheel of control step i moved by
    # these two nudges
    pedal, wheel = controls[i]
    return (controls[:i] + [(pedal + pedal_nudge, wheel + wheel_nudge)]
            + controls[i + 1:])


def length_of(slope):
    # how steep the slope is, over all pedals
    # and wheels together: square each, add
    # them up, and take the square root
    numbers = []
    for pedal_slope, wheel_slope in slope:
        numbers.append(pedal_slope)
        numbers.append(wheel_slope)
    return math.hypot(*numbers)


def shifted(controls, steps):
    # the controls without their first
    # `steps` control steps, and their last
    # control step repeated that many times
    # at the end
    return controls[steps:] + controls[-1:] * steps


def controller(car, trajectory):
    # global: controller() changes the
    # controls and frame at the top, which
    # last from call to call
    global controls, frame
    if not trajectory:
        return [0.0, 0.0]

    # SteerPy asks 100 times per second, so
    # one control step is 10 frames. The
    # controller searches on the first.
    now = frame % (10 * UPDATE_EVERY)
    if now == 0:
        tried_controls.clear()
        if SEARCH == "random_sampling":
            controls = random_sampling(car, trajectory)
        elif WARM_START:
            # last controls, minus the
            # control steps already driven;
            # its last control step is
            # repeated
            warm_start_controls = shifted(controls, UPDATE_EVERY)
            controls = gradient_descent(
                warm_start_controls, car, trajectory)
        else:
            controls = gradient_descent(STRAIGHT_ON, car, trajectory)
    frame += 1
    step = now // 10

    if step == 0:
        for tried in tried_controls[:40]:
            draw(tried, car, 0.1, "gray")
    draw(controls[step:], car, 0.3, "orange")

    return list(controls[step])
