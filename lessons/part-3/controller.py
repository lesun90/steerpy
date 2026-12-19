# controller.py
import math
import random

# new random numbers on every run
random.seed()

# how many samples (noisy copies of
# the control sequence) the
# controller imagines, ten times a
# second
SAMPLES = 200
# how much noise each sample gets: up
# to this much more or less pedal and
# wheel
NOISE = 0.5
# whom the weighted average listens
# to: a sample's weight (its vote)
# halves for every TEMPERATURE points
# of cost above the best sample
TEMPERATURE = 5

# how far ahead the controller
# predicts,
# in control steps of 0.1 seconds
HORIZON = 12

# what the controller cares about:
# staying on the planner path,
WEIGHT_LINE = 2
# driving at the right speed,
WEIGHT_SPEED = 2
# and keeping away from obstacles
WEIGHT_CRASH = 30
# meters from the middle of our car
# to a point of an obstacle: room
# for the car's corners (2.5 m away)
# and a bit more
SAFE_DISTANCE = 2.9
# how an obstacle is scored:
# "closer is worse": the nearer the
# car, the bigger the penalty.
# "touch or not": too close costs
# the same, by 1 cm or by 2 m
OBSTACLE_SCORE = "closer is worse"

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
# Straight on, no pedal: the one
# that assumes nothing.
STRAIGHT_ON = [(0.0, 0.0)] * HORIZON
controls = STRAIGHT_ON
# the samples, and the weight (vote)
# of each one
sampled_controls = []
weights = []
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
    # each point (x, y, speed, ...)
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
            if too_close > 0 and OBSTACLE_SCORE == "touch or not":
                # 1 cm too close costs the
                # same as 2 m too close
                total += WEIGHT_CRASH
            elif too_close > 0:
                total += WEIGHT_CRASH * too_close
    return total


def add_noise(controls):
    # a sample: a copy of the controls,
    # every pedal and wheel pushed at
    # random, up to NOISE either way
    sample = []
    for pedal, wheel in controls:
        pedal += random.uniform(-NOISE, NOISE)
        wheel += random.uniform(-NOISE, NOISE)
        sample.append((limit(pedal), limit(wheel)))
    return sample


def weighted_average(sampled_controls, weights):
    # each pedal and wheel of the new
    # controls is the average over all
    # samples, and each sample counts as
    # much as its weight
    total = sum(weights)
    new_controls = []
    for i in range(HORIZON):
        pedal = 0.0
        wheel = 0.0
        for k in range(len(weights)):
            weight = weights[k]
            sample = sampled_controls[k]
            pedal += weight * sample[i][0]
            wheel += weight * sample[i][1]
        new_controls.append((pedal / total, wheel / total))
    return new_controls


def mppi(controls, car, trajectory):
    # 1. sample (shake): SAMPLES noisy
    # copies of the controls
    for i in range(SAMPLES):
        sampled_controls.append(add_noise(controls))
    # 2. cost (taste): imagine each
    # sample, and score it
    costs = []
    for sample in sampled_controls:
        costs.append(cost(sample, car, trajectory))
    # 3. weighted average (blend): the
    # best sample gets a full weight,
    # which halves for every TEMPERATURE
    # points of cost above the best; the
    # weighted average of all samples is
    # the new controls
    best = min(costs)
    for c in costs:
        weights.append(0.5 ** ((c - best) / TEMPERATURE))
    return weighted_average(sampled_controls, weights)


def effective_samples():
    # the effective sample size: how
    # many samples really decide. 1 if
    # one sample has all the weight,
    # SAMPLES if they all count the same
    squares = 0
    for weight in weights:
        squares += weight * weight
    return sum(weights) ** 2 / squares


def limit(value):
    # no pedal or wheel past its end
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


def draw_samples(car):
    # 40 of the samples, as thin blue
    # lines: the bigger a sample's
    # weight, the darker its line. 40
    # show the fan; all 200, drawn 60
    # times a second, would be more work
    # than the weighted average
    for k in range(min(40, len(sampled_controls))):
        sample = sampled_controls[k]
        weight = weights[k]
        # no say at all: pale (0.25), but
        # still there to see; a full
        # weight: fully dark (1.0)
        shade = 0.25 + 0.75 * weight
        draw(sample, car, 0.05, f"rgba(30, 80, 220, {shade})")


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


def controller(car, trajectory):
    # global: controller() changes the
    # controls and frame at the top,
    # which last from call to call
    global controls, frame
    if not trajectory:
        return [0.0, 0.0]

    # SteerPy asks 60 times per second,
    # so one control step is 6 frames.
    # The controller updates its
    # controls on the first of them.
    if frame % 6 == 0:
        sampled_controls.clear()
        weights.clear()
        # start from the last controls, minus
        # the control step already driven. Its
        # last control step is repeated: the
        # next noise will change it anyway
        warm_start_controls = controls[1:] + controls[-1:]
        controls = mppi(warm_start_controls, car, trajectory)
        if frame % 60 == 0:
            print(f"effective samples: {effective_samples():.0f} of {SAMPLES}")
    frame += 1

    draw_samples(car)
    draw(controls, car, 0.3, "orange")
    # 4. drive: the first control step
    return list(controls[0])
