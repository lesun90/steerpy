# controller.py
import math
import random

# new random numbers on every run
random.seed()

# how many shaken copies of the
# control sequence the driver
# imagines, ten times a second
SAMPLES = 200
# how hard each copy is shaken: up to
# this much more or less pedal and wheel
NOISE = 0.5
# whom the vote listens to: a copy's
# vote halves for every TEMPERATURE
# points of cost above the best copy
TEMPERATURE = 5

# how far the driver thinks ahead,
# in control steps of 0.1 seconds
HORIZON = 12

# what the driver cares about:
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

# the model: what the driver knows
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
# the shaken copies (samples), and the
# vote of each one
sampled_controls = []
votes = []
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

        # how far from the nearest point; no
        # left or right, it gets squared
        lateral_error = math.dist((x, y), trajectory[nearest][:2])
        while nearest + 1 < len(trajectory):
            next_point = trajectory[nearest + 1][:2]
            next_error = math.dist((x, y), next_point)
            if next_error > lateral_error:
                break
            nearest += 1
            lateral_error = next_error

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


def shake(controls):
    # a copy of the controls: every pedal and
    # wheel gets a random push, up to
    # NOISE either way
    copy = []
    for pedal, wheel in controls:
        pedal += random.uniform(-NOISE, NOISE)
        wheel += random.uniform(-NOISE, NOISE)
        copy.append((limit(pedal), limit(wheel)))
    return copy


def blend(sampled_controls, votes):
    # the weighted average: each pedal and
    # wheel of the new controls is the average
    # over all copies, and each copy counts
    # as much as its vote
    total = sum(votes)
    new_controls = []
    for i in range(HORIZON):
        pedal = 0.0
        wheel = 0.0
        for vote, copy in zip(votes, sampled_controls):
            pedal += vote * copy[i][0]
            wheel += vote * copy[i][1]
        new_controls.append((pedal / total, wheel / total))
    return new_controls


def mppi(controls, car, trajectory):
    # 1. shake: many copies of the controls
    for i in range(SAMPLES):
        sampled_controls.append(shake(controls))
    # 2. taste: imagine each copy, and
    # score it
    costs = [cost(c, car, trajectory) for c in sampled_controls]
    # 3. blend: the best copy gets a full
    # vote, which halves for every
    # TEMPERATURE points of cost above
    # the best, and the weighted average
    # of all copies is the new controls
    best = min(costs)
    for c in costs:
        votes.append(0.5 ** ((c - best) / TEMPERATURE))
    return blend(sampled_controls, votes)


def effective_samples():
    # how many copies really decide: 1 if
    # one copy has all the vote, SAMPLES
    # if they all count the same
    return sum(votes) ** 2 / sum(v * v for v in votes)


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
    # 40 of the copies, as thin blue lines:
    # the bigger a copy's vote, the
    # darker its line. 40 show the fan;
    # all 200, drawn 60 times a second,
    # would be more work than the vote
    for copy, vote in zip(sampled_controls[:40], votes):
        # no say at all: pale (0.25), but
        # still there to see; a full vote:
        # fully dark (1.0)
        shade = 0.25 + 0.75 * vote
        draw(copy, car, 0.05, f"rgba(30, 80, 220, {shade})")


def controller(car, trajectory):
    global controls, frame
    if not trajectory:
        return [0.0, 0.0]

    # SteerPy asks 60 times per second,
    # so one control step is 6 frames.
    # The driver updates its controls on
    # the first of them.
    if frame % 6 == 0:
        sampled_controls.clear()
        votes.clear()
        # start from the last controls, minus
        # the control step already driven. Its
        # last control step is repeated: the
        # next shake will change it anyway
        warm_start_controls = controls[1:] + controls[-1:]
        controls = mppi(warm_start_controls, car, trajectory)
        if frame % 60 == 0:
            print(f"voters: {effective_samples():.0f} of {SAMPLES}")
    frame += 1

    draw_samples(car)
    draw(controls, car, 0.3, "orange")
    # 4. drive: the first control step
    return list(controls[0])
