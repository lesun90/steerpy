# controller.py
import math

# the pedal
KP_SPEED = 0.1
KI_SPEED = 0.02

# the wheel
KP_STEER = 0.5
KD_STEER = 0.0
# how far ahead to aim, in meters
# along the planner path, from the
# car's foot on it
LOOKAHEAD = 4.0

DT = 1 / 60  # seconds per step

# what the driver remembers
# the pile of "too slow" (for I)
speed_error_sum = 0.0
# the error one step ago (for D)
last_lateral_error = 0.0


def speed_pid(car, target_speed):
    global speed_error_sum
    # how much too slow
    speed_error = target_speed - car.speed
    speed_error_sum += speed_error * DT

    p = KP_SPEED * speed_error
    i = KI_SPEED * speed_error_sum
    return p + i


def steering_pid(car, x, y):
    global last_lateral_error
    error = lateral_error(car, x, y)
    # how fast the error changes
    error_rate = (error - last_lateral_error) / DT
    last_lateral_error = error

    p = KP_STEER * error
    d = KD_STEER * error_rate
    # a minus turns the wheel left
    return -(p + d)


def lateral_error(car, x, y):
    # how far the point is to the left
    # of the car, in meters;
    # below 0: to the right
    dx = x - car.x
    dy = y - car.y
    angle = math.radians(car.angle)
    return math.cos(angle) * dy - math.sin(angle) * dx


def foot(car, a, b):
    # how far from point a to point b
    # (0 to 1) the spot nearest to the
    # car is
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return 0.0
    f = ((car.x - a[0]) * dx + (car.y - a[1]) * dy) / length2
    return min(1.0, max(0.0, f))


def between(a, b, f):
    # (x, y, speed), f of the way from
    # point a to point b
    return tuple(a[k] + (b[k] - a[k]) * f for k in range(3))


def aim_point(car, trajectory):
    # the point of the planner path
    # LOOKAHEAD meters on from the car:
    # from the car's foot on the path
    # (the spot of the path nearest to
    # the car), then along the path
    if len(trajectory) < 2:
        return trajectory[0][:3]
    pairs = list(zip(trajectory, trajectory[1:]))
    i = min(range(len(pairs)), key=lambda i: math.dist(
        between(*pairs[i], foot(car, *pairs[i]))[:2], (car.x, car.y)))
    a, b = pairs[i]
    walked = -foot(car, a, b) * math.dist(a[:2], b[:2])
    for a, b in pairs[i:]:
        step = math.dist(a[:2], b[:2])
        if step > 0 and walked + step >= LOOKAHEAD:
            return between(a, b, (LOOKAHEAD - walked) / step)
        walked += step
    # the path ends sooner: its last point
    return trajectory[-1][:3]


def controller(car, trajectory):
    if not trajectory:
        # no planner path: touch nothing
        return [0.0, 0.0]

    # a point is (x, y, speed, ...):
    # PID needs only the first three
    x, y, target_speed = aim_point(car, trajectory)
    # show which point we aim at
    drawLine([(car.x, car.y), (x, y)], 0.2, "orange")

    return [speed_pid(car, target_speed),
            steering_pid(car, x, y)]
