# controller.py
import math

# the pedal
KP_SPEED = 0.1
# KI_SPEED was 0.02 in Part 1. With the pedal
# following the plan by time, 0.02 piles up
# too slowly: on Stop and go the car gets no
# faster than about 4.75 m/s, 4.9 with 0.05
KI_SPEED = 0.05
# the pedal follows the plan by time: the
# speed the plan has SPEED_PREVIEW seconds on
# from where the car is on it. Part 1 took the
# speed at the look-ahead point, some meters
# on. Where a plan ends in a stop, that speed
# is already 0 before the car is there, and it
# would stop those meters too early
SPEED_PREVIEW = 0.5

# the wheel
KP_STEER = 0.5
KD_STEER = 0.0
# how far ahead to aim, in meters along the
# planner path, from the car's foot on it
LOOKAHEAD = 4.0

DT = 1 / 100  # seconds per step

# what the controller remembers
# the pile of "too slow" (for I)
speed_error_sum = 0.0
# the error one step ago (for D)
last_lateral_error = 0.0


def speed_pid(car, target_speed):
    # global: this function changes the
    # speed_error_sum at the top, which lasts
    # from call to call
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
    # how far the point is to the left of the
    # car, in meters;
    # below 0: to the right
    dx = x - car.x
    dy = y - car.y
    angle = math.radians(car.angle)
    return math.cos(angle) * dy - math.sin(angle) * dx


def aim_point(car, trajectory):
    # the look-ahead point: the point of the
    # planner path LOOKAHEAD meters on from
    # the car
    if len(trajectory) < 2:
        return trajectory[0][:3]
    pieces = pieces_of(trajectory)
    # 1. the car's foot on the path: the
    # piece where the path comes nearest to
    # the car
    nearest = nearest_piece(car, pieces)
    # 2. from the foot, walk LOOKAHEAD meters
    # along the path (or to its end, if it
    # ends sooner)
    return walk_along(car, pieces, nearest, LOOKAHEAD)


# ======================================
# TOOLS: the geometry behind aim_point() and
# plan_ahead(). You can use these without
# reading them.
# ======================================

def plan_ahead(car, trajectory, preview):
    # (speed, acceleration) of the plan
    # `preview` seconds after the time at the
    # car's foot on it. A point is (x, y,
    # speed, theta, kappa, s, t); t is
    # math.inf where the plan stands still
    if len(trajectory) < 2:
        return trajectory[0][2], 0.0
    pieces = pieces_of(trajectory)
    nearest = nearest_piece(car, pieces)
    a, b = pieces[nearest]
    t_aim = time_between(a, b, foot(car, a, b)) + preview
    for a, b in pieces[nearest:]:
        if b[6] >= t_aim:
            return speed_and_accel_between(a, b, t_aim)
    # past the plan's end: on at its last
    # speed
    return trajectory[-1][2], 0.0


def time_between(a, b, f):
    # the plan's time f of the way from point
    # a to point b. If it stands still at b:
    # the time at a
    if math.isinf(b[6]):
        return a[6]
    return a[6] + (b[6] - a[6]) * f


def speed_and_accel_between(a, b, t):
    # the speed at time t between points a
    # and b, and the acceleration there (the
    # speed change over the time between
    # them). If it stands still at b: b's
    # speed
    if math.isinf(b[6]) or b[6] <= a[6]:
        return b[2], 0.0
    f = min(1.0, max(0.0, (t - a[6]) / (b[6] - a[6])))
    accel = (b[2] - a[2]) / (b[6] - a[6])
    return a[2] + (b[2] - a[2]) * f, accel


def foot(car, a, b):
    # how far from point a to point b
    # (0 to 1) the spot nearest to the car is
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return 0.0
    f = ((car.x - a[0]) * dx + (car.y - a[1]) * dy) / length2
    return min(1.0, max(0.0, f))


def between(a, b, f):
    # (x, y, speed), f of the way from point
    # a to point b
    return tuple(a[k] + (b[k] - a[k]) * f for k in range(3))


def pieces_of(trajectory):
    # the path's pieces: (point, next point)
    # for each point but the last
    return list(zip(trajectory, trajectory[1:]))


def nearest_piece(car, pieces):
    # the index of the piece that comes
    # nearest to the car
    nearest = 0
    nearest_distance = None
    for i, (a, b) in enumerate(pieces):
        spot = between(a, b, foot(car, a, b))
        distance = math.dist(spot[:2], (car.x, car.y))
        if nearest_distance is None or distance < nearest_distance:
            nearest, nearest_distance = i, distance
    return nearest


def walk_along(car, pieces, nearest, length):
    # the point `length` meters along the
    # pieces from the car's foot on
    # pieces[nearest]. The foot is part of
    # the way along its piece, so the walk
    # starts that far below 0. If the path
    # ends sooner: its last point
    a, b = pieces[nearest]
    walked = -foot(car, a, b) * math.dist(a[:2], b[:2])
    for a, b in pieces[nearest:]:
        step = math.dist(a[:2], b[:2])
        if step > 0 and walked + step >= length:
            return between(a, b, (length - walked) / step)
        walked += step
    return pieces[-1][1][:3]


def controller(car, trajectory):
    if not trajectory:
        # no planner path: touch nothing
        return [0.0, 0.0]

    # the wheel: aim at the point LOOKAHEAD
    # meters on, as in Part 1
    x, y = aim_point(car, trajectory)[:2]
    # show which point we aim at
    drawLine([(car.x, car.y), (x, y)], 0.2, "orange")

    # the pedal: follow the plan by time.
    # What the plan asks SPEED_PREVIEW
    # seconds on: its speed, for the PID, and
    # how hard it speeds up or brakes, pushed
    # straight to the pedal (feedforward)
    target_speed, target_accel = plan_ahead(car, trajectory, SPEED_PREVIEW)
    pedal = speed_pid(car, target_speed) + target_accel / car.max_accel
    # standing still, the brake holds the
    # car: it never pushes it backwards
    if car.speed <= 0 and pedal < 0:
        pedal = 0.0

    return [pedal, steering_pid(car, x, y)]
