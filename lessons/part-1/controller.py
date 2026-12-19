# controller.py
import math

# the pedal
KP_SPEED = 0.1
KI_SPEED = 0.02

# the wheel
KP_STEER = 0.5
KD_STEER = 0.0
# which point to aim at, 0 to 14
LOOKAHEAD = 4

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


def controller(car, trajectory):
    if not trajectory:
        # no planner path: touch nothing
        return [0.0, 0.0]

    # a point is (x, y, speed, ...):
    # PID needs only the first three
    x, y, target_speed = trajectory[LOOKAHEAD][:3]
    # show which point we aim at
    drawLine([(car.x, car.y), (x, y)], 0.2, "orange")

    return [speed_pid(car, target_speed),
            steering_pid(car, x, y)]
