# controller.py
import math

# the pedal
KP_SPEED = 0.1
KI_SPEED = 0.02

# the wheel
KP_STEER = 0.5
KD_STEER = 0.0
# which dot to aim at, 0 to 14
LOOKAHEAD = 4

DT = 1 / 60  # seconds per step

# what the driver remembers
too_slow_sum = 0.0
last_left = 0.0


def pedal(car, target_speed):
    global too_slow_sum
    too_slow = target_speed - car.speed
    too_slow_sum += too_slow * DT

    p = KP_SPEED * too_slow
    i = KI_SPEED * too_slow_sum
    return p + i


def wheel(car, x, y):
    global last_left
    left = how_far_left(car, x, y)
    change = (left - last_left) / DT
    last_left = left

    p = KP_STEER * left
    d = KD_STEER * change
    # a minus turns the wheel left
    return -(p + d)


def how_far_left(car, x, y):
    # meters to the left of the car,
    # below 0: to the right
    dx = x - car.x
    dy = y - car.y
    angle = math.radians(car.angle)
    return math.cos(angle) * dy - math.sin(angle) * dx


def controller(car, trajectory):
    if not trajectory:
        # no dots: touch nothing
        return [0.0, 0.0]

    # a dot is (x, y, speed)
    x, y, target_speed = trajectory[LOOKAHEAD]
    # show which dot we aim at
    drawLine([(car.x, car.y), (x, y)], 0.2, "orange")

    return [pedal(car, target_speed), wheel(car, x, y)]
