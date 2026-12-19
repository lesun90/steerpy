# controller.py
import math

# Speed PID gains
KP_SPEED = 0.30
KI_SPEED = 0.02
KD_SPEED = 0.005

# Steering PID gains
KP_STEER = 0.50
KI_STEER = 0.0005
KD_STEER = 0.0   # see note in steering section - lookahead handles damping instead

# Lookahead index (which trajectory point to steer toward)
LOOKAHEAD = 6

# State (persists between calls)
speed_integral = 0.0
previous_speed_error = 0.0
steer_integral = 0.0
previous_steer_error = 0.0


def clamp(value, low, high):
    return max(low, min(high, value))


def speed_pid(target_speed, current_speed, dt):
    global speed_integral, previous_speed_error

    error = target_speed - current_speed

    speed_integral += error * dt
    speed_integral = clamp(speed_integral, -5.0, 5.0)

    derivative = (error - previous_speed_error) / dt
    previous_speed_error = error

    accel_cmd = KP_SPEED * error + KI_SPEED * speed_integral + KD_SPEED * derivative
    return clamp(accel_cmd, -1.0, 1.0)


def steering_pid(car, trajectory, dt):
    global steer_integral, previous_steer_error

    lookahead_idx = min(LOOKAHEAD, len(trajectory) - 1)
    target_x, target_y, _ = trajectory[lookahead_idx][:3]

    heading_rad = math.radians(car.angle)
    heading_x = math.cos(heading_rad)
    heading_y = math.sin(heading_rad)

    dx = target_x - car.x
    dy = target_y - car.y

    # Positive = target is to the left of the car's heading
    lateral_error = heading_x * dy - heading_y * dx

    steer_integral += lateral_error * dt
    steer_integral = clamp(steer_integral, -10.0, 10.0)

    derivative = (lateral_error - previous_steer_error) / dt
    previous_steer_error = lateral_error

    steer_cmd = KP_STEER * lateral_error + KI_STEER * steer_integral + KD_STEER * derivative
    return clamp(-steer_cmd, -1.0, 1.0)


def controller(car, trajectory):
    if not trajectory:
        return [0.0, 0.0]

    dt = 1.0 / 60.0
    _, _, target_speed = trajectory[0][:3]

    accel_cmd = speed_pid(target_speed, car.speed, dt)
    steer_cmd = steering_pid(car, trajectory, dt)
    return [accel_cmd, steer_cmd]
