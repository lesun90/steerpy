def controller(car, trajectory):
    accel_cmd = 0.5   # half throttle
    steer_cmd = 0.2   # slight right
    return [accel_cmd, steer_cmd]
