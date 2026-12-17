# controller.py

# 1: full gas, 0: let it roll
# below 0: brake, then go backward
PEDAL = 0.5
# -1: full left, 1: full right
STEER = 0.0


def controller(car, trajectory):
    return [PEDAL, STEER]
