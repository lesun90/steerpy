# controller.py
import math
import random
from collections import namedtuple

# ---- Predictive model parameters (must match your car_config.py) ----
WHEELBASE   = 2.8     # axle-to-axle distance in meters
ACCEL_FORCE = 12.0    # peak acceleration at accel_cmd = 1.0 (m/s^2)
FRICTION    = 0.16    # speed decay coefficient per second
STEER       = 40.0    # max front-wheel angle (deg); steer_cmd * STEER = wheel angle

# DT_MPC: time step used inside the predictive model.
# At 8 m/s: DT_MPC=0.1 -> each step ~0.8 m, HORIZON=12 -> ~9.6 m of lookahead.
# If set to 1/60 (real frame time): each step = 0.13 m, HORIZON=12 -> only 1.6 m.
DT_MPC = 0.1

# ---- MPC settings ----
HORIZON   = 12    # how many steps to simulate forward

# Random shooting
N_SAMPLES = 200   # candidate sequences per frame

# Gradient descent
OPT_ITERS = 8     # gradient steps per frame
OPT_EPS   = 0.05  # finite difference perturbation size
OPT_STEP  = 0.3   # normalized gradient step size

# Switch: False = random shooting, True = gradient descent
USE_OPTIMIZER = True

# ---- Cost weights ----
W_LAT    = 10.0   # lateral deviation from lane center
W_SPEED  = 2.0    # speed error
W_STEER  = 0.05   # steering magnitude
W_DSTEER = 0.5    # steering rate: penalizes (steer[k] - steer[k-1])^2
W_CORNER = 0.3    # lateral g-force: penalizes speed^2 * steer^2 (fast cornering)

# ---- Module state ----
_opt_start = None   # warm start for gradient descent

CarState = namedtuple("CarState", ["x", "y", "heading", "speed", "steer_deg"])

def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def model(state, accel_cmd, steer_cmd):
    """One bicycle-model step at DT_MPC seconds. Returns a new CarState."""
    x, y, heading, speed, steer_deg = state
    steer_deg = steer_cmd * STEER

    speed += accel_cmd * ACCEL_FORCE * DT_MPC
    speed *= (1.0 - FRICTION * DT_MPC)
    speed  = clamp(speed, -12.0, 36.0)

    yaw_rate = (speed / WHEELBASE) * math.tan(-math.radians(steer_deg))
    heading += math.degrees(yaw_rate * DT_MPC)

    rad = math.radians(heading)
    x  += math.cos(rad) * speed * DT_MPC
    y  += math.sin(rad) * speed * DT_MPC

    return CarState(x, y, heading, speed, steer_deg)


def rollout(init, controls, trajectory):
    """Simulate a control sequence from init. Returns total accumulated cost."""
    state      = init
    cost       = 0.0
    n          = len(trajectory)
    ref_idx    = 1
    prev_steer = state.steer_deg / STEER   # normalize to [-1, 1] command space

    for accel_cmd, steer_cmd in controls:
        state = model(state, accel_cmd, steer_cmd)

        # Advance ref_idx to the closest trajectory point ahead of the car.
        # Needed because DT_MPC > DT: each planning step skips several path points.
        while ref_idx + 1 < n:
            d_cur  = (trajectory[ref_idx][0]     - state.x) ** 2 + (trajectory[ref_idx][1]     - state.y) ** 2
            d_next = (trajectory[ref_idx + 1][0] - state.x) ** 2 + (trajectory[ref_idx + 1][1] - state.y) ** 2
            if d_next < d_cur:
                ref_idx += 1
            else:
                break
        tx, ty, t_speed = trajectory[ref_idx]

        # Lateral error: cross product of heading and displacement
        dx, dy  = tx - state.x, ty - state.y
        rad     = math.radians(state.heading)
        hx, hy  = math.cos(rad), math.sin(rad)
        lat_err = hx * dy - hy * dx

        cost += W_LAT    * lat_err ** 2
        cost += W_SPEED  * (t_speed - state.speed) ** 2
        cost += W_STEER  * steer_cmd ** 2
        cost += W_DSTEER * (steer_cmd - prev_steer) ** 2
        cost += W_CORNER * state.speed ** 2 * steer_cmd ** 2
        prev_steer = steer_cmd

    return cost


def mpc_step_random(init, trajectory):
    """Random shooting: try N_SAMPLES random sequences, return the best first action."""
    best_cost = float("inf")
    best_seq  = [(0.0, 0.0)] * HORIZON

    for _ in range(N_SAMPLES):
        seq = [
            (random.uniform(-1.0, 1.0),
             random.uniform(-1.0, 1.0))
            for _ in range(HORIZON)
        ]
        cost = rollout(init, seq, trajectory)
        if cost < best_cost:
            best_cost = cost
            best_seq  = seq

    return best_seq[0]


def fd_gradient(init, controls, trajectory):
    """Finite-difference gradient of rollout cost w.r.t. every control variable."""
    controls  = list(controls)
    base_cost = rollout(init, controls, trajectory)
    grads     = []

    for k in range(len(controls)):
        accel, steer = controls[k]

        controls[k] = (clamp(accel + OPT_EPS, -1.0, 1.0), steer)
        grad_accel   = (rollout(init, controls, trajectory) - base_cost) / OPT_EPS
        controls[k]  = (accel, steer)

        controls[k] = (accel, clamp(steer + OPT_EPS, -1.0, 1.0))
        grad_steer   = (rollout(init, controls, trajectory) - base_cost) / OPT_EPS
        controls[k]  = (accel, steer)

        grads.append((grad_accel, grad_steer))

    return grads


def mpc_step_opt(init, trajectory):
    """Gradient descent: improve a control sequence."""
    global _opt_start

    if _opt_start is None or len(_opt_start) != HORIZON:
        controls = [(0.0, 0.0)] * HORIZON
    else:
        # Warm start: shift last solution forward by one step
        controls = list(_opt_start[1:]) + [(0.0, 0.0)]

    for _ in range(OPT_ITERS):
        grads      = fd_gradient(init, controls, trajectory)
        total_norm = sum(ga ** 2 + gs ** 2 for ga, gs in grads) ** 0.5 + 1e-9
        controls   = [
            (clamp(a - OPT_STEP * ga / total_norm, -1.0, 1.0),
             clamp(s - OPT_STEP * gs / total_norm, -1.0, 1.0))
            for (a, s), (ga, gs) in zip(controls, grads)
        ]

    _opt_start = controls
    return controls[0]


def controller(car, trajectory):
    if not trajectory:
        return [0.0, 0.0]

    init = CarState(car.x, car.y, car.angle, car.speed, car.steer_angle)

    if USE_OPTIMIZER:
        accel_cmd, steer_cmd = mpc_step_opt(init, trajectory)
    else:
        accel_cmd, steer_cmd = mpc_step_random(init, trajectory)

    return [accel_cmd, steer_cmd]
