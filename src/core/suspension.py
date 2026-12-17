# SteerPy author, 2026.
"""Body and wheel motion over the ground. For display: it never feeds back into the car's path."""

import math

GRAVITY = 9.81
WHEEL_RADIUS_M = 0.42
TRACK_PER_WIDTH = 0.43     # wheel center to car center line, as a share of car width
TIRE_REACH_M = 0.22        # a tire touches bumps slightly ahead of and behind its center
TIRE_DROP_M = 0.06

SPRING = 24.0
DAMPER = 1.9
PITCH_INERTIA = 1.5
ROLL_INERTIA = 0.55
SUBSTEPS = 4
MAX_ACCEL = 40.0           # hitting an obstacle stops the car in one step; the springs need a limit


def front_wheel_angles(car):
    """Steering of the left and right front wheels in degrees. Positive turns right, like steer_angle."""
    steer = car.steer_angle
    if car.model != "ackermann" or abs(steer) < 0.05:
        return [steer, steer]
    # the inner wheel follows a tighter circle than the outer one
    radius = car.wheelbase / math.tan(math.radians(abs(steer)))
    half_track = car.width * TRACK_PER_WIDTH
    inner = math.degrees(math.atan(car.wheelbase / max(0.05, radius - half_track)))
    outer = math.degrees(math.atan(car.wheelbase / (radius + half_track)))
    return [outer, inner] if steer > 0 else [-inner, -outer]


class Suspension:
    """Heave, pitch and roll on four springs. Wheel order: front left, front right, rear left, rear right."""

    def __init__(self):
        self.ground = [0.0] * 4
        self.height = self.pitch = self.roll = 0.0
        self._v_height = self._v_pitch = self._v_roll = 0.0
        self.wheel_spin = 0.0

    @staticmethod
    def corners(car):
        half_base, half_track = car.wheelbase / 2.0, car.width * TRACK_PER_WIDTH
        return (
            (half_base, half_track), (half_base, -half_track),
            (-half_base, half_track), (-half_base, -half_track),
        )

    def read_ground(self, car, height):
        """Ground height under each wheel. `height` is a function of (x, y)."""
        c, s = math.cos(math.radians(car.angle)), math.sin(math.radians(car.angle))
        rx, ry = c * TIRE_REACH_M, s * TIRE_REACH_M
        ground = []
        for along, side in self.corners(car):
            x = car.x + c * along - s * side
            y = car.y + s * along + c * side
            ground.append(max(
                height(x, y),
                height(x + rx, y + ry) - TIRE_DROP_M,
                height(x - rx, y - ry) - TIRE_DROP_M,
            ))
        self.ground = ground
        return ground

    def slope(self, car):
        """Uphill grade along the car (rise over run)."""
        fl, fr, rl, rr = self.ground
        return (fl + fr - rl - rr) / (2.0 * car.wheelbase)

    def tilt(self, car):
        """Sideways grade; positive when the left wheels are higher."""
        fl, fr, rl, rr = self.ground
        return (fl - fr + rl - rr) / (4.0 * car.width * TRACK_PER_WIDTH)

    def settle(self, car):
        """Rest on the current ground with no motion."""
        self.height = sum(self.ground) / 4.0
        self.pitch, self.roll = self.slope(car), self.tilt(car)
        self._v_height = self._v_pitch = self._v_roll = 0.0
        self.wheel_spin = 0.0

    def step(self, car, forward_accel, left_accel, dt):
        """Advance the springs. Accelerations make the body squat, dive and lean."""
        h = dt / SUBSTEPS
        forward_accel = max(-MAX_ACCEL, min(MAX_ACCEL, forward_accel))
        left_accel = max(-MAX_ACCEL, min(MAX_ACCEL, left_accel))
        corners = self.corners(car)
        for _ in range(SUBSTEPS):
            lift = pitching = rolling = 0.0
            for (along, side), ground in zip(corners, self.ground):
                squeeze = ground - (self.height + along * self.pitch + side * self.roll)
                rate = self._v_height + along * self._v_pitch + side * self._v_roll
                force = SPRING * squeeze - DAMPER * rate
                lift += force
                pitching += force * along
                rolling += force * side
            self._v_height += lift * h
            self._v_pitch += (pitching / PITCH_INERTIA + 0.42 * forward_accel) * h
            self._v_roll += (rolling / ROLL_INERTIA + 1.5 * left_accel) * h
            self.height += self._v_height * h
            self.pitch += self._v_pitch * h
            self.roll += self._v_roll * h
        self.wheel_spin = (self.wheel_spin + car.speed * dt / WHEEL_RADIUS_M) % (2.0 * math.pi)
