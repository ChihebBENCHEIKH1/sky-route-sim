"""Motor layout: which motor makes which force and turning moment."""
from math import cos, pi, sin


def motor_positions(v):
    """(x, y) of each motor, x forward and y left. No motor sits exactly on an axis."""
    step = 2 * pi / v.motors
    return [(v.arm_m * cos(step * (i + 0.5)), v.arm_m * sin(step * (i + 0.5))) for i in range(v.motors)]


def spins(v):
    """+1 where the motor turns the nose left, which means its rotor turns clockwise seen from above. Neighbours alternate."""
    return [1 if i % 2 == 0 else -1 for i in range(v.motors)]


def effect_rows(v):
    """Rows: lift, roll, pitch, yaw moment for one newton of thrust on each motor."""
    p, s = motor_positions(v), spins(v)
    return [
        [1.0] * v.motors,
        [y for _, y in p],
        [-x for x, _ in p],
        [v.torque_per_thrust_m * k for k in s],
    ]
