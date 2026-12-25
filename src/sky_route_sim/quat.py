"""Quaternions as (w, x, y, z), turning body axes (x forward, y left, z up) into map axes."""
from math import acos, atan2, cos, sin, sqrt


def multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def unit(q):
    n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return q[0] / n, q[1] / n, q[2] / n, q[3] / n


def from_rotation(x, y, z):
    """From a rotation vector: axis times angle."""
    a = sqrt(x * x + y * y + z * z)
    if a < 1e-9:
        return unit((1.0, x / 2, y / 2, z / 2))
    s = sin(a / 2) / a
    return cos(a / 2), x * s, y * s, z * s


def from_yaw(a):
    return cos(a / 2), 0.0, 0.0, sin(a / 2)


def yaw_of(q):
    w, x, y, z = q
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def up(q):
    """The body's z axis in map axes: where the thrust points."""
    w, x, y, z = q
    return 2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)


def tilt_of(q):
    return acos(max(-1.0, min(1.0, up(q)[2])))


def rotate(q, v):
    w, x, y, z = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx


def pointing(z, yaw):
    """The attitude whose z axis points along the unit vector z, with the nose towards yaw."""
    # shortest turn from straight up to z, after turning the nose
    w = sqrt(max(0.0, (1 + z[2]) / 2))
    lean = (1.0, 0.0, 0.0, 0.0) if w < 1e-6 else (w, -z[1] / (2 * w), z[0] / (2 * w), 0.0)
    return unit(multiply(lean, from_yaw(yaw)))
