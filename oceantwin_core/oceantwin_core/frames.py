"""Rotations and frame conversions.

The library works in NED (north, east, down) and FRD body axes (forward, right,
down), as in Fossen (2021). ROS uses ENU and FLU (REP 103). The conversion is done
once, at the ROS boundary, with the functions at the end of this file.

Quaternions are [w, x, y, z] and rotate body vectors to the world frame.
"""
from math import asin, atan2, cos, pi, sin, sqrt

import numpy as np

_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_FRD_FLU = np.diag([1.0, -1.0, -1.0])


def wrap(angle):
    """Wrap an angle, or an array of angles, to [-pi, pi)."""
    return (angle + pi) % (2.0 * pi) - pi


def cross(a, b):
    """Cross product of two 3-vectors. Much faster than numpy.cross for one pair."""
    return np.array([a[1] * b[2] - a[2] * b[1],
                     a[2] * b[0] - a[0] * b[2],
                     a[0] * b[1] - a[1] * b[0]])


def skew(a):
    """Matrix S(a) with S(a) b = a x b."""
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def rotation_from_euler(phi, theta, psi):
    """Rotation matrix from body to world for roll, pitch and yaw (zyx order)."""
    cf, sf, ct, st, cp, sp = cos(phi), sin(phi), cos(theta), sin(theta), cos(psi), sin(psi)
    return np.array([
        [cp * ct, -sp * cf + cp * st * sf, sp * sf + cp * cf * st],
        [sp * ct, cp * cf + sp * st * sf, -cp * sf + sp * st * cf],
        [-st, ct * sf, ct * cf]])


def euler_from_rotation(R):
    """Roll, pitch and yaw of a rotation matrix. Pitch is in [-pi/2, pi/2]."""
    return np.array([atan2(R[2, 1], R[2, 2]),
                     asin(min(1.0, max(-1.0, -R[2, 0]))),
                     atan2(R[1, 0], R[0, 0])])


def euler_rate_matrix(phi, theta):
    """Matrix T with d(phi, theta, psi)/dt = T (p, q, r). Singular at pitch +-90 deg."""
    cf, sf, ct, st = cos(phi), sin(phi), cos(theta), sin(theta)
    return np.array([[1.0, sf * st / ct, cf * st / ct], [0.0, cf, -sf], [0.0, sf / ct, cf / ct]])


def jacobian(phi, theta, psi):
    """6x6 matrix J with d(eta)/dt = J nu for eta = (position, Euler angles)."""
    J = np.zeros((6, 6))
    J[:3, :3] = rotation_from_euler(phi, theta, psi)
    J[3:, 3:] = euler_rate_matrix(phi, theta)
    return J


def quaternion_from_euler(phi, theta, psi):
    cf, sf = cos(phi / 2), sin(phi / 2)
    ct, st = cos(theta / 2), sin(theta / 2)
    cp, sp = cos(psi / 2), sin(psi / 2)
    return np.array([cf * ct * cp + sf * st * sp, sf * ct * cp - cf * st * sp,
                     cf * st * cp + sf * ct * sp, cf * ct * sp - sf * st * cp])


def rotation_from_quaternion(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quaternion_from_rotation(R):
    """Quaternion with w >= 0 of a rotation matrix (Shepperd's method)."""
    d = (R[0, 0], R[1, 1], R[2, 2])
    trace = d[0] + d[1] + d[2]
    if trace > max(d):
        s = 2.0 * sqrt(1.0 + trace)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = d.index(max(d))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = [(R[k, j] - R[j, k]) / s, 0.0, 0.0, 0.0]
        q[1 + i], q[1 + j], q[1 + k] = 0.25 * s, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    q = np.array(q)
    return -q if q[0] < 0 else q


def quaternion_rate(q, omega):
    """Time derivative of the quaternion for body angular velocity omega."""
    w, x, y, z = q
    p, r2, r3 = omega
    return 0.5 * np.array([-x * p - y * r2 - z * r3, w * p + y * r3 - z * r2,
                           w * r2 - x * r3 + z * p, w * r3 + x * r2 - y * p])


# Conversions at the ROS boundary. Every one of them is its own inverse.

def world_ned_enu(v):
    """World vector NED to ENU, or ENU to NED."""
    return np.array([v[1], v[0], -v[2]])


def body_frd_flu(v):
    """Body vector FRD to FLU, or FLU to FRD."""
    return np.array([v[0], -v[1], -v[2]])


def rotation_ned_enu(R):
    """Attitude FRD-to-NED to FLU-to-ENU, or back."""
    return _NED_ENU @ R @ _FRD_FLU


def yaw_ned_enu(yaw):
    """Heading (clockwise from north) to ENU yaw (counterclockwise from east), or back."""
    return wrap(pi / 2 - yaw)
