"""Hydrodynamic and rigid-body building blocks.

The formulas for the spheroid, the added mass, the cross-flow drag and the lift and
drag of a slender body follow the Marine Systems Simulator (T. I. Fossen and
T. Perez, MIT License) and Fossen, Handbook of Marine Craft Hydrodynamics and
Motion Control, 2nd ed., Wiley, 2021. The tests compare them with the MATLAB code.
"""
from math import cos, log, pi, sin, sqrt

import numpy as np

from .frames import cross, skew


def transform(r):
    """Matrix H(r) that moves a velocity from the body origin to the point r."""
    H = np.eye(6)
    H[:3, 3:] = skew(r).T
    return H


def rigid_body_mass(mass, inertia_cg, r_g):
    """6x6 rigid-body mass matrix at the body origin."""
    M = np.zeros((6, 6))
    M[:3, :3] = mass * np.eye(3)
    M[3:, 3:] = inertia_cg if np.ndim(inertia_cg) == 2 else np.diag(inertia_cg)
    H = transform(r_g)
    return H.T @ M @ H


def coriolis_force(M, nu):
    """C(nu) nu for a symmetric mass matrix M (Fossen 2021, Theorem 3.2)."""
    h = M @ nu
    v, w = nu[:3], nu[3:]
    out = np.empty(6)
    out[:3] = cross(w, h[:3])
    out[3:] = cross(v, h[:3]) + cross(w, h[3:])
    return out


def coriolis_force_cg(mass, inertia_cg, r_g, nu, omega):
    """C(omega) nu in the form that does not depend on the linear velocity.

    With this form the equations of motion keep their shape when nu is replaced by the
    velocity relative to an irrotational current (Fossen 2021, Section 10.3).
    """
    force = mass * cross(omega, nu[:3] + cross(nu[3:], r_g))
    moment = -cross(inertia_cg @ omega, nu[3:])
    out = np.empty(6)
    out[:3] = force
    out[3:] = moment + cross(r_g, force)
    return out


def reduced_coriolis_force(h, nu):
    """C_A(nu) nu with h = M_A nu, without the terms that couple pitch and yaw with the linear velocity.

    These terms hold the Munk moment. remus100.m and otter.m leave them out, because the moments of the hull and the fins
    that balance them are not known for these vehicles.
    """
    _, v, w, p, q, r = nu
    return np.array([0.0, -h[2] * p, h[1] * p, h[2] * v - h[1] * w + h[5] * q - h[4] * r,
                     h[3] * r - h[5] * p, h[4] * p - h[3] * q])


def restoring_force(weight, buoyancy, R, r_g, r_b):
    """Weight and buoyancy vector g(eta) of a submerged body, on the left-hand side."""
    down = R[2]
    out = np.empty(6)
    out[:3] = -(weight - buoyancy) * down
    out[3:] = -cross(weight * r_g - buoyancy * r_b, down)
    return out


def spheroid_mass(a, b, rho):
    """Mass and principal moments of inertia of a prolate spheroid with semi-axes a > b."""
    m = 4.0 / 3.0 * pi * rho * a * b * b
    return m, np.array([0.4 * m * b * b, 0.2 * m * (a * a + b * b), 0.2 * m * (a * a + b * b)])


def spheroid_added_mass(a, b, r44, rho):
    """Diagonal of the added mass matrix of a prolate spheroid (Imlay 1961, Lamb 1932)."""
    if not a > b > 0:
        raise ValueError('a spheroid needs semi-axes a > b > 0')
    m, inertia = spheroid_mass(a, b, rho)
    e = sqrt(1.0 - (b / a) ** 2)
    L = log((1.0 + e) / (1.0 - e))
    alpha0 = 2.0 * (1.0 - e * e) / e ** 3 * (0.5 * L - e)
    beta0 = 1.0 / e ** 2 - (1.0 - e * e) / (2.0 * e ** 3) * L
    k1 = alpha0 / (2.0 - alpha0)
    k2 = beta0 / (2.0 - beta0)
    kp = e ** 4 * (beta0 - alpha0) / ((2.0 - e * e) * (2.0 * e * e - (2.0 - e * e) * (beta0 - alpha0)))
    return np.array([m * k1, m * k2, m * k2, r44 * inertia[0], kp * inertia[1], kp * inertia[2]])


def surge_added_mass(m, length, rho):
    """Added mass in surge of a surface craft (Soeding 1982)."""
    return 2.7 * rho * (m / rho) ** (5.0 / 3.0) / length ** 2


def ship_added_mass(L, B, T, block, mass, inertia, rho=1025.0):
    """Estimate of the 6x6 added mass of a monohull at the midship point of the waterline.

    Surge: Soeding (1982). Sway and yaw: regression of Clarke, Gedling and Hine (1983) for
    merchant ship forms, as in clarke83.m. Heave, roll and pitch: the fractions of the
    rigid-body mass that otter_legacy.m uses.
    """
    S = pi * (T / L) ** 2
    yv = S * (1.0 + 0.16 * block * B / T - 5.1 * (B / L) ** 2)
    yr = S * (0.67 * B / L - 0.0033 * (B / T) ** 2)
    nv = S * (1.1 * B / L - 0.041 * B / T)
    nr = S * (1.0 / 12.0 + 0.017 * block * B / T - 0.33 * B / L)
    q = 0.5 * rho * L ** 3
    M = np.diag([surge_added_mass(mass, L, rho), q * yv, mass, 0.2 * inertia[0], 0.8 * inertia[1], q * L * L * nr])
    M[1, 5] = M[5, 1] = 0.5 * q * L * (yr + nv)
    return M


def clarke_damping(L, B, T, block, rho=1025.0):
    """Linear damping of a monohull in sway and yaw per unit of speed (Clarke et al. 1983).

    The 2x2 matrix times the speed gives the damping matrix for [v, r], as in clarke83.m.
    """
    S = pi * (T / L) ** 2
    yv, yr = 1.0 + 0.4 * block * B / T, -0.5 + 2.2 * B / L - 0.08 * B / T
    nv, nr = 0.5 + 2.4 * T / L, 0.25 + 0.039 * B / T - 0.56 * B / L
    return 0.5 * rho * L ** 2 * S * np.array([[yv, L * yr], [L * nv, L * L * nr]])


_HOERNER = np.array([
    [0.0108623, 1.96608], [0.176606, 1.96573], [0.353025, 1.89756], [0.451863, 1.78718],
    [0.472838, 1.58374], [0.492877, 1.27862], [0.493252, 1.21082], [0.558473, 1.08356],
    [0.646401, 0.998631], [0.833589, 0.87959], [0.988002, 0.828415], [1.30807, 0.759941],
    [1.63918, 0.691442], [1.85998, 0.657076], [2.31288, 0.630693], [2.59998, 0.596186],
    [3.00877, 0.586846], [3.45075, 0.585909], [3.7379, 0.559877], [4.00309, 0.559315]])


def hoerner_drag(beam, draft):
    """2-D cross-flow drag coefficient of a ship section (Hoerner)."""
    return float(np.interp(beam / (2.0 * draft), _HOERNER[:, 0], _HOERNER[:, 1]))


_CYLINDER_CD = np.array([
    [10211.0405297256, 1.20769], [15543.5423211490, 1.20369], [24434.8681540938, 1.20823],
    [35719.8807222993, 1.21060], [60880.7508493947, 1.21093], [86174.7436190610, 1.20901],
    [118086.431856986, 1.21134], [149262.255516420, 1.21148], [214708.876786124, 1.21171],
    [230940.445891927, 1.20109], [271581.385758833, 1.16918], [297098.185911873, 1.11163],
    [325252.018159382, 1.00926], [361942.848517458, 0.89411], [409798.156149477, 0.70855],
    [475302.392082697, 0.53155], [524734.960427919, 0.40785], [578921.928291835, 0.32683],
    [638292.879987135, 0.28422], [744046.366191920, 0.29711], [853237.628592033, 0.32280],
    [1068685.70450627, 0.38909], [1393381.37138896, 0.47033], [1831850.38455424, 0.53878],
    [2258395.50114555, 0.58372], [2899011.91287642, 0.62868], [3663279.03082383, 0.64803],
    [4937305.49552761, 0.67808]])
_SLENDERNESS = np.array([2.0, 5.0, 10.0, 20.0, 40.0, 50.0, 100.0])
_KAPPA_SUB = np.array([0.58, 0.62, 0.68, 0.74, 0.82, 0.87, 0.98])
_KAPPA_SUPER = np.array([0.80, 0.80, 0.82, 0.90, 0.98, 0.99, 1.00])


def cylinder_drag(length, diameter, v, w, viscosity=1e-6):
    """Cross-flow drag coefficient of a finite cylinder (DNV-RP-C205), as in cylinderDrag.m of MSS."""
    reynolds = sqrt(v * v + w * w) * diameter / viscosity
    cd = float(np.interp(reynolds, _CYLINDER_CD[:, 0], _CYLINDER_CD[:, 1]))
    kappa = _KAPPA_SUB if reynolds < 2e5 else _KAPPA_SUPER
    return cd * float(np.interp(length / diameter, _SLENDERNESS, kappa))


class CrossFlowDrag:
    """Cross-flow drag of a hull by strip theory with 20 strips, as in crossFlowDrag.m of MSS.

    The flow from the side meets the draft of a strip and the flow from below meets its beam. offset: distance of the two
    hulls of a catamaran from its middle. Each of them meets the water with its own velocity.
    """

    def __init__(self, length, draft, beam, rho=1025.0, offset=None):
        dx = length / 20.0
        self.x = -0.5 * length + dx * (np.arange(20) + 0.5)
        self.hulls = (0.0,) if offset is None else (-offset, offset)
        self.side, self.up = 0.5 * rho * draft * dx * len(self.hulls), 0.5 * rho * beam * dx

    def __call__(self, cd, nu_r):
        side = nu_r[1] + self.x * nu_r[5]
        side *= -self.side * cd * np.abs(side)
        out = np.array([0.0, side.sum(), 0.0, 0.0, 0.0, self.x @ side])
        for y in self.hulls:
            up = nu_r[2] + y * nu_r[3] - self.x * nu_r[4]
            up *= -self.up * cd * np.abs(up)
            total = up.sum()
            out[2] += total
            out[3] += y * total
            out[4] -= self.x @ up
        return out


def lift_drag_force(span, area, cd0, alpha, speed, rho=1025.0):
    """Lift and drag of a slender body in the vertical plane (Beard and McLain 2012)."""
    aspect = span ** 2 / area
    cl = pi * aspect / (1.0 + sqrt(1.0 + (aspect / 2.0) ** 2)) * alpha
    cd = cd0 + cl ** 2 / (pi * 0.3 * aspect)
    q = 0.5 * rho * speed ** 2 * area
    return np.array([-cos(alpha) * q * cd + sin(alpha) * q * cl, 0.0,
                     -sin(alpha) * q * cd - cos(alpha) * q * cl, 0.0, 0.0, 0.0])
