"""Exact Coulomb friction wrench of a planar contact, for a given planar twist.

A contact is a set of weighted points: ``xy`` (n, 2) and ``w`` (n,), the share of
the normal load at each point (sums to 1). A continuous patch is the same thing
with a fine quadrature.
"""

import numpy as np
from scipy.optimize import minimize


def disc(radius, n=600):
    """Uniform-pressure disc, midpoint quadrature in polar coordinates."""
    r = radius * np.sqrt((np.arange(n) + 0.5) / n)  # equal-area rings
    t = 2 * np.pi * (np.arange(n) + 0.5) / n
    xy = np.stack([np.outer(r, np.cos(t)), np.outer(r, np.sin(t))], -1).reshape(-1, 2)
    return xy, np.full(len(xy), 1 / len(xy))


def rectangle(half_x, half_y, n=600):
    """Uniform-pressure rectangle, midpoint quadrature."""
    u = (np.arange(n) + 0.5) / n * 2 - 1
    x, y = np.meshgrid(u * half_x, u * half_y)
    xy = np.stack([x.ravel(), y.ravel()], -1)
    return xy, np.full(len(xy), 1 / len(xy))


def points(xy):
    """Point contacts that share the load equally."""
    xy = np.asarray(xy, float)
    return xy, np.full(len(xy), 1 / len(xy))


def twist(beta, speed, length):
    """Twist (vx, vy, omega) mixing sliding (beta=0) and spinning (beta=pi/2).

    ``length`` converts the spin into a speed, so beta is dimensionless.
    """
    return np.array([speed * np.cos(beta), 0.0, speed * np.sin(beta) / length])


def rotate_twist(tw, angle):
    """Turn the sliding direction of a twist by ``angle`` in the plane."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([c * tw[0] - s * tw[1], s * tw[0] + c * tw[1], tw[2]])


def wrench(contact, tw):
    """Friction wrench (fx, fy, tau) divided by mu * N, opposing the twist."""
    xy, w = contact
    vx, vy, om = tw
    ux = vx - om * xy[:, 1]
    uy = vy + om * xy[:, 0]
    s = np.hypot(ux, uy)
    moving = s > 1e-12 * max(s.max(), 1e-300)
    ux = np.divide(ux, s, out=np.zeros_like(ux), where=moving)
    uy = np.divide(uy, s, out=np.zeros_like(uy), where=moving)
    fx, fy = -np.sum(w * ux), -np.sum(w * uy)
    tau = -np.sum(w * (xy[:, 0] * uy - xy[:, 1] * ux))
    return np.array([fx, fy, tau])


def capacity(contact, beta, length, heading=0.0):
    """Largest load along (cos(beta), 0, length*sin(beta)) that friction holds.

    Coulomb friction, maximum dissipation: s = min D(q) / (d . q) over twists q
    with d . q > 0, where D(q) = -wrench(q) . q is convex. Units of mu * N.
    """
    d = np.array([np.cos(beta) * np.cos(heading), np.cos(beta) * np.sin(heading),
                  length * np.sin(beta)])
    q0 = d / (d @ d)
    basis = np.linalg.svd(d[None])[2][1:].T  # twists with d . q = 0
    basis[2] /= length
    basis -= np.outer(q0, d @ basis)

    def dissipation(z):
        q = q0 + basis @ z
        return -wrench(contact, q) @ q

    best = dissipation(np.zeros(2))
    z = np.zeros(2)
    for step in (1.0, 0.1, 0.01):
        res = minimize(dissipation, z, method="Nelder-Mead",
                       options={"initial_simplex": z + step * np.array([[0, 0], [1, 0], [0, 1]]),
                                "xatol": 1e-7, "fatol": 1e-10, "maxiter": 600})
        if res.fun <= best:
            best, z = res.fun, res.x
    return best
