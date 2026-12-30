"""Real pushes of a flat triangle (Zhou et al. 2016) against Coulomb friction.

A push log holds, for each push, the object pose before and after, the force on
the pusher tip over time and the tip path. Each push gives one measured twist
(how the object moved) and one measured wrench (what the pusher applied). For a
slow push the wrench equals the friction, so a contact model predicts it from the
twist alone. The friction coefficient only scales it and drops out of directions.

The log format and frame conventions follow the authors' parsing code,
https://github.com/robinzhoucmu/Pushing (icra_data_proc/ICRAParsingCodes).
"""

import numpy as np
from scipy.optimize import minimize

from . import limit

# Right isosceles triangle, 150 mm legs, origin at its centre of mass (metres).
TRIANGLE = np.array([[-0.05, -0.05], [-0.05, 0.10], [0.10, -0.05]])
LENGTH = 0.05 * np.sqrt(2)  # turns a moment into a force, as in the paper

_CENTRE_IN_MOCAP = np.array([0.05, 0.05])  # their H_tf
_TOOL = np.array([[1.0, 1.0], [1.0, -1.0]]) / np.sqrt(2)  # their R_tool


def rot(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def parse(text):
    """Pushes as dicts: pre, post (7,), force (n, 3: t fx fy), tip (m, 8: t x y z q)."""
    tok = iter(text.split())

    def take(n):
        return np.array([float(next(tok)) for _ in range(n)])

    pushes = []
    for _ in range(int(next(tok))):
        pre, post = take(7), take(7)
        n = int(next(tok))
        force = take(3 * n).reshape(n, 3)
        m = int(next(tok))
        tip = take(8 * m).reshape(m, 8)
        pushes.append({"pre": pre, "post": post, "force": force, "tip": tip})
    return pushes


def yaw(quat):
    """Heading of a (qw, qx, qy, qz) quaternion."""
    return 2 * np.arctan2(quat[3], quat[0])


def centre(pose):
    """(x, y, theta) of the object's centre of mass from a mocap pose in mm."""
    theta = yaw(pose[3:])
    return np.r_[pose[:2] / 1000 + rot(theta) @ _CENTRE_IN_MOCAP, theta]


def body_twist(start, end):
    """Constant twist (vx, vy, omega), in the body frame, that moves start to end."""
    om = (end[2] - start[2] + np.pi) % (2 * np.pi) - np.pi
    d = rot(start[2]).T @ (end[:2] - start[:2])
    if abs(om) < 1e-9:
        return np.r_[d, om]
    s, c = np.sin(om), np.cos(om)
    return np.r_[np.linalg.solve(np.array([[s, c - 1], [1 - c, s]]) / om, d), om]


def pose_along(start, twist, s):
    """Pose after the fraction ``s`` of the constant twist."""
    vx, vy, om = twist * s
    if abs(om) < 1e-9:
        d = np.array([vx, vy])
    else:
        a, b = np.sin(om) / om, (1 - np.cos(om)) / om
        d = np.array([a * vx - b * vy, b * vx + a * vy])
    return np.r_[start[:2] + rot(start[2]) @ d, start[2] + om]


def measure(push, level=0.5, min_move=0.002):
    """Twist and mean pusher wrench of one push, both in the body frame.

    Samples count while the force is above ``level`` times its 90th percentile.
    Returns None if the object moved less than ``min_move`` metres (turning
    counts with ``LENGTH``).
    """
    start, end = centre(push["pre"]), centre(push["post"])
    twist = body_twist(start, end)
    if np.linalg.norm(twist * [1, 1, LENGTH]) < min_move:
        return None
    t = push["force"][:, 0]
    raw = push["force"][:, 1:]
    raw = raw - np.median(raw[:20], axis=0)  # sensor offset before contact
    size = np.linalg.norm(raw, axis=1)
    index = np.flatnonzero(size > level * np.percentile(size, 90))
    t0, t1 = t[index[0]], t[index[-1]]
    tip = push["tip"]
    heading = yaw(tip[0, 4:])
    wrenches = []
    for i in index:
        pose = pose_along(start, twist, (t[i] - t0) / (t1 - t0))
        point = np.array([np.interp(t[i], tip[:, 0], tip[:, k]) for k in (1, 2)]) / 1000
        back = rot(pose[2]).T
        f = back @ rot(heading) @ (-_TOOL @ raw[i])
        r = back @ (point - pose[:2])
        wrenches.append([f[0], f[1], r[0] * f[1] - r[1] * f[0]])
    return twist, np.mean(wrenches, axis=0)


def triangle(vertices=TRIANGLE, n=120):
    """Uniform pressure on a triangle: n^2 equal small triangles' centroids."""
    a, b, c = np.asarray(vertices, float)
    ij = np.array([(i + k, j + k) for i in range(n) for j in range(n) for k in (1 / 3, 2 / 3)
                   if i + j + 3 * k <= n + 1e-9])
    xy = a + (ij[:, :1] / n) * (b - a) + (ij[:, 1:] / n) * (c - a)
    return xy, np.full(len(xy), 1 / len(xy))


def supported(feet):
    """Three point supports with the loads that statics gives for a centre at 0."""
    feet = np.asarray(feet, float)
    load = np.linalg.solve(np.vstack([feet.T, np.ones(3)]), [0, 0, 1])
    return feet, load


def predict(contact, twist):
    """Pusher wrench, in units of mu * weight, that moves the object with ``twist``."""
    return -limit.wrench(contact, twist)


def angle(a, b):
    """Degrees between two wrenches, moments divided by ``LENGTH``."""
    a, b = a / [1, 1, LENGTH], b / [1, 1, LENGTH]
    return np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1)))


def predict_twist(contact, wrench):
    """Twist (up to scale) with which the model would slide under ``wrench``.

    Maximum dissipation: the twist that minimises the friction power D(q) among
    those with wrench . q = 1. Unlike ``predict`` it stays unique on the flat
    facets that point contacts have.
    """
    d = np.asarray(wrench, float) * [1, 1, 1 / LENGTH]  # work with q = (vx, vy, L omega)
    d = d / np.linalg.norm(d)
    basis = np.linalg.svd(d[None])[2][1:].T
    scale = np.array([1, 1, 1 / LENGTH])

    def power(z):
        q = (d + basis @ z) * scale
        return -limit.wrench(contact, q) @ q

    z = np.zeros(2)
    for step in (1.0, 0.1, 0.01):
        z = minimize(power, z, method="Nelder-Mead",
                     options={"initial_simplex": z + step * np.array([[0, 0], [1, 0], [0, 1]]),
                              "xatol": 1e-7, "fatol": 1e-12, "maxiter": 800}).x
    return (d + basis @ z) * scale


def twist_angle(a, b):
    """Degrees between two twists, spin turned into speed with ``LENGTH``."""
    a, b = a * [1, 1, LENGTH], b * [1, 1, LENGTH]
    return np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1)))
