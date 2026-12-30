"""Replay whole real pushes: from the recorded pusher path to the final pose.

Two simulators of the same push of the flat triangle in ``push``:

- ``quasistatic``: the textbook slow-push model (no inertia, rigid contacts,
  Coulomb friction under the block and at the pusher),
- ``model`` + ``run``: MuJoCo, with the block on small spheres at chosen points.

The pusher is a point that follows the recorded tip path. The block starts at the
recorded pose, and the error is how far it ends from the recorded final pose.
"""

import mujoco
import numpy as np
from scipy.optimize import minimize_scalar

from . import limit, push

THICKNESS = 0.05  # of the block drawn in MuJoCo; the support is at z = 0
PUSHER_RADIUS = 0.001


def face(point, vertices=push.TRIANGLE):
    """Nearest side of the triangle: (signed distance, outward normal)."""
    best = None
    for i in range(3):
        a, b = vertices[i], vertices[(i + 1) % 3]
        e = (b - a) / np.linalg.norm(b - a)
        n = np.array([e[1], -e[0]])
        if n @ a < 0:
            n = -n
        d = (point - a) @ n
        if best is None or d > best[0]:
            best = (d, n)
    return best


def pushed(contact, point, inward, move, mu_pusher):
    """Body twist when the pushed ``point`` is driven by ``move`` (body frame).

    The pusher sticks, moving the point exactly by ``move``, if the force that
    takes lies in its friction cone; otherwise the force is on the cone's edge.
    """
    jac = np.array([[1, 0, -point[1]], [0, 1, point[0]]])
    scale = np.array([1, 1, 1 / push.LENGTH])
    q0 = np.linalg.lstsq(jac * scale, move, rcond=None)[0] * scale
    null = np.cross(*(jac * scale))
    step = null / np.linalg.norm(null) * scale * np.linalg.norm(move)

    def power(z):
        q = q0 + z * step
        return -limit.wrench(contact, q) @ q

    q = q0 + minimize_scalar(power, bracket=(-1, 1), tol=1e-7).x * step
    force = -limit.wrench(contact, q)[:2]
    tangent = np.array([-inward[1], inward[0]])
    if force @ inward > 0 and abs(force @ tangent) <= mu_pusher * (force @ inward) + 1e-9:
        return q
    edge = inward + np.sign(force @ tangent) * mu_pusher * tangent
    q = push.predict_twist(contact, jac.T @ edge)
    return q * (move @ inward) / ((jac @ q) @ inward)


def quasistatic(contact, start, path, mu_pusher, step=0.001):
    """Final pose (x, y, theta) after a point pusher follows ``path`` (n, 2)."""
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    s = np.linspace(0, along[-1], int(along[-1] / step) + 2)
    points = np.stack([np.interp(s, along, path[:, k]) for k in (0, 1)], 1)
    pose, held = np.array(start, float), None
    for point in points:
        r = push.rot(pose[2]).T @ (point - pose[:2])
        depth, normal = face(r)
        if depth >= 0:
            held = None
            continue
        move = depth * normal  # inwards, until the face is back at the pusher
        if held is not None:  # plus the slip that sticking would follow
            tangent = np.array([-normal[1], normal[0]])
            move = move + ((r - held) @ tangent) * tangent
        pose = push.pose_along(pose, pushed(contact, r, -normal, move, mu_pusher), 1.0)
        held = push.rot(pose[2]).T @ (point - pose[:2])
    return pose


def model(supports, mu_pusher, cone="elliptic", impratio=10, pusher_time=0.02,
          timestep=0.002, noslip=0, mu=0.3, mass=1.518):
    """The block on spheres at ``supports`` (n, 2), and a pusher that is driven.

    ``pusher_time`` is the ``solref`` time constant of the pusher contact. The
    centre of mass is in the floor plane, so pushing moves no load between supports.
    """
    side = " ".join(f"{x} {y} {z}" for z in (-0.03, 0.03) for x, y in push.TRIANGLE)
    ball = "".join(f'<geom type="sphere" size="0.001" pos="{x} {y} 0.001" mass="0" '
                   f'priority="1" friction="{mu} 0 0"/>' for x, y in np.asarray(supports))
    xml = f"""<mujoco>
<option cone="{cone}" impratio="{impratio}" timestep="{timestep}" noslip_iterations="{noslip}"/>
<asset><mesh name="side" vertex="{side}"/></asset>
<worldbody>
  <geom name="floor" type="plane" size="1 1 .1"/>
  <body name="block"><freejoint/>
    <inertial pos="0 0 0" mass="{mass}" diaginertia=".0019 .0019 .0038"/>
    <geom type="mesh" mesh="side" contype="2" conaffinity="2"/>{ball}</body>
  <body name="pusher" pos="0 0 .002">
    <joint type="slide" axis="1 0 0" armature="1000"/>
    <joint type="slide" axis="0 1 0" armature="1000"/>
    <geom name="tip" type="sphere" size="{PUSHER_RADIUS}" mass=".01" contype="2" conaffinity="2"
          priority="2" solref="{pusher_time} 1" friction="{mu_pusher} 0 0"/></body>
</worldbody></mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def run(m, start, times, path, settle=0.3, depths=None):
    """Final pose after the MuJoCo pusher follows ``path`` at ``times``.

    The tip's centre is moved out by its radius, so its surface follows ``path``.
    Pass a list as ``depths`` to collect how far the pusher sinks into the block.
    """
    data = mujoco.MjData(m)
    dt = m.opt.timestep
    outward = push.rot(start[2]) @ face(push.rot(start[2]).T @ (path[0] - start[:2]))[1]
    path = path + PUSHER_RADIUS * outward
    data.qpos[:] = [start[0], start[1], 0, np.cos(start[2] / 2), 0, 0, np.sin(start[2] / 2),
                    *(path[0] + 0.3 * PUSHER_RADIUS * outward)]
    for _ in range(round(settle / dt)):
        mujoco.mj_step(m, data)
    t = np.arange(round((times[-1] - times[0] + settle) / dt)) * dt
    xy = np.stack([np.interp(t, times - times[0], path[:, k]) for k in (0, 1)], 1)
    velocity = np.gradient(xy, dt, axis=0)
    tip = m.geom("tip").id
    for i in range(len(t)):
        data.qpos[7:9], data.qvel[6:8] = xy[i], velocity[i]
        mujoco.mj_step(m, data)
        if depths is not None and i % 100 == 0:
            depths.extend(-c.dist for c in data.contact if tip in c.geom)
    if any(w.number for w in data.warning):
        raise RuntimeError("MuJoCo warning during the push")
    return np.r_[data.qpos[:2], push.yaw(data.qpos[3:7])]


def error(pose, target):
    """Distance between two poses in metres, turning counted with ``push.LENGTH``."""
    d = np.asarray(pose) - target
    d[2] = (d[2] + np.pi) % (2 * np.pi) - np.pi
    return np.linalg.norm(d * [1, 1, push.LENGTH])
