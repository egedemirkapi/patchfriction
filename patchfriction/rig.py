"""Breakaway rig: push a resting body with a mix of force and torque and find the
load at which it starts to slide in MuJoCo.

The load acts at the centre of mass. By default that is put in the contact plane,
so pushing causes no load transfer and every contact keeps its share of the weight.
"""

import mujoco
import numpy as np

XML = """
<mujoco>
  <option cone="{cone}" impratio="{impratio}" timestep="{timestep}"/>
  <asset>{asset}</asset>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 .1" friction="{mu} 0 0" condim="1"/>
    <body name="object" pos="0 0 {height}">
      <freejoint/>
      <inertial pos="0 0 {com_z}" mass="{mass}" diaginertia="{ixy} {ixy} {iz}"/>
      {geoms}
    </body>
  </worldbody>
</mujoco>
"""


def face(kind, radius, half_height=0.02, mu=0.5, condim=3, torsion=0.005):
    """Geom for a flat-bottomed object: ``box`` (half side) or ``cylinder``."""
    size = f"{radius} {radius} {half_height}" if kind == "box" else f"{radius} {half_height}"
    return (f'<geom type="{kind}" size="{size}" condim="{condim}" '
            f'friction="{mu} {torsion} 0.0001"/>')


def feet(xy, half_height=0.02, ball=0.001, mu=0.5):
    """Small spheres whose lowest points are the contact points ``xy``."""
    return "\n".join(
        f'<geom type="sphere" size="{ball}" pos="{x} {y} {ball - half_height}" '
        f'condim="3" friction="{mu} 0 0"/>' for x, y in np.asarray(xy))


def footed(kind, radius, xy, gap, half_height=0.02, mu=0.5):
    """The flat geom of ``face``, unchanged, standing on small spheres at ``xy``.

    The spheres reach ``gap`` below the flat face. At rest only they touch if
    ``gap`` is larger than the depth they sink (see ``rest_depth``); the face
    touches when the body tilts or is pressed down. Returns ``(geoms, height)``
    for ``build``: the centre of mass stays in the floor plane.
    """
    height = half_height + gap
    return face(kind, radius, half_height, mu) + "\n" + feet(xy, height, mu=mu), height


def build(geoms, height=0.02, mu=0.5, mass=0.1, cone="pyramidal", impratio=1,
          timestep=0.002, asset="", half=0.03, com=0.0):
    """A free body made of ``geoms`` on a floor.

    It has the inertia of a solid block of half sides ``(half, half, height)``,
    so set ``half`` to the half side or radius of the face. ``com`` is the height
    of the centre of mass above the floor: above zero, a horizontal load shifts
    weight towards the side it pushes to.
    """
    xml = XML.format(geoms=geoms, height=height, mu=mu, mass=mass, cone=cone,
                     ixy=mass * (half**2 + height**2) / 3, iz=2 * mass * half**2 / 3,
                     impratio=impratio, timestep=timestep, asset=asset,
                     com_z=com - height)
    return mujoco.MjModel.from_xml_string(xml)


def settle(model, duration=0.5):
    """Let the body come to rest and return its data."""
    d = mujoco.MjData(model)
    for _ in range(round(duration / model.opt.timestep)):
        mujoco.mj_step(model, d)
    return d


def contact_xy(model, data):
    """Contact positions relative to the body, shape (ncon, 2)."""
    return np.array([data.contact[k].pos[:2] - data.qpos[:2]
                     for k in range(data.ncon)])


def rest_depth(model, data):
    """Deepest penetration among the contacts of a settled body, in metres."""
    return max(-data.contact[k].dist for k in range(data.ncon))


def max_tilt(model, rest, push, arm, duration=3.0, stop=10.0, heading=0.0):
    """Largest tilt (degrees) under a sudden horizontal force.

    ``push`` is the force in newtons, applied ``arm`` metres above the floor, and
    ``heading`` turns it away from the x axis.
    Stops early once the tilt passes ``stop`` degrees, taken as toppling over.
    """
    d = mujoco.MjData(model)
    d.qpos[:], d.qvel[:], d.qacc_warmstart[:] = rest.qpos, rest.qvel, rest.qacc_warmstart
    body, top = 1, 0.0
    mujoco.mj_forward(model, d)
    for _ in range(round(duration / model.opt.timestep)):
        c, s = np.cos(heading), np.sin(heading)
        torque = push * (arm - d.xipos[body][2])
        d.xfrc_applied[body] = [push * c, push * s, 0, -torque * s, torque * c, 0]
        mujoco.mj_step(model, d)
        upright = d.xmat[body][8]  # z component of the body's z axis
        top = max(top, np.degrees(np.arccos(min(1.0, upright))))
        if top > stop:
            break
    return top


def slides(model, rest, load, length, duration=1.0, threshold=0.02, speed=0.1):
    """True if the body slides under ``load`` = (fx, fy, tau).

    Soft contacts creep under any load, at a constant speed. Sliding is taken to
    be a leftover force or torque / ``length``, over the second half, above
    ``threshold`` * mu * m * g, or a mean speed (at distance ``length``) above
    ``speed`` m/s. A limit on the angular acceleration instead would depend on
    the body's rotational inertia.
    """
    d = mujoco.MjData(model)
    d.qpos[:], d.qvel[:], d.qacc_warmstart[:] = rest.qpos, rest.qvel, rest.qacc_warmstart
    body = 1
    d.xfrc_applied[body] = [load[0], load[1], 0, 0, 0, load[2]]
    mu = model.geom_friction[0, 0]
    g = -model.opt.gravity[2]
    half = round(duration / model.opt.timestep / 2)
    spin = model.body_inertia[body, 2] / (model.body_mass[body] * length)
    speeds = []
    for _ in range(2):
        travelled = 0.0
        for _ in range(half):
            mujoco.mj_step(model, d)
            rim = np.hypot(*d.qvel[:2]) + length * abs(d.qvel[5])
            if rim > 0.5:
                return True
            travelled += rim
        speeds.append(np.array([d.qvel[0], d.qvel[1], spin * d.qvel[5]]))
    accel = np.linalg.norm(speeds[1] - speeds[0]) / (half * model.opt.timestep)
    # a body can also slide at a steady speed, for example on a catching edge
    return accel > threshold * mu * g or travelled / half > speed


def breakaway(model, beta, length, heading=0.0, tol=0.002, **kwargs):
    """Largest load held along direction ``beta``, divided by mu * m * g.

    The load is s * mu * m * g * (cos(beta), 0, length * sin(beta)); returns s.
    ``beta`` = 0 is a pure push and pi/2 a pure twist; ``heading`` turns the push.
    """
    rest = settle(model)
    scale = model.geom_friction[0, 0] * model.body_mass[1] * -model.opt.gravity[2]
    direction = scale * np.array([np.cos(beta) * np.cos(heading),
                                  np.cos(beta) * np.sin(heading),
                                  length * np.sin(beta)])
    lo, hi = 0.0, 2.0
    while not slides(model, rest, hi * direction, length, **kwargs):
        lo, hi = hi, 2 * hi
        if hi > 16:
            raise RuntimeError("no sliding found")
    while hi - lo > tol:
        mid = (lo + hi) / 2
        if slides(model, rest, mid * direction, length, **kwargs):
            hi = mid
        else:
            lo = mid
    return lo
