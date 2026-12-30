"""A two-pad pinch grasp holding an object off its centre of mass.

Two fixed-orientation pads close along y with a constant force ``grip`` each. The
object's faces are larger than the pads, so each contact patch is a pad face.
Gravity is off; the object's weight is applied as a force along -z on a line
``offset`` metres to the side of the pad centres, as if the centre of mass were
there. The load does not change if the object turns, so sliding shows up as
acceleration, while soft-contact creep has a constant speed.
"""

import mujoco
import numpy as np
from scipy.optimize import brentq

from . import layout, limit

G = 9.81

XML = """
<mujoco>
  <option cone="{cone}" impratio="{impratio}" timestep="{timestep}" noslip_iterations="{noslip}"
          gravity="0 0 0"/>
  <worldbody>
    {pads}
    <body name="object">
      <freejoint/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{i} {i} {i}"/>
      <geom type="box" size="0.1 {half_width} 0.05" condim="3" friction="{mu} 0 0"/>
    </body>
  </worldbody>
  <actuator><motor joint="right"/><motor joint="left"/></actuator>
</mujoco>
"""

PAD = """
    <body name="{name}" pos="0 {y} 0">
      <joint name="{name}" type="slide" axis="0 {axis} 0"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="1e-6 1e-6 1e-6"/>
      {geoms}
    </body>"""


def pad_geoms(kind, a, side, mu, thickness=0.004, ball=0.001):
    """Geoms of one pad. ``side`` is +1 or -1, the pad's side of the object.

    ``kind`` is ``box`` (square face of half side ``a``), ``cylinder`` (round
    face of radius ``a``) or an (n, 2) array of contact points on the face.
    """
    attrs = f'condim="3" friction="{mu} 0 0"'
    if isinstance(kind, str):
        if kind == "box":
            return f'<geom type="box" size="{a} {thickness} {a}" {attrs}/>'
        return f'<geom type="cylinder" size="{a} {thickness}" euler="90 0 0" {attrs}/>'
    tip = -side * (thickness - ball)  # sphere centre, so it reaches the face
    return "\n".join(f'<geom type="sphere" size="{ball}" pos="{x} {tip} {z}" {attrs}/>'
                     for x, z in np.asarray(kind))


def build(kind, ratio=0.25, a=0.008, grip=5.0, mu=0.5, cone="elliptic", impratio=1,
          noslip=0, timestep=0.002, pad_mass=0.02, half_width=0.01, thickness=0.004):
    """Model and its settled data: pads closed on the object, no load yet.

    ``ratio`` is weight / (2 mu grip), the share of the grip's straight-pull
    friction that the weight uses. The object's mass follows from it.
    """
    mass = ratio * 2 * mu * grip / G
    pads = "".join(
        PAD.format(name=name, y=side * (half_width + thickness), axis=-side, mass=pad_mass,
                   geoms=pad_geoms(kind, a, side, mu, thickness))
        for name, side in (("right", 1), ("left", -1)))
    model = mujoco.MjModel.from_xml_string(XML.format(
        pads=pads, mass=mass, i=mass * 0.05**2, half_width=half_width, mu=mu,
        cone=cone, impratio=impratio, noslip=noslip, timestep=timestep))
    data = mujoco.MjData(model)
    data.ctrl[:] = grip
    for _ in range(round(1.0 / timestep)):
        mujoco.mj_step(model, data)
    return model, data


def contact_xz(data, side=1):
    """Contact points on one pad, in the pinch plane, shape (ncon, 2)."""
    return np.array([c.pos[[0, 2]] for c in data.contact[: data.ncon] if side * c.pos[1] > 0])


def load(model, data, offset):
    """Put the object's weight on a line ``offset`` metres beside the pads."""
    obj = model.body("object").id
    weight = model.body_mass[obj] * G
    x = data.qpos[model.jnt_qposadr[model.body_jntadr[obj]]]
    data.xfrc_applied[obj] = [0, 0, -weight, 0, weight * (offset - x), 0]


def slides(model, rest, offset, a, duration=1.0, threshold=0.02, speed=0.1):
    """True if the object keeps accelerating, or slides faster than ``speed``, with
    its weight ``offset`` metres off.

    That line stays fixed to the pads, so the torque on the object is updated as
    it moves.
    """
    d = mujoco.MjData(model)
    d.qpos[:], d.qvel[:], d.ctrl[:] = rest.qpos, rest.qvel, rest.ctrl
    d.qacc_warmstart[:] = rest.qacc_warmstart
    obj = model.body("object").id
    adr = model.body_dofadr[obj]
    scale = [model.body_mass[obj], model.body_mass[obj], model.body_inertia[obj, 1] / a]
    full = 2 * model.geom_friction[0, 0] * rest.ctrl[0]  # friction of both pads
    half = round(duration / model.opt.timestep / 2)
    speeds = []
    for _ in range(2):
        travelled = 0.0
        for _ in range(half):
            load(model, d, offset)
            mujoco.mj_step(model, d)
            v = d.qvel[adr : adr + 6]
            rim = np.hypot(v[0], v[2]) + a * abs(v[4])
            if rim > 0.5:
                return True
            travelled += rim
        speeds.append(d.qvel[adr : adr + 6][[0, 2, 4]].copy())
    accel = (speeds[1] - speeds[0]) / (half * model.opt.timestep)
    # Force left over after friction; the spin part is a torque divided by a.
    return np.linalg.norm(accel * scale) > threshold * full or travelled / half > speed


def max_offset(model, rest, a, tol=0.005, **kwargs):
    """Largest weight offset held, divided by ``a``."""
    def held(k):
        return not slides(model, rest, k * a, a, **kwargs)

    if not held(0.0):
        return 0.0
    lo, hi = 0.0, 1.0
    while held(hi):
        lo, hi = hi, 2 * hi
        if hi > 512:
            raise RuntimeError("no sliding found")
    while hi - lo > tol * max(1.0, lo):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if held(mid) else (lo, mid)
    return lo


def swing_speed(model, rest, offset, duration=1.0):
    """Mean turning speed (rad/s) over ``duration`` with the weight ``offset`` off."""
    d = mujoco.MjData(model)
    d.qpos[:], d.qvel[:], d.ctrl[:] = rest.qpos, rest.qvel, rest.ctrl
    adr = model.body_dofadr[model.body("object").id]
    steps = round(duration / model.opt.timestep)
    turned = 0.0
    for _ in range(steps):
        load(model, d, offset)
        mujoco.mj_step(model, d)
        turned += d.qvel[adr + 4] * model.opt.timestep
    return abs(turned) / duration


def predicted_offset(contact, ratio, a):
    """Coulomb prediction of ``max_offset`` for friction shared over ``contact``.

    Both pads see the same twist, so ``contact`` describes either of them.
    """
    def excess(beta):
        return limit.capacity(contact, beta, a) * np.cos(beta) - ratio

    if excess(0.0) <= 0:
        return 0.0
    return np.tan(brentq(excess, 0.0, np.pi / 2 - 1e-4, xtol=1e-8))


def uniform(kind, a):
    """Uniform-pressure patch of a ``box`` or ``cylinder`` pad."""
    return limit.rectangle(a, a, 200) if kind == "box" else limit.disc(a, 200)


def inset(a):
    """The 4-point square layout from the flat-floor study."""
    return layout.corners(0.57 * a)
