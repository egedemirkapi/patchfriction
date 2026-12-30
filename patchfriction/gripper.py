"""Twist torque that the gripper of a real robot model can hold.

The gripper comes from a MuJoCo Menagerie model. Every joint outside the jaws is
removed, gravity is off, and the jaws close on a free flat plate with the
model's own actuator, contact and solver settings. A torque about the pinch axis
is then raised until the plate spins.

The result is reported as a radius: torque / sum(mu * normal force at rest). It
mostly describes how the friction is spread out; a uniformly pressed square of
16 x 16 mm has a radius of 6.1 mm. Where the jaw force rises while the plate is
twisted, the radius includes that and depends on the grip force (see `load`).
"""

import copy
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import minimize

PLATE_HALF = 0.025  # half width of the plate, m
PLATE_MASS = 0.05
SPIN = 2.0  # rad/s: a mean speed above this is a spin, below it soft creep
LEFTOVER = 0.01  # share of the torque that may go into speeding the plate up


@dataclass(frozen=True)
class Gripper:
    name: str
    xml: str  # inside the Menagerie folder
    joints: tuple[str, ...] | None  # jaw joints; None keeps every joint
    actuator: str
    left: tuple  # (body, geom name prefix or prefixes) of one jaw's pad; "" = its boxes
    right: tuple


def _quat_from_z(axis, roll=0.0):
    """Quaternion that turns z onto axis, then rolls about it."""
    quat, turn, out = np.zeros(4), np.zeros(4), np.zeros(4)
    mujoco.mju_quatZ2Vec(quat, axis)
    mujoco.mju_axisAngle2Quat(turn, axis, roll)
    mujoco.mju_mulQuat(out, turn, quat)
    return out


def load(gripper: Gripper, menagerie: str | Path, plate_pose=None, thickness=0.008):
    """The gripper with its arm held rigid, plus the plate if a pose is given.

    The pads collide with the plate and nothing else collides. Removing joints
    welds bodies together, which would otherwise switch on contacts between
    neighbouring parts that the full model filters out.
    """
    spec = mujoco.MjSpec.from_file(str(Path(menagerie) / gripper.xml))
    removed = set()
    if gripper.joints is not None:
        removed = {j.name for j in spec.joints} - set(gripper.joints)
    for key in list(spec.keys):
        spec.delete(key)
    for actuator in list(spec.actuators):
        if actuator.name != gripper.actuator:
            spec.delete(actuator)
    for sensor in list(spec.sensors):
        spec.delete(sensor)
    for equality in list(spec.equalities):
        if {equality.name1, equality.name2} & removed:
            spec.delete(equality)
    for joint in list(spec.joints):
        if joint.name in removed:
            spec.delete(joint)
    if plate_pose is not None:
        pos, quat = plate_pose
        body = spec.worldbody.add_body(name="plate", pos=pos, quat=quat)
        body.add_freejoint()
        # Low friction and condim 3, so the pad's own contact settings win.
        body.add_geom(
            name="plate",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[PLATE_HALF, PLATE_HALF, thickness / 2],
            mass=PLATE_MASS,
            friction=[0.1, 0.0001, 0.0001],
            condim=3,
        )
    model = spec.compile()
    model.opt.gravity[:] = 0
    pads = pad_geoms(model, gripper.left) + pad_geoms(model, gripper.right)
    plate = model.geom("plate").id if plate_pose is not None else -1
    for g in range(model.ngeom):
        if g != plate:
            model.geom_contype[g] = 1 if g in pads else 0
            model.geom_conaffinity[g] = 0
    if plate >= 0:
        model.geom_contype[plate], model.geom_conaffinity[plate] = 0, 1
    return model


def pad_geoms(model, pad):
    body, prefix = pad
    body_id = model.body(body).id
    ids = [
        g
        for g in range(model.ngeom)
        if model.geom_bodyid[g] == body_id
        and model.geom(g).name.startswith(prefix)
        and (
            prefix
            or (
                model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
                and (model.geom_contype[g] or model.geom_conaffinity[g])
            )
        )
    ]
    if not ids:
        raise ValueError(f"no collision geom {prefix!r} on body {body!r}")
    return ids


def _centre(model, data, ids):
    """Middle of the world bounding box of some geoms."""
    corners = []
    for g in ids:
        mid, half = model.geom_aabb[g][:3], model.geom_aabb[g][3:]
        rot = data.geom_xmat[g].reshape(3, 3)
        for sign in np.ndindex(2, 2, 2):
            local = mid + half * (2 * np.array(sign) - 1)
            corners.append(data.geom_xpos[g] + rot @ local)
    return (np.min(corners, axis=0) + np.max(corners, axis=0)) / 2


def _settle(model, ctrl, seconds):
    data = mujoco.MjData(model)
    data.ctrl[:] = ctrl
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return data


def _gap(model, data, gripper):
    """Shortest distance between the two pads."""
    return min(
        mujoco.mj_geomDistance(model, data, a, b, 0.5, None)
        for a in pad_geoms(model, gripper.left)
        for b in pad_geoms(model, gripper.right)
    )


def _centres(model, data, gripper):
    return (
        _centre(model, data, pad_geoms(model, gripper.left)),
        _centre(model, data, pad_geoms(model, gripper.right)),
    )


def _clear_start(gripper, model, jaw_qpos, axis):
    """qpos with the jaws at jaw_qpos and the plate slid along axis off the pads.

    A fixed jaw does not get out of the way, and a plate that starts inside it is
    thrown out of the gripper.
    """
    plate = model.geom("plate").id
    adr = model.jnt_qposadr[model.body("plate").jntadr[0]]
    data = mujoco.MjData(model)
    data.qpos[: len(jaw_qpos)] = jaw_qpos  # the plate's joint comes last
    for _ in range(20):
        mujoco.mj_forward(model, data)
        left, right = (
            min(
                mujoco.mj_geomDistance(model, data, g, plate, 0.1, None)
                for g in pad_geoms(model, side)
            )
            for side in (gripper.left, gripper.right)
        )
        if min(left, right) >= 0:
            return data.qpos.copy()
        if max(left, right) < 0:
            break
        # axis points from the left jaw to the right one
        data.qpos[adr : adr + 3] += (1e-4 - left if left < 0 else right - 1e-4) * axis
    raise RuntimeError("the open jaws overlap the plate")


def approach(gripper: Gripper, menagerie, thickness):
    """Jaw pose at which the pads are one plate thickness apart.

    Returns (closed command, open command, jaw data there, plate centre, pinch axis).
    """
    model = load(gripper, menagerie)
    ends = list(model.actuator_ctrlrange[0])
    gaps = [_gap(model, _settle(model, c, 1.5), gripper) for c in ends]
    closed, opened = (ends[0], ends[1]) if gaps[0] < gaps[1] else (ends[1], ends[0])
    if not min(gaps) < thickness < max(gaps):
        raise RuntimeError(f"gap goes from {min(gaps):.4f} to {max(gaps):.4f} m")
    low, high = closed, opened  # gap below and above the thickness
    for _ in range(10):
        mid = (low + high) / 2
        data = _settle(model, mid, 1.5)
        low, high = (mid, high) if _gap(model, data, gripper) < thickness else (low, mid)
    data = _settle(model, high, 1.5)
    left, right = _centres(model, data, gripper)
    # The pinch axis is the direction in which the jaws move apart.
    near_l, near_r = _centres(model, _settle(model, (high + closed) / 2, 1.5), gripper)
    axis = (right - near_r) - (left - near_l)
    return closed, opened, data, (left + right) / 2, axis / np.linalg.norm(axis)


def point_limit(points, normals, mu, mu_twist, axis):
    """Coulomb twist capacity of contact points with an elliptic friction cone.

    A contact with normal force N at distance r from the turning centre gives at
    most N * sqrt((mu r)^2 + mu_twist^2). The centre is the one with the least
    total, because the friction forces of a pure twist add to zero.
    """
    u = np.cross(axis, [1.0, 0, 0] if abs(axis[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    flat = np.column_stack([points @ u, points @ v])
    return float(
        minimize(
            lambda c: np.sum(
                np.abs(normals) * np.hypot(mu * np.linalg.norm(flat - c, axis=1), mu_twist)
            ),
            flat.mean(axis=0),
            method="Nelder-Mead",
            options={"xatol": 1e-7, "fatol": 1e-12, "maxiter": 2000},
        ).fun
    )


@dataclass(frozen=True)
class Grasp:
    radius: float  # measured twist torque / sum(mu N), m
    point_radius: float  # the same from Coulomb friction at the contact points, m
    torque: float  # breakaway torque, N m
    load: float  # sum(mu N) at 99 % of the breakaway torque over its value at rest
    force: float  # normal force per jaw, N
    contacts: int
    condim: int
    loaded_point_radius: float  # point_radius with the normal forces near breakaway, m
    others: tuple  # bodies whose other geoms overlap the plate


def measure(
    gripper: Gripper, menagerie, tilt=0.0, roll=0.0, thickness=0.008, force=10.0, seconds=1.0
):
    """Close on the plate and find the torque at which it starts to spin.

    The jaws squeeze with `force` per jaw, or with all the model has if that is
    less. tilt turns the plate about an axis in its own plane before the jaws
    close, roll turns it about the pinch axis. The plate is free: the jaws start
    open, close on it over 1 s and hold for 2 s.
    """
    closed, opened, _, centre, axis = approach(gripper, menagerie, thickness)
    quat = _quat_from_z(axis, roll)
    if tilt:
        side = np.cross(axis, [1.0, 0, 0] if abs(axis[0]) < 0.9 else [0, 1.0, 0])
        turn, out = np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(turn, side / np.linalg.norm(side), tilt)
        mujoco.mju_mulQuat(out, turn, quat)
        quat = out
    model = load(gripper, menagerie, (centre, quat), thickness)
    plate = model.body("plate").id
    plate_geom = model.geom("plate").id
    dof = model.body_dofadr[plate]
    jaws_open = _settle(load(gripper, menagerie), opened, 1.5).qpos.copy()
    start_qpos = _clear_start(gripper, model, jaws_open, axis)

    def grip(ctrl):
        data = mujoco.MjData(model)
        data.qpos[:] = start_qpos
        closing = int(1.0 / model.opt.timestep)
        for k in range(3 * closing):
            data.ctrl[:] = opened + (ctrl - opened) * min(1.0, k / closing)
            mujoco.mj_step(model, data)
        total = 0.0
        wrench = np.zeros(6)
        for i in range(data.ncon):
            if plate_geom in (data.contact[i].geom1, data.contact[i].geom2):
                mujoco.mj_contactForce(model, data, i, wrench)
                total += wrench[0]
        return data, total / 2

    data, got = grip(closed)
    if got > 1.02 * force:
        low, high = opened, closed
        for _ in range(16):
            mid = (low + high) / 2
            data, got = grip(mid)
            if abs(got - force) < 0.02 * force:
                break
            low, high = (mid, high) if got < force else (low, mid)
    speed = np.linalg.norm(data.qvel[dof + 3 : dof + 6])
    if speed > 0.1:
        raise RuntimeError(f"plate does not come to rest, turns at {speed:.2f} rad/s")

    points, normals, mu, mu_twist, condim, touched = [], [], [], [], [], set()
    wrench = np.zeros(6)
    for i in range(data.ncon):
        con = data.contact[i]
        if plate_geom not in (con.geom1, con.geom2):
            continue
        mujoco.mj_contactForce(model, data, i, wrench)
        if wrench[0] <= 0:
            continue
        other = con.geom1 + con.geom2 - plate_geom
        touched.add(int(model.geom_bodyid[other]))
        points.append(con.pos.copy())
        normals.append(wrench[0])
        mu.append(con.friction[0])
        mu_twist.append(con.friction[2] if con.dim >= 4 else 0.0)
        condim.append(con.dim)
    jaws = {model.body(gripper.left[0]).id, model.body(gripper.right[0]).id}
    if touched != jaws:
        names = sorted(model.body(b).name for b in touched)
        raise RuntimeError(f"the plate should touch both pads, touches {names}")
    points, normals, mu, mu_twist = map(np.array, (points, normals, mu, mu_twist))
    friction = float(np.sum(mu * normals))
    pinch = data.xmat[plate].reshape(3, 3)[:, 2].copy()
    # Parts of the full model that would also be in the plate (their collisions are off).
    full = mujoco.MjModel.from_xml_path(str(Path(menagerie) / gripper.xml))
    collides = {
        full.geom(g).id
        for g in range(full.ngeom)
        if full.geom_contype[g] | full.geom_conaffinity[g]
    }
    pads = set(pad_geoms(model, gripper.left) + pad_geoms(model, gripper.right))
    assert plate_geom == full.ngeom, "geom ids of the two models must match"
    others = {
        model.body(model.geom_bodyid[g]).name
        for g in collides
        if g not in pads and mujoco.mj_geomDistance(model, data, g, plate_geom, 0.01, None) < -5e-4
    }
    theory = point_limit(points, normals, mu, mu_twist, pinch)

    def blew_up(state):
        # MuJoCo resets the state after this warning, which would look like rest.
        return state.warning[mujoco.mjtWarning.mjWARN_BADQACC].number > 0

    inertia = model.body_inertia[plate, 2]  # about the plate's normal

    def spins(torque):
        state = copy.copy(data)
        steps = int(seconds / model.opt.timestep)
        speed = []
        for k in range(steps):
            axis_now = state.xmat[plate].reshape(3, 3)[:, 2]
            state.xfrc_applied[plate, 3:] = torque * axis_now
            mujoco.mj_step(model, state)
            if blew_up(state) or np.linalg.norm(state.qvel[dof + 3 : dof + 6]) > 20 * SPIN:
                return True
            if k >= steps // 2:
                speed.append(np.linalg.norm(state.qvel[dof + 3 : dof + 6]))
        third, fourth = np.array_split(speed, 2)
        # Creep is steady. A plate that keeps speeding up is not held, however slow
        # it still is; a heavy or wide plate takes long to reach SPIN.
        leftover = inertia * (fourth.mean() - third.mean()) / (seconds / 4)
        return fourth.mean() > SPIN or leftover > LEFTOVER * torque

    low, high = 0.0, 2 * theory + 1e-3
    while not spins(high):
        low, high = high, 2 * high
    while high - low > 0.01 * high:
        mid = (low + high) / 2
        low, high = (low, mid) if spins(mid) else (mid, high)
    torque = (low + high) / 2

    # The jaw force can rise under twist: average it at 99 % of the breakaway
    # torque. Light contacts open and close from step to step, hence the mean.
    state = copy.copy(data)
    steps = int(0.5 / model.opt.timestep)
    loaded, limits, wrench = [], [], np.zeros(6)
    for k in range(steps):
        axis_now = state.xmat[plate].reshape(3, 3)[:, 2]
        state.xfrc_applied[plate, 3:] = 0.99 * torque * axis_now
        mujoco.mj_step(model, state)
        if blew_up(state):
            break
        if k >= steps // 2:
            now = []
            for i in range(state.ncon):
                con = state.contact[i]
                if plate_geom in (con.geom1, con.geom2):
                    mujoco.mj_contactForce(model, state, i, wrench)
                    if wrench[0] > 0:
                        twist = con.friction[2] if con.dim >= 4 else 0.0
                        now.append((*con.pos, wrench[0], con.friction[0], twist))
            now = np.array(now).reshape(-1, 6)
            total = float(np.sum(now[:, 3] * now[:, 4]))
            loaded.append(total)
            if total and (k % 10 == 0 or not limits):
                normal = state.xmat[plate].reshape(3, 3)[:, 2].copy()
                limit = point_limit(now[:, :3], now[:, 3], now[:, 4], now[:, 5], normal)
                limits.append((limit, total))

    if blew_up(state) or not sum(loaded):
        raise RuntimeError("the plate is lost just below the breakaway torque")

    return Grasp(
        radius=torque / friction,
        point_radius=theory / friction,
        torque=torque,
        load=float(np.mean(loaded) / friction),
        force=float(normals.sum() / 2),
        contacts=len(normals),
        condim=max(condim),
        loaded_point_radius=float(np.divide(*np.sum(limits, axis=0))),
        others=tuple(sorted(others)),
    )
