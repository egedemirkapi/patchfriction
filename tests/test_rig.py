"""Simulation checks of the main claims. They take about a minute."""

import mujoco
import numpy as np
import pytest

from patchfriction import layout, rig

A = 0.03


def test_box_face_holds_corner_torque():
    model = rig.build(rig.face("box", A), cone="elliptic")
    assert rig.breakaway(model, np.pi / 2, A) == pytest.approx(np.sqrt(2), rel=0.02)


def test_inset_spheres_are_near_the_uniform_patch():
    model = rig.build(rig.feet(layout.corners(0.57 * A)), cone="elliptic")
    assert rig.breakaway(model, np.pi / 2, A) == pytest.approx(0.765, rel=0.08)


def test_sliding_corners_take_load_from_sticking_centre():
    """Why adding central points does not lower the twist limit in MuJoCo."""
    xy = np.vstack([layout.corners(A), layout.ring(0.02 * A)])
    model = rig.build(rig.feet(xy))
    data = rig.settle(model)
    weight = model.body_mass[1] * 9.81

    def central_share():
        force, total = np.zeros(6), np.zeros(8)
        for k in range(data.ncon):
            mujoco.mj_contactForce(model, data, k, force)
            total[k] = force[0]
        centre = [np.hypot(*p) < 0.5 * A for p in rig.contact_xy(model, data)]
        return total[: data.ncon][centre].sum() / total.sum()

    mujoco.mj_forward(model, data)
    assert central_share() == pytest.approx(0.5, abs=0.02)
    data.xfrc_applied[1, 5] = 1.2 * 0.5 * weight * A
    for _ in range(500):
        mujoco.mj_step(model, data)
    assert central_share() < 0.05


@pytest.mark.parametrize("half", [0.01, 0.08])
def test_held_torque_does_not_depend_on_face_size(half):
    """A threshold on the angular acceleration, or a body whose inertia does not
    grow with its face, gives a size dependence that is not friction."""
    model = rig.build(rig.face("box", half), half=half)
    assert rig.breakaway(model, np.pi / 2, half) == pytest.approx(1.30, rel=0.02)
