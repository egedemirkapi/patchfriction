"""The pinch-grasp claims. Torques are about the pinch axis."""

import mujoco
import numpy as np
import pytest

from patchfriction import layout, limit, pinch

A = 0.008


@pytest.fixture(scope="module")
def corners():
    return limit.points(layout.corners(A))


def test_light_object_limit_is_the_twist_capacity(corners):
    """With almost no weight, offset * ratio tends to the pure-twist capacity."""
    assert pinch.predicted_offset(corners, 1e-3, A) * 1e-3 == pytest.approx(np.sqrt(2), rel=1e-3)
    square = (np.sqrt(2) + np.arcsinh(1)) / 3
    uniform = pinch.uniform("box", A)
    assert pinch.predicted_offset(uniform, 1e-3, A) * 1e-3 == pytest.approx(square, rel=1e-3)


def test_weight_above_grip_friction_cannot_be_held(corners):
    assert pinch.predicted_offset(corners, 1.01, A) == 0.0


def test_pads_carry_the_grip_force():
    _, rest = pinch.build("box", 0.25)
    assert rest.ncon == 8
    assert pinch.contact_xz(rest).shape == (4, 2)
    assert np.abs(pinch.contact_xz(rest)) == pytest.approx(A, rel=0.02)


@pytest.mark.parametrize("kwargs", [{}, {"noslip": 20}])
def test_square_pads_hold_about_twice_the_uniform_offset(corners, kwargs):
    model, rest = pinch.build("box", 0.25, **kwargs)
    held = pinch.max_offset(model, rest, A)
    assert held == pytest.approx(pinch.predicted_offset(corners, 0.25, A), rel=0.08)
    assert held > 1.8 * pinch.predicted_offset(pinch.uniform("box", A), 0.25, A)


def test_inset_spheres_are_near_the_uniform_pad():
    model, rest = pinch.build(pinch.inset(A), 0.25)
    uniform = pinch.predicted_offset(pinch.uniform("box", A), 0.25, A)
    assert pinch.max_offset(model, rest, A) == pytest.approx(uniform, rel=0.12)


def test_default_contacts_swing_and_noslip_stops_it():
    offset = 0.5 * pinch.predicted_offset(pinch.uniform("box", A), 0.25, A) * A
    soft = pinch.swing_speed(*pinch.build("box", 0.25), offset)
    noslip = pinch.swing_speed(*pinch.build("box", 0.25, noslip=20), offset)
    assert soft > 0.2
    assert noslip < 0.003  # 0.0020 on 3.2 and 3.3


def test_pad_load_shifts_towards_the_weight():
    """Why the sim holds slightly more than equal corner loads would."""
    model, rest = pinch.build("box", 0.5)
    data = mujoco.MjData(model)
    data.qpos[:], data.ctrl[:] = rest.qpos, rest.ctrl
    for _ in range(500):
        pinch.load(model, data, 2.4 * A)
        mujoco.mj_step(model, data)
    force, near, far = np.zeros(6), 0.0, 0.0
    for k in range(data.ncon):
        mujoco.mj_contactForce(model, data, k, force)
        x = data.contact[k].pos[0]
        near, far = near + force[0] * (x > 0), far + force[0] * (x < 0)
    assert near > 1.2 * far
