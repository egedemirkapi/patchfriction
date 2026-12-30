import importlib.util
from pathlib import Path

import mujoco
import numpy as np
import pytest

from patchfriction import limit, push


def make_push(contact, twist, start=(0.4, 0.2, 0.7), heading=1.1):
    """A log of one quasi-static push with a known twist and wrench."""
    start = np.array(start)
    twist = np.array(twist)
    wrench = push.predict(contact, twist) * 5.0  # any friction level
    force = wrench[:2]
    # a pusher point whose moment arm gives the wanted moment
    point = wrench[2] / (force @ force) * np.array([force[1], -force[0]])

    def pose_row(pose):
        half = pose[2] / 2
        origin = pose[:2] - push.rot(pose[2]) @ push._CENTRE_IN_MOCAP
        return [*(1000 * origin), 0, np.cos(half), 0, 0, np.sin(half)]

    rows_force, rows_tip = [], []
    for i in range(200):
        t = i * 0.01
        pose = push.pose_along(start, twist, max(i - 100, 0) / 99)
        world = push.rot(pose[2]) @ force if i >= 100 else np.zeros(2)
        sensor = -np.linalg.solve(push._TOOL, push.rot(heading).T @ world)
        tip = pose[:2] + push.rot(pose[2]) @ point
        rows_force.append([t, *sensor])
        rows_tip.append([t, *(1000 * tip), 0, np.cos(heading / 2), 0, 0, np.sin(heading / 2)])
    end = push.pose_along(start, twist, 1.0)
    numbers = [1, *pose_row(start), *pose_row(end), 200, *np.ravel(rows_force), 200,
               *np.ravel(rows_tip)]
    return " ".join(f"{v:.12g}" for v in numbers), wrench


def test_log_gives_back_twist_and_wrench():
    contact = push.triangle(n=30)
    true = np.array([0.008, 0.003, 0.12])
    text, wrench = make_push(contact, true)
    twist, measured = push.measure(push.parse(text)[0])
    assert twist == pytest.approx(true, abs=1e-9)
    assert measured == pytest.approx(wrench, rel=1e-6)


def test_still_object_is_dropped():
    text, _ = make_push(push.triangle(n=10), [0.0005, 0.0, 0.0])
    assert push.measure(push.parse(text)[0]) is None


@pytest.mark.parametrize("contact", [push.triangle(n=30), limit.points(push.TRIANGLE)])
def test_predicted_twist_inverts_predicted_wrench(contact):
    for twist in ([1, 0, 0], [0.3, -0.5, 8.0], [-0.2, 0.9, -5.0]):
        twist = np.array(twist, float)
        back = push.predict_twist(contact, push.predict(contact, twist))
        assert push.twist_angle(twist, back) < 0.5


def test_triangle_is_centred_and_even():
    xy, w = push.triangle(n=60)
    assert len(xy) == 3600
    assert w @ xy == pytest.approx([0, 0], abs=1e-12)
    # second moment of this triangle about its centroid, b^2 / 9 for legs b
    assert w @ (xy**2).sum(axis=1) == pytest.approx(0.15**2 / 9, rel=1e-3)


def test_supported_loads_balance():
    feet = np.array([[-0.04, -0.04], [0.04, -0.04], [-0.02, 0.08]])
    xy, load = push.supported(feet)
    assert load.sum() == pytest.approx(1)
    assert load @ xy == pytest.approx([0, 0], abs=1e-12)
    assert (load > 0).all()


def real_push():
    path = Path(__file__).parents[1] / "experiments" / "real_push.py"
    spec = importlib.util.spec_from_file_location("real_push", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_fit_finds_the_corner_share_that_made_the_pushes():
    module = real_push()
    true = module.blend(0.3)
    twists = np.random.default_rng(1).normal(size=(8, 3)) * [1, 1, 10]
    measured = [(t, push.predict(true, t)) for t in twists]
    share, (low, high) = module.fit_share(measured, np.linspace(0, 1, 11), draws=50)
    assert share == pytest.approx(0.3)
    assert low == pytest.approx(0.3) and high == pytest.approx(0.3)


@pytest.mark.xfail((3, 7) <= tuple(map(int, mujoco.__version__.split(".")[:2])) < (4, 0),
                   reason="MuJoCo 3.7-3.10 gives this mesh two contacts and it creeps",
                   strict=True)
def test_mujoco_puts_the_flat_block_on_its_three_corners():
    module = real_push()
    contacts = module.mujoco_contacts()
    assert len(contacts) == 3
    assert contacts[:, 2] == pytest.approx(1.518 * 9.81 / 3, rel=1e-3)
    for corner in push.TRIANGLE:
        assert np.linalg.norm(contacts[:, :2] - corner, axis=1).min() < 1e-4
