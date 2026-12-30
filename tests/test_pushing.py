import numpy as np
import pytest

from patchfriction import limit, push, pushing, replay

H, R = pushing.HALF, pushing.TIP


def mujoco_push(layout, offset, **friction):
    """Block pose after a straight 10 cm push at ``offset`` from its middle."""
    env = pushing.Push([pushing.LAYOUTS[layout]], **friction)
    env.reset([0, 0, 0, -H - R - 0.001, offset])
    for _ in range(20):
        env.step(np.array([0.5, 0.0]))
    return np.array(env.pose())


def slow_push(contact, offset, mu_pusher=0.3, step=0.00025):
    """The same push in the quasi-static model with a round pusher."""
    pose, held = np.zeros(3), None
    for x in -H - R - 0.001 + np.arange(1, round(0.1 / step) + 1) * step:
        tip = np.array([x, offset])
        here = push.rot(pose[2]).T @ (tip - pose[:2])
        point = np.clip(here, -H, H)
        gap = np.linalg.norm(here - point)
        if gap >= R or gap == 0:
            held = None
            continue
        normal = (here - point) / gap
        move = -(R - gap) * normal
        if held is not None:
            tangent = np.array([-normal[1], normal[0]])
            move = move + ((point - held) @ tangent) * tangent
        pose = push.pose_along(pose, replay.pushed(contact, point, -normal, move, mu_pusher), 1.0)
        held = np.clip(push.rot(pose[2]).T @ (tip - pose[:2]), -H, H)
    return pose


@pytest.mark.parametrize("layout, contact", [
    ("corners", limit.points(pushing.square(H))),
    ("even", limit.points(pushing.grid(20))),
])
@pytest.mark.parametrize("offset", [0.015, 0.03])
def test_mujoco_push_matches_the_slow_push_model(layout, contact, offset):
    got, want = mujoco_push(layout, offset), slow_push(contact, offset)
    assert np.allclose(got[:2], want[:2], atol=0.003)
    assert got[2] == pytest.approx(want[2], abs=np.radians(3))


def test_an_even_face_turns_much_more_than_corners():
    assert mujoco_push("even", 0.03)[2] / mujoco_push("corners", 0.03)[2] > 1.5


@pytest.mark.parametrize("layout", ["corners", "even"])
def test_floor_friction_hardly_changes_the_push(layout):
    low, high = (mujoco_push(layout, 0.03, mu=mu) for mu in (0.1, 1.0))
    assert np.allclose(low[:2], high[:2], atol=0.003)
    # a few degrees of jitter, against more than 20 between the two layouts
    assert low[2] == pytest.approx(high[2], abs=np.radians(6))


def test_success_needs_position_and_heading():
    env = pushing.Push([pushing.LAYOUTS["corners"]])
    for state, ok in (([0, 0, 0], True), ([0.02, 0, 0], False), ([0, 0, 0.2], False)):
        env.reset([*state, 0.2, 0.2])
        assert env.success() is ok


def test_same_seed_same_episodes():
    a, b = (pushing.Push(pushing.RANDOM, seed=3) for _ in range(2))
    for _ in range(3):
        assert np.array_equal(a.reset(), b.reset())
        assert np.array_equal(a.step(np.array([1.0, 0.3]))[0], b.step(np.array([1.0, 0.3]))[0])
