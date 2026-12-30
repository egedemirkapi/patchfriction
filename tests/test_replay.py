import mujoco
import numpy as np
import pytest

from patchfriction import limit, push, replay

CORNERS = limit.points(push.TRIANGLE)
START = np.zeros(3)
# towards the lower leg (y = -0.05), straight up, 15 mm past first touch
TIMES = np.linspace(0, 6, 100)


def straight(x, depth=0.015):
    return np.stack([np.full(100, x), np.linspace(-0.052, -0.05 + depth, 100)], 1)


def test_push_through_the_centre_only_translates():
    pose = replay.quasistatic(CORNERS, START, straight(0.0), mu_pusher=0.3)
    assert pose == pytest.approx([0, 0.015, 0], abs=1e-4)


@pytest.mark.parametrize("x, sign", [(0.03, 1), (-0.03, -1)])
def test_off_centre_push_turns_away(x, sign):
    pose = replay.quasistatic(CORNERS, START, straight(x), mu_pusher=0.3)
    assert sign * pose[2] > 0.02


def test_pushed_point_stays_on_the_pusher():
    path = straight(0.03)
    pose = replay.quasistatic(CORNERS, START, path, mu_pusher=0.3)
    depth, _ = replay.face(push.rot(pose[2]).T @ (path[-1] - pose[:2]))
    assert abs(depth) < 3e-4


def test_slippery_pusher_slides_along_the_face():
    path = straight(0.03)
    rough = replay.quasistatic(CORNERS, START, path, mu_pusher=1.0)
    smooth = replay.quasistatic(CORNERS, START, path, mu_pusher=0.0)
    assert replay.error(rough, smooth) > 0.001


def test_tight_mujoco_settings_follow_the_quasistatic_push():
    ideal = replay.quasistatic(CORNERS, START, straight(0.03), mu_pusher=0.3)
    m = replay.model(push.TRIANGLE, 0.3, noslip=20, pusher_time=0.001, timestep=0.0005)
    assert replay.error(replay.run(m, START, TIMES, straight(0.03)), ideal) < 0.0015


def test_elliptic_cone_lets_the_default_pusher_contact_sink():
    deep = {}
    for cone, impratio in (("pyramidal", 1), ("elliptic", 10)):
        depths = []
        m = replay.model(push.TRIANGLE, 0.3, cone=cone, impratio=impratio)
        replay.run(m, START, TIMES, straight(0.0), depths=depths)
        deep[cone] = max(depths)
    assert deep["elliptic"] > 0.003, mujoco.__version__
    assert deep["pyramidal"] < 0.0015, mujoco.__version__
