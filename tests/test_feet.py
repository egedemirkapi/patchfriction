"""The flat geom standing on small inset spheres."""

import numpy as np
import pytest

from patchfriction import layout, rig

A = 0.03
XY = layout.corners(0.57 * A)


def footed(gap):
    geoms, height = rig.footed("box", A, XY, gap)
    return rig.build(geoms, height=height, cone="elliptic")


def test_only_the_feet_touch_and_twist_matches_the_inset_spheres():
    model = footed(2e-4)
    data = rig.settle(model)
    assert data.ncon == 4
    assert rig.rest_depth(model, data) < 2e-4
    assert rig.breakaway(model, np.pi / 2, A) == pytest.approx(0.81, rel=0.03)


def test_gap_smaller_than_the_sinking_depth_does_not_work():
    model = footed(2e-5)
    assert rig.settle(model).ncon == 8
    assert rig.breakaway(model, np.pi / 2, A) > 1.1


@pytest.mark.parametrize("model, stands", [
    (rig.build(rig.face("box", A), cone="elliptic"), True),
    (rig.build(rig.feet(XY), cone="elliptic"), False),
    (footed(2e-4), True),
], ids=["flat", "spheres", "footed"])
def test_footed_face_keeps_the_tipping_support(model, stands):
    """A push between the two tipping limits (0.57 and 1 of m g a / arm)."""
    rest, arm = rig.settle(model), 4 * A
    push = 0.8 * model.body_mass[1] * 9.81 * A / arm
    assert bool(rig.max_tilt(model, rest, push, arm) < 10) is stands
