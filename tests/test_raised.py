"""Centre of mass above the floor: a horizontal load also shifts weight."""

import numpy as np
import pytest

from patchfriction import layout, limit, rig

A = 0.03
XY = layout.corners(0.57 * A)
PATCH = limit.rectangle(A, A, 120)
MOSTLY_TWIST = 3 * np.pi / 8


def footed(com, mu):
    geoms, height = rig.footed("box", A, XY, 2e-4, mu=mu)
    return rig.build(geoms, height=height, mu=mu, cone="elliptic", com=com)


def test_shifted_load_is_linear_while_everything_touches():
    xy, w = limit.shifted(PATCH, [0.2 * A, 0])
    assert w == pytest.approx(PATCH[1] * (1 + 3 * 0.2 * xy[:, 0] / A), rel=1e-3)


def test_shifted_load_lifts_the_far_side():
    """Beyond a / 3 the pressure is a wedge of length 3 (a - e) from the near edge."""
    e = 0.6 * A
    xy, w = limit.shifted(PATCH, [e, 0])
    assert w @ xy == pytest.approx([e, 0], abs=1e-9)
    start = A - 3 * (A - e)
    assert np.all(w[xy[:, 0] < start - A / 50] == 0)
    assert np.all(w[xy[:, 0] > start + A / 50] > 0)
    assert limit.shifted(PATCH, [1.01 * A, 0]) is None


def test_no_height_no_shift():
    assert limit.capacity_raised(PATCH, np.pi / 4, A, 0.0) == pytest.approx(
        limit.capacity(PATCH, np.pi / 4, A), abs=1e-4)


@pytest.mark.parametrize("com, mu", [(0.01, 1.0), (0.02, 0.5)])
def test_spheres_and_footed_face_start_sliding_near_the_reference(com, mu):
    ref = limit.capacity_raised(PATCH, MOSTLY_TWIST, A, mu * com)
    spheres = rig.build(rig.feet(XY, mu=mu), mu=mu, cone="elliptic", com=com)
    for model in (spheres, footed(com, mu)):
        assert rig.breakaway(model, MOSTLY_TWIST, A) == pytest.approx(ref, rel=0.05)


def test_a_steady_slide_on_a_catching_edge_is_not_counted_as_held():
    """The face catches the rocking body, which then slides at constant speed."""
    model = footed(0.01, 1.0)
    onset = rig.breakaway(model, MOSTLY_TWIST, A)
    runaway = rig.breakaway(model, MOSTLY_TWIST, A, speed=0.5)
    assert runaway > 1.25 * onset
