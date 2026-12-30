"""Resting depth with pyramidal and elliptic cones."""

import pytest

from patchfriction.sinking import rest_depth, stiffness_ratio

FIXED = (0.9, 0.9, 0.001)  # impedance that does not change with depth


@pytest.mark.parametrize("mu, impratio, condim", [
    (1.0, 1, 3), (0.5, 1, 3), (0.2, 1, 3), (1.5, 1, 3), (0.3, 10, 3), (1.0, 1, 4), (0.5, 1, 6),
])
@pytest.mark.parametrize("shape", ["sphere", "box"])
def test_pyramidal_sinks_less_by_the_stiffness_ratio(mu, impratio, condim, shape):
    kwargs = {"mu": mu, "impratio": impratio, "condim": condim, "shape": shape, "solimp": FIXED}
    ratio = rest_depth("elliptic", **kwargs) / rest_depth("pyramidal", **kwargs)
    assert ratio == pytest.approx(stiffness_ratio(mu, impratio, condim), rel=0.01)


@pytest.mark.parametrize("mu", [0.3, 1.0])
def test_elliptic_depth_is_closed_form_and_ignores_friction(mu):
    # g * timeconst^2 * (1 - d)
    assert rest_depth("elliptic", mu, solimp=FIXED) == pytest.approx(9.81 * 0.02**2 * 0.1, rel=0.01)


def test_default_impedance_keeps_the_direction_and_rough_size():
    ratio = rest_depth("elliptic", 0.5) / rest_depth("pyramidal", 0.5)
    assert 5 < ratio < stiffness_ratio(0.5)
