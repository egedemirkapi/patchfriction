import numpy as np
import pytest

from patchfriction import layout, limit

A = 0.03
SQUARE = (np.sqrt(2) + np.arcsinh(1)) / 3  # mean distance from centre, half side 1


def test_disc_spin_matches_closed_form():
    assert limit.capacity(limit.disc(A, 200), np.pi / 2, A) == pytest.approx(2 / 3, rel=1e-4)


def test_square_spin_matches_closed_form():
    patch = limit.rectangle(A, A, 200)
    assert limit.capacity(patch, np.pi / 2, A) == pytest.approx(SQUARE, rel=1e-4)


@pytest.mark.parametrize("heading", [0.0, 0.3, np.pi / 4])
def test_pure_push_is_coulomb(heading):
    assert limit.capacity(limit.disc(A, 100), 0.0, A, heading) == pytest.approx(1, rel=1e-4)


def test_corners_spin():
    contact = limit.points(layout.corners(A))
    assert limit.capacity(contact, np.pi / 2, A) == pytest.approx(np.sqrt(2), rel=1e-4)


def test_capacity_does_not_exceed_brute_force():
    """The minimiser must do at least as well as sampling twists."""
    patch = limit.points(layout.corners(A))
    beta = 0.7
    d = np.array([np.cos(beta), 0, A * np.sin(beta)])
    sampled = []
    for q in np.random.default_rng(0).normal(size=(20000, 3)):
        q[2] /= A
        if d @ q > 1e-9:
            sampled.append(-limit.wrench(patch, q) @ q / (d @ q))
    assert limit.capacity(patch, beta, A) <= min(sampled) + 1e-9
