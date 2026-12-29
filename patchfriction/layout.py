"""Contact point layouts whose friction matches a uniform-pressure patch.

MuJoCo puts the contacts of a flat face on its rim. These layouts move the
friction to where a pressed flat surface would have it. All points carry the
same load, which holds for equal spheres under a flat, centred, resting body.
"""

import numpy as np

from . import limit

BETAS = np.linspace(0, np.pi / 2, 10)


def corners(half):
    return half * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], float)


def ring(radius, n=4):
    t = 2 * np.pi * np.arange(n) / n
    return radius * np.stack([np.cos(t), np.sin(t)], -1)


def error(xy, patch, length, headings=(0, np.pi / 8, np.pi / 4)):
    """Relative error in held load, shape (len(BETAS), len(headings))."""
    return np.array([[limit.capacity(limit.points(xy), b, length, h)
                      / limit.capacity(patch, b, length, h) - 1
                      for h in headings] for b in BETAS])


def best(family, values, patch, length, **kwargs):
    """The member of ``family(value)`` with the smallest worst-case error."""
    worst = [np.abs(error(family(v), patch, length, **kwargs)).max() for v in values]
    i = int(np.argmin(worst))
    return values[i], family(values[i]), worst[i]
