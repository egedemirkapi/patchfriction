# patchfriction

How much friction torque does a flat contact really hold in MuJoCo?

A flat face pressed on a flat floor resists sliding and twisting over its whole
area. MuJoCo represents it by a few points on the rim (4 box corners, 3 points
around a cylinder). Pushing comes out right. Twisting does not: **a square face
holds 1.86 times the torque of a uniformly pressed square (elliptic cone; 1.71
with the default pyramidal cone), a disc 1.51 times (1.35 pyramidal).**

This repo has:

- the exact Coulomb limit surface of a patch or of a set of points (`limit.py`),
- a breakaway test that measures what MuJoCo actually holds (`rig.py`),
- replacement contact points that bring the error down (`layout.py`).

## Results

Load held without sliding, divided by `mu * m * g` (times the half side or
radius for torques). `beta` = 0 is a push, 90 a twist, 45 an equal mix.
MuJoCo 4.2.0; 3.8.1 agrees except for the cylinder's flat geom (twist 0.97
elliptic, mixed 0.86).

| face | beta | uniform patch | Coulomb at MuJoCo's points | MuJoCo pyramidal | MuJoCo elliptic |
| --- | --- | --- | --- | --- | --- |
| box | 0 | 1.000 | 1.000 | 1.021 | 1.021 |
| box | 45 | 0.813 | 1.074 | 0.926 | 1.074 |
| box | 90 | 0.765 | 1.414 | 1.305 | 1.424 |
| cylinder | 0 | 1.000 | 1.000 | 1.020 | 1.018 |
| cylinder | 45 | 0.744 | 0.875 | 0.785 | 0.906 |
| cylinder | 90 | 0.667 | 1.000 | 0.902 | 1.008 |

So with elliptic cones MuJoCo does what Coulomb friction at its contact points
predicts (within 4 %), and the error is mostly *where the points are*.

- The box twist ratio is the same (1.85 to 1.86) from 20 g to 1 kg, mu 0.2 to
  1.0 and half side 3 to 8 cm; 1.96 for a 1 cm half side.
- `condim=4` torsional friction only adds torque (1.95 instead of 1.42 with
  coefficient 0.02), so it cannot correct this.
- With the pyramidal cone a push at 45 degrees to the contact frame holds only
  0.73 of `mu m g`.
- Changing the time step, `impratio`, the run length or the sliding threshold
  moves the box results by 4 % at most.

## Repair: move the points

Replace the flat face, for contact with the support, by 4 small spheres:
at `+-0.57 a` for a square of half side `a`, on a circle of radius `0.70 a` for a
disc. The worst error over all push/twist mixes drops from 85 % to 6 % (square)
and from 50 % to 6 % (disc) in Coulomb theory. In MuJoCo:

| face | layout | twist pyr / ell | mixed pyr / ell |
| --- | --- | --- | --- |
| square, target | uniform patch | 0.765 | 0.813 |
| square | flat geom | 1.305 / 1.424 | 0.926 / 1.074 |
| square | 4 inset spheres | 0.744 / 0.814 | 0.723 / 0.822 |
| disc, target | uniform patch | 0.667 | 0.744 |
| disc | flat geom | 0.902 / 1.008 | 0.785 / 0.906 |
| disc | 4 inset spheres | 0.693 / 0.709 | 0.646 / 0.760 |

**The price:** the support polygon shrinks, so the body tips more easily (the
square's supported half width goes from `a` to `0.57 a`).

**What did not work:** keeping the corners and adding points near the centre.
In theory it cuts the worst error to 13 % and keeps the support. In MuJoCo the
twist torque does not go down at all: as the corners start to slide, the soft friction cone pushes the body
up by microns and the sliding corners take the weight off the sticking centre
points (their share falls from 50 % to under 5 %, see `tests/test_rig.py`).

## Use

```python
from patchfriction import layout, rig

geoms = rig.feet(layout.corners(0.57 * 0.03))  # MJCF for a 6 cm square face
model = rig.build(geoms, cone="elliptic")
rig.breakaway(model, beta=3.14159 / 2, length=0.03)  # about 0.81
```

```
pip install -e . pytest
pytest                      # reference checks and the main claims
python experiments/run.py   # every number above, about 5 minutes
```

## Limits

- "Uniform patch" is an assumption. Real flat surfaces are never exactly flat;
  one that is slightly hollow touches on its rim and behaves like MuJoCo's
  points. A rounded (Hertz) contact holds *less* torque than a uniform one.
  `limit.capacity` takes any weighted points, so other pressures can be used.
- Simulation only. No real friction measurements.
- A flat floor, a resting body, the centre of mass in the contact plane. No
  gripper pinch and no load transfer yet.
- The layouts assume equal loads on the spheres.

## Related

The limit surface is classical (Goyal, Ruina and Papadopoulos 1991; Howe and
Cutkosky 1996). Drake's hydroelastic contact integrates friction over a patch
instead of using rim points. MuJoCo's documentation describes torsional friction
as a model of patch size. I did not find a published measurement of the error of
MuJoCo's multi-point patches, which is what this adds.
