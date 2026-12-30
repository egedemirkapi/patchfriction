# patchfriction

How much friction torque does a flat contact really hold in MuJoCo?

A flat face pressed on a flat floor resists sliding and twisting over its whole
area. MuJoCo represents it by a few points on the rim (4 box corners, 3 points
around a cylinder). Pushing comes out right. Twisting does not: **a square face
holds 1.87 times the torque of a uniformly pressed square (elliptic cone; 1.71
with the default pyramidal cone), a disc 1.53 times (1.36 pyramidal).**

**A fix that leaves your geom alone:** add 4 small spheres that reach 0.2 mm
below the face. Twist torque comes close to the uniform patch and the object
tips over almost as late as before ([details](#repair-keep-the-geom-add-feet)).

This repo has:

- the exact Coulomb limit surface of a patch or of a set of points (`limit.py`),
- a breakaway test that measures what MuJoCo actually holds (`rig.py`),
- contact points that bring the error down (`layout.py`, `rig.footed`),
- a two-pad pinch grasp that holds an object off centre (`pinch.py`).

## Results

Load held without sliding, divided by `mu * m * g` (times the half side or
radius for torques). `beta` = 0 is a push, 90 a twist, 45 an equal mix.
MuJoCo 4.2.0; 3.8.1 agrees within 0.02, except 0.03 for the elliptic cylinder
at 45.

| face | beta | uniform patch | Coulomb at MuJoCo's points | MuJoCo pyramidal | MuJoCo elliptic |
| --- | --- | --- | --- | --- | --- |
| box | 0 | 1.000 | 1.000 | 1.021 | 1.021 |
| box | 45 | 0.813 | 1.074 | 0.939 | 1.080 |
| box | 90 | 0.765 | 1.414 | 1.307 | 1.434 |
| cylinder | 0 | 1.000 | 1.000 | 1.020 | 1.023 |
| cylinder | 45 | 0.744 | 0.875 | 0.795 | 0.887 |
| cylinder | 90 | 0.667 | 1.000 | 0.908 | 1.020 |

So with elliptic cones MuJoCo does what Coulomb friction at its contact points
predicts (within 4 %), and the error is mostly *where the points are*.

- The box twist ratio is the same (1.87) from 20 g to 1 kg, mu 0.2 to 1.0 and
  half side 1 to 8 cm.
- `condim=4` torsional friction only adds torque (1.97 instead of 1.43 with
  coefficient 0.02), so it cannot correct this.
- With the pyramidal cone a push at 45 degrees to the contact frame holds only
  0.73 of `mu m g`.
- Time step 0.5 to 5 ms, `impratio=10`, a 0.5 to 3 s run and a sliding threshold
  of 0.005 to 0.04 move the box results by 3.5 % at most.
- **Correction:** an earlier version gave 1.96 for a 1 cm half side. That came
  from the sliding test, which limited angular acceleration and so depended on
  the body's inertia. It now limits the leftover torque, and the test body has
  the inertia of a block with the face's size.

## Repair: keep the geom, add feet

Add 4 small spheres that reach a little below the flat face: at `+-0.57 a` for a
square of half side `a`, on a circle of radius `0.70 a` for a disc. At rest only
the spheres touch, so friction acts where a pressed flat surface would have it.
In Coulomb theory this cuts the worst error over all push/twist mixes from 85 %
to 6 % (square) and from 50 % to 6 % (disc).
When the body starts to tip, the face of the original geom catches it.

```xml
<!-- 6 cm box, 4 cm tall, mu 0.5: feet reaching 0.2 mm below its bottom face -->
<geom type="box" size="0.03 0.03 0.02" friction="0.5 0.005 0.0001"/>
<geom type="sphere" size="0.001" pos=" 0.0171  0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos="-0.0171  0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos="-0.0171 -0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos=" 0.0171 -0.0171 -0.0192" friction="0.5 0 0"/>
```

Square face, `a` = 3 cm. "Tipping" is the largest sudden horizontal push that
does not topple the body, 1 being what a face supported to its edge takes.

| shape | twist pyr / ell | mixed pyr / ell | tipping pyr / ell |
| --- | --- | --- | --- |
| uniform patch (target) | 0.765 | 0.813 | 1 |
| flat geom | 1.307 / 1.434 | 0.939 / 1.080 | 1.00 / 1.00 |
| 4 inset spheres alone | 0.744 / 0.824 | 0.717 / 0.826 | 0.57 / 0.57 |
| **flat geom on 0.2 mm feet** | 0.744 / 0.824 | 0.723 / 0.828 | 0.96 / 0.98 |
| flat geom on 0.5 mm feet | 0.744 / 0.824 | 0.717 / 0.822 | 0.90 / 0.93 |

For a disc on 0.2 mm feet, twist is 0.697 / 0.721 (target 0.667, flat geom
0.908 / 1.020) and mixed 0.650 / 0.762 (target 0.744): **with pyramidal cones
the mixed load comes out 13 % low**, where the flat geom was 7 % high.

**How deep must the feet reach?** Deeper than they sink at rest. That depth
depends on `solref`, not on mass: 27, 108 and 367 um for time constants of 0.01,
0.02 (default) and 0.04 s. At the default, a 100 um gap still gives twist 0.803 /
0.906 and 20 um gives 1.119 / 1.240; 200 um is enough. About twice the sinking
depth works; `rig.rest_depth` reads it from a settled model.

**Limits of the feet**

- Pressed down with an extra half of its weight, the body stays within 2 % of
  the values above. At one weight or more the face touches and the torque climbs
  back (elliptic twist 1.088 at five weights).
- The body can rock before the face catches it: up to 1.8 degrees (elliptic) or
  3.2 (pyramidal) at 0.9 of the tipping push.
- Not for gripper pads: under 2 to 5 N of grip, 20 g pads sink 0.8 to 1.5 mm, so
  the gap would have to be several times larger.
- Small faces tip earlier: with `a` = 1 cm, 0.95 (elliptic) and 0.89
  (pyramidal). Twist stays at 0.824 / 0.736.
- Tested with a flat floor and pushes along one face axis, not diagonal ones.
  The centre of mass is in the floor plane.

**What did not work:** keeping the corners and adding points near the centre.
In theory it cuts the worst error to 13 % and keeps the support. In MuJoCo the
twist torque does not go down at all: as the corners start to slide, the soft friction cone pushes the body
up by microns and the sliding corners take the weight off the sticking centre
points (their share falls from 50 % to under 5 %, see `tests/test_rig.py`).

## In a gripper: how far off centre can a grasp hold?

Two flat square pads (half side `a` = 8 mm) pinch an object whose weight acts to
one side of the grasp. It stays only if pad friction can carry both the weight
and its torque about the pinch axis. The largest offset held, in units of `a`,
for different weights (as a share of `2 * mu * grip`). Held means the object does
not speed up; the slow creep of soft contacts does not count as sliding.

| weight / (2 mu grip) | uniform pad | MuJoCo elliptic | MuJoCo pyramidal | 4 inset spheres, elliptic |
| --- | --- | --- | --- | --- |
| 0.1 | 7.60 | 14.25 | 10.19 | 8.22 |
| 0.25 | 2.92 | 5.56 | 4.08 | 3.19 |
| 0.5 | 1.24 | 2.49 | 2.02 | 1.40 |

**With elliptic cones MuJoCo holds 1.9 to 2.0 times the offset a uniformly
pressed pad could (1.3 to 1.6 with pyramidal).** For round pads of radius `a` on
4.2.0 it is 1.5 to 1.7 (elliptic).

- This is not soft-contact creep: `noslip_iterations=20` and `impratio=10` give
  the same limit (5.55 and 5.56 at 0.25).
- Time step, grip 2 to 10 N, `mu` 0.2 to 1, pad half side 4 to 16 mm and pad
  mass move it only between 5.47 and 5.62.
- At 0.5, MuJoCo holds 12 % more (square) than Coulomb friction at its contact
  points with equal loads would. The loads are not equal: they shift towards the
  weight's side while the object creeps.
- Below the limit, default contacts still creep: the object turns at 0.3 to
  0.5 rad/s at *half* the uniform-pad limit. `impratio=10` cuts that about
  tenfold, `noslip_iterations=20` to under 0.003 rad/s. Neither lowers the
  limit.
- Inset spheres on the pads come within 13 % of the uniform pad with elliptic
  cones. With pyramidal cones they hold 20 to 32 % *less* than it.
- **Round pads depend on the MuJoCo version.** On 3.8.1 the cylinder gives 5
  contacts per pad, one of which wanders, and holds only 0.7 to 4.3 `a`. Square
  pads and spheres give the same numbers on 3.8.1 and 4.2.0.

### Checking it on a real gripper

No friction coefficient or force sensor is needed. With the gripper closing at a
fixed force, find the heaviest mass it holds at its centre (`m_max`). Then take
a lighter mass `m` and move the grasp point away from its centre of mass until it
swings. `m / m_max` is the first column above, and the distance divided by the
pad half side is what the table predicts. For 8 mm pads at 0.25 that is about
23 mm for a uniform pad and 43 mm according to MuJoCo's corner points. This has
not been done yet.

## Use

```python
from patchfriction import layout, rig

geoms = rig.feet(layout.corners(0.57 * 0.03))  # MJCF for a 6 cm square face
model = rig.build(geoms, cone="elliptic")
rig.breakaway(model, beta=3.14159 / 2, length=0.03)  # about 0.82

xy = layout.corners(0.57 * 0.03)
geoms, height = rig.footed("box", 0.03, xy, gap=2e-4)  # the box, on feet
model = rig.build(geoms, height=height, cone="elliptic")
```

```
pip install -e . pytest
pytest                      # reference checks and the main claims
python experiments/run.py   # flat-floor numbers, about 5 minutes
python experiments/feet.py  # feet numbers, about a minute
python experiments/pinch.py # pinch numbers, about 20 seconds
```

## Limits

- "Uniform patch" is an assumption. Real flat surfaces are never exactly flat;
  one that is slightly hollow touches on its rim and behaves like MuJoCo's
  points. A rounded (Hertz) contact holds *less* torque than a uniform one.
  `limit.capacity` takes any weighted points, so other pressures can be used.
- Simulation only. No real friction measurements.
- Flat floor and pinch only, with pads that cannot tilt. The pinch is static:
  no arm motion, no rubber deformation.
- The pinch uses light pads (20 g); at grips much above 10 N the default contacts
  become so soft that the grasp fails, which was not studied.
- The layouts assume equal loads on the spheres.
- With pyramidal cones, an 8 cm half side and a body whose mass sits close to its
  axis, the breakaway test read a twist of 1.11 instead of 1.31. Likely jitter
  in the test; not studied.

## Related

The limit surface is classical (Goyal, Ruina and Papadopoulos 1991; Howe and
Cutkosky 1996). Drake's hydroelastic contact integrates friction over a patch
instead of using rim points. MuJoCo's documentation describes torsional friction
as a model of patch size. I did not find a published measurement of the error of
MuJoCo's multi-point patches, or this use of slightly protruding feet, which
is what this adds. Putting spheres under a robot's foot is common. Contact creep
and the use of `impratio` and `noslip_iterations` against it are well known.
