# patchfriction

How much friction torque does a flat contact really hold in MuJoCo?

A flat face pressed on a flat floor resists sliding and twisting over its whole
area. MuJoCo represents it by a few points on the rim (4 box corners, 3 points
around a cylinder). Pushing along x or y comes out right. Twisting does not:
**a square face holds 1.87 times the torque of a uniformly pressed square (elliptic cone; 1.71
with the default pyramidal cone), a disc 1.53 times (1.33 pyramidal).**

**A fix that leaves your geom alone:** add 4 small spheres that reach 0.2 mm
below the face. Twist torque comes close to the uniform patch and the object
tips over almost as late as before ([details](#repair-keep-the-geom-add-feet)).

Short version with one picture (simulation only): [WRITEUP.md](WRITEUP.md).

This repo has:

- the exact Coulomb limit surface of a patch or of a set of points (`limit.py`),
- a breakaway test that measures what MuJoCo actually holds (`rig.py`),
- contact points that bring the error down (`layout.py`, `rig.footed`),
- a two-pad pinch grasp that holds an object off centre (`pinch.py`),
- how deep a resting contact [sinks with each cone](#how-deep-a-contact-sinks) (`sinking.py`),
- the twist torque held by [Menagerie grippers](#real-gripper-models-mujoco-menagerie) (`gripper.py`),
- a check against [real pushes of a flat block](#against-real-pushes) (`push.py`),
- [whole real pushes replayed](#replaying-whole-pushes-in-mujoco-too) in MuJoCo (`replay.py`).
- whether the error [hurts a trained pushing policy](#does-it-matter-for-a-trained-policy) (`pushing.py`).

On real robot data, a flat block behaved neither like its corner points (where
MuJoCo puts its contacts) nor quite like even pressure, but in between.

## If you simulate flat contacts

- **A flat object twisting on a flat floor** gets 1.3 to 1.9 times the friction
  torque of an evenly pressed face ([results](#results)).
- **To get close to an even face**, add feet and use `cone="elliptic"`: within
  about 10 % for the resting square and disc measured here. With pyramidal
  cones some loads hold 13 to 19 % too little. Not for gripper pads, or for
  bodies pressed down hard
  ([limits](#repair-keep-the-geom-add-feet)).
- **An even face may not be what your real object does.** The one real block
  checked here fell between even pressure and corner points. Points copying an
  even face ended closer to it than corner points in whole-push replays, but
  were not clearly closer instant by instant ([data](#against-real-pushes)).
- **In a gripper**, how much twist a grip holds depends on where the model puts
  its contact points, so look at `data.contact`
  ([11 Menagerie grippers](#real-gripper-models-mujoco-menagerie)).
- **If a feedback policy pushes the object**, this error may cost little: 3 to 10
  points of success for a corner-trained policy here
  ([policy test](#does-it-matter-for-a-trained-policy)).
- **A held object that slowly turns or slides** below the friction limit is soft
  contact creep; `noslip_iterations` reduces it ([pinch](#in-a-gripper-how-far-off-centre-can-a-grasp-hold)).
- **With the default pyramidal cone, friction also sets how hard the contact is**
  in the normal direction: about 10 times stiffer at mu 0.4 than at mu 1
  ([sinking depth](#how-deep-a-contact-sinks)).
- **A pusher driven along a fixed path** can sink deep into the object with
  elliptic cones; check the penetration ([replay](#replaying-whole-pushes-in-mujoco-too)).

## Results

Load held without sliding, divided by `mu * m * g` (times the half side or
radius for torques). `beta` = 0 is a push, 90 a twist, 45 an equal mix.
MuJoCo 4.2.0; 3.8.1 agrees within 0.02, except 0.05 for the elliptic cylinder
at 90.

| face | beta | uniform patch | Coulomb at MuJoCo's points | MuJoCo pyramidal | MuJoCo elliptic |
| --- | --- | --- | --- | --- | --- |
| box | 0 | 1.000 | 1.000 | 1.021 | 1.021 |
| box | 45 | 0.813 | 1.074 | 0.939 | 1.080 |
| box | 90 | 0.765 | 1.414 | 1.307 | 1.432 |
| cylinder | 0 | 1.000 | 1.000 | 1.020 | 1.023 |
| cylinder | 45 | 0.744 | 0.875 | 0.785 | 0.834 |
| cylinder | 90 | 0.667 | 1.000 | 0.887 | 1.018 |

So with elliptic cones MuJoCo does what Coulomb friction at its contact points
predicts (within 5 %), and the error is mostly *where the points are*.

- The box twist ratio stays at 1.86 to 1.87 from 20 g to 1 kg, mu 0.2 to 1.0 and
  half side 1 to 8 cm.
- `condim=4` torsional friction only adds torque (1.96 instead of 1.43 with
  coefficient 0.02), so it cannot correct this.
- With the pyramidal cone a push at 45 degrees to the contact frame holds only
  0.73 of `mu m g`.
- Time step 0.5 to 5 ms, `impratio=10`, a 0.5 to 3 s run and a sliding threshold
  of 0.005 to 0.04 move the box results by 3.5 % at most.
- "Sliding" means a leftover force or torque, or a mean speed above 0.1 m/s. With
  the centre of mass in the floor plane, the twist values of the box and of the
  inset spheres move by at most 0.02 for limits from 0.01 to 0.5 m/s. The flat cylinder's mixed and twist values
  are not: they move by up to 0.09 with the limit.
- **Correction:** an earlier version counted a body that slid at a steady speed
  below 0.5 m/s as held. That changes the flat cylinder rows (pyramidal twist was
  0.908, elliptic mixed 0.887) and the raised feet below.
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

The floor's friction matters too: between two geoms of equal priority MuJoCo
takes the larger coefficient, so on a floor left at the default 1.0 this box has
mu 1.0, not 0.5.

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
| flat geom | 1.307 / 1.432 | 0.939 / 1.080 | 1.00 / 1.00 |
| 4 inset spheres alone | 0.744 / 0.822 | 0.717 / 0.826 | 0.57 / 0.57 |
| **flat geom on 0.2 mm feet** | 0.744 / 0.822 | 0.717 / 0.828 | 0.96 / 0.98 |
| flat geom on 0.5 mm feet | 0.744 / 0.822 | 0.717 / 0.822 | 0.90 / 0.93 |

For a disc on 0.2 mm feet, twist is 0.697 / 0.717 (target 0.667, flat geom
0.887 / 1.018) and mixed 0.650 / 0.762 (target 0.744): **with pyramidal cones
the mixed load comes out 13 % low**, where the flat geom was 6 % high.

**How deep must the feet reach?** Deeper than they sink at rest. That depth
depends on `solref`, not on mass: 27, 108 and 367 um for time constants of 0.01,
0.02 (default) and 0.04 s. At the default, a 100 um gap still gives twist 0.773 /
0.834 and 20 um gives 1.119 / 1.238; 200 um is enough. About twice the sinking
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
  (pyramidal). Twist stays at 0.822 / 0.736.
- The numbers above have the centre of mass in the floor plane. The next section
  raises it.

**What did not work:** keeping the corners and adding points near the centre.
In theory it cuts the worst error to 13 % and keeps the support. In MuJoCo the
twist torque does not go down at all: as the corners start to slide, the soft friction cone pushes the body
up by microns and the sliding corners take the weight off the sticking centre
points (their share falls from 50 % to under 5 %, see `tests/test_rig.py`).

## Centre of mass above the floor

Real objects have their centre of mass above the floor, so a horizontal load
also moves weight towards the side it pushes to. The reference is then a rigid
flat face on equal springs that can push but not pull (`limit.shifted`,
`limit.capacity_raised`). Below: error of the load at which sliding starts, for a
6 cm square face, over three push/twist mixes and three push directions from a
face axis to the diagonal ([all rows](experiments/raised.md)).

| mu | centre of mass | cone | flat geom | inset spheres | geom on 0.2 mm feet |
| --- | --- | --- | --- | --- | --- |
| 0.5 | 2 cm | elliptic | +14 to +61 % | +0 to +3 % | +1 to +3 % |
| 0.5 | 2 cm | pyramidal | -11 to +38 % | -18 to -12 % | -18 to -12 % |
| 1.0 | 2 cm | elliptic | +16 to +60 % | -10 to +1 % | -4 to +8 % |
| 1.0 | 2 cm | pyramidal | -9 to +34 % | -22 to -14 % | -19 to -8 % |

- **With elliptic cones the feet keep working**: within 5 % up to mu 0.5, within
  10 % at mu 1.
- **With pyramidal cones they hold up to 19 % too little**, mostly under loads
  with a lot of twist. That is also so with the centre of mass on the floor
  (up to 18 %).
- **The feet do not stop a slide as a uniform face would.** A mostly-twisting body
  rocks once it slides, the edge of the flat face catches, and it goes on at a
  steady 0.15 to 0.3 m/s until the load is 1.3 to 1.4 times the reference
  (elliptic; spheres alone run away at once). Sliding starts where it should.
- Diagonal pushes tip a flat face at 1.41 (times the face-axis value), the feet
  at 1.38 to 1.39, the spheres alone at 0.80. So the feet keep the diagonal
  support too.

## In a gripper: how far off centre can a grasp hold?

Two flat square pads (half side `a` = 8 mm) pinch an object whose weight acts to
one side of the grasp. It stays only if pad friction can carry both the weight
and its torque about the pinch axis. The largest offset held, in units of `a`,
for different weights (as a share of `2 * mu * grip`). Held means the object does
not speed up or move faster than 0.1 m/s; the slow creep of soft contacts does not count as sliding.

| weight / (2 mu grip) | uniform pad | MuJoCo elliptic | MuJoCo pyramidal | 4 inset spheres, elliptic |
| --- | --- | --- | --- | --- |
| 0.1 | 7.60 | 14.25 | 10.19 | 8.22 |
| 0.25 | 2.92 | 5.56 | 4.08 | 3.19 |
| 0.5 | 1.24 | 2.49 | 1.98 | 1.40 |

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

## Real gripper models (MuJoCo Menagerie)

How much twist can the grippers people simulate with hold? Each gripper starts
open and closes on a free flat plate (50 x 50 x 8 mm, 20 mm thick for the VX300s)
with its own actuator, contact and solver settings, at 10 N per jaw or all it
has. A torque about the pinch axis is raised until the plate spins. **Radius under load** is that torque divided by the sum of
`mu * normal force` at 99 % of it, so differences in friction coefficient and
grip force are taken out. What is left is where the contact points are, plus
MuJoCo's torsional friction in models with `condim` 4 or 6. A uniformly pressed
16 x 16 mm square has a radius of 6.1 mm.

MuJoCo 4.2.0, Menagerie `22a770d`, spin limit 2 rad/s:

| gripper (cone) | N per jaw | radius under load, mm | Coulomb, loads at rest, mm | Coulomb, loads under twist, mm | jaw force rise | radius on 3.8.1, mm |
| --- | --- | --- | --- | --- | --- | --- |
| Robotiq 2F-85 v4 (elliptic) | 9.9 | 14.6 | 14.6 | 14.5 | 1.03 | 14.6 |
| Robotiq 2F-85 (elliptic) | 9.9 | 11.1 | 11.0 | 11.0 | 1.04 | 11.1 |
| Trossen WXAI (elliptic) | 1.0 | 10.8 | 10.7 | 10.7 | 1.06 | 10.8 |
| Franka Panda (pyramidal) | 0.2 | 8.6 | 8.2 | 10.4 | 1.01 | 8.6 |
| SO-101 (elliptic) | 10.0 | 6.2 | 6.0 | 6.2 | 1.46 | 6.2 |
| Low-cost arm (elliptic) | 9.9 | 5.2 | 5.2 | 5.2 | 1.37 | 5.2 |
| AgileX Piper (elliptic) | 0.1 | 23.9 | 21.0 | 23.6 | 1.00 | 24.9 |
| ARX L5 (elliptic) | 0.1 | 24.5 | 20.1 | 24.3 | 1.00 | 25.0 |

The two Coulomb columns use MuJoCo's contact points with an elliptic cone: once
with the normal force of each point at rest, once with the forces it has at
99 % of breakaway. A pyramidal cone (Panda) holds less than an elliptic one in
some directions.

- **The same friction force holds very different torques**: from 5.2 mm
  (low-cost arm) to 14.6 mm (2F-85 v4) among the grippers squeezing with 10 N.
  So a grasp that does not turn in one model may turn in another.
- **With elliptic cones the contact points explain it**: on 2F-85, 2F-85 v4,
  WXAI, SO-101 and the low-cost arm the radius is within 0.2 mm of Coulomb
  friction at MuJoCo's contact points.
- **Twisting moves the grip to the outer points.** Piper and ARX L5, squeezing
  with 0.1 N, hold 14 to 22 % more than Coulomb predicts from the forces at
  rest. Under twist MuJoCo takes normal force off the inner contact points and
  puts it on the outer ones; with those forces Coulomb is within 0.3 mm of the
  measurement (1.3 mm on 3.8.1). On a toy with eight points per pad at 5 and
  15 mm, a 0.2 N grip holds a radius of 15 mm instead of 10
  (`tests/test_gripper.py`).

  That normal and friction forces are coupled during sliding in MuJoCo's convex
  contact model is known: see [Le Lidec et al., *Contact Models in
  Robotics*](https://arxiv.org/abs/2304.06372). What I measured is what it does
  to the torque a grip holds. A rigid body does not fix how a grip splits among
  this many points, so I do not claim a real gripper cannot do this.
- **Jaw force can rise under twist** (SO-101, low-cost arm). The radius
  above divides by the force at 99 % of breakaway. Divided by the force at rest
  it looks larger, and then there is no sharp limit: the plate creeps, and the
  SO-101 torque at a spin limit of 1, 2 or 5 rad/s is 7.4, 9.1 or 13.8 mm times
  the force at rest. Under load it stays at 6.2 to 6.3 mm.
- **A full close command is a weak grip in several models** on an 8 mm plate:
  0.2 N per jaw (Panda), 0.1 N (Piper, ARX L5), 1 N (WXAI). These are position
  servos, so force grows with the distance left to close.
- On 4.2.0, changing one thing at a time (5 N, plate rolled, thicker plate,
  2 degrees of tilt) keeps the radius within 0.6 mm except Piper (up to 25.6) and
  ARX L5 (up to 27.8). On 3.8.1 the Panda also drops to 7.3 in one case, and the
  tilted 2F-85 loses the plate just below breakaway.

**The plate size matters for some**

Radius under load, mm, on 4.2.0, with square plates of the same mass. In
brackets: Coulomb with the loads under twist.

| gripper | 50 mm | 80 mm | 120 mm |
| --- | --- | --- | --- |
| Robotiq 2F-85, 2F-85 v4, WXAI, SO-101, low-cost arm | as above | within 0.1 | within 0.1 |
| Franka Panda | 8.6 | 8.5 | 8.6 |
| AgileX Piper | 23.9 (23.6) | 27.8 (26.3) | 30.3 (28.2) |
| ARX L5 | 24.5 (24.3) | 32.1 (31.8) | 33.9 (33.8) |
| Trossen VX300s | 14.8 (18.1) | 31.5 (31.6) | 35.9 (34.6) |
| xArm7 gripper | 9.2 | 51.5 | 9.4 |
| SO-ARM100 | 0.3 | 2.6 | 2.7 |

So the Piper, ARX L5 and VX300s numbers hold for the stated plate only. On 4.2.0
the wider plates agree with Coulomb under twist to within 8 %: they reach more of
a long finger, and the load shift does the rest. On 3.8.1 the 80 mm plate does
not agree for Piper (29.6 against 24.6) or ARX L5 (33.5 against 23.2), and I do
not know why. The VX300s on the 50 mm plate stays 18 % under it.

**Not measured reliably**

- xArm7: 9 to 51 mm depending on the plate, against 17 mm from Coulomb friction
  at its contact points. An earlier version of this table gave 12.1 mm.
- SO-ARM100: the pads are stair-stepped, and on an 8 mm flat plate only the tip
  pad of each jaw touches, in a line 8 mm wide at 25 mm from the middle of the
  jaws. On the 50 mm plate that is its very edge. The wider plates give 2.6 to
  2.7 mm (4.3 to 4.6 on 3.8.1); Coulomb at those contacts gives 4.1 on 4.2.0.
- Trossen VX300s: the result also moves from 11 to 24 mm with the spin limit.
- Only the pads collide with the plate. On the low-cost arm another part of the
  static finger would also overlap it, so the full model may differ.
- Simulation only, flat plate only. Nothing here says which model is closest to
  its real gripper; that needs a measurement on hardware.

```
python experiments/menagerie.py path/to/mujoco_menagerie
```

Correction: an earlier version called a plate held when it was still slowly
speeding up after 1 s, so wide plates under light grips read about 2 mm high
(Piper 32.2 mm at 120 mm, now 30.3). A plate that keeps speeding up now counts
as spinning.

Another correction: an earlier version put the plate where the jaws end up and closed
them from there. A fixed jaw does not move out of the way, so on the SO-ARM100
the plate started 4.8 mm inside a pad and was thrown out, which I reported as a
plate that would not come to rest (4.2.0) or as 0.9 mm (3.8.1). The SO-101
started 5 mm inside too; its number did not change.

The full table with the other spin limits and plate widths, for both releases, is in
[experiments/menagerie.md](experiments/menagerie.md). `gripper.py` needs MuJoCo
3.3 or later. I did not find a published comparison of these models.

## Against real pushes

The sections above compare MuJoCo with a theory. This one uses measurements:
the public robot logs of [Zhou, Paolini, Bagnell and Mason (ICRA 2016)](https://arxiv.org/abs/1602.06056).
A 1.518 kg aluminium triangle was pushed by a point pusher on hardboard and
plywood, 50 pushes per set, with the pusher force and the object pose recorded.
It stood either flat on its face or on three screws at known places.

Each push gives how the object moved and what force and moment moved it. A
contact model predicts one from the other with no friction coefficient. The
screws are the control, because statics fixes their loads. MuJoCo 4.2.0 puts the
flat block on exactly its three corners, a third of the weight on each. The
"3 corners" row is Coulomb friction at those points (MuJoCo itself is run
[below](#replaying-whole-pushes-in-mujoco-too)); above,
MuJoCo with elliptic cones stays within 5 % of that for a box and a cylinder.
MuJoCo 3.7.0 to 3.10.0 are worse still: the block gets only two contacts and
creeps about 4 cm in 4 s with nothing pushing it (fixed in 4.0.0).

Median error in degrees, **twist / wrench direction**:

| model of the flat face | hardboard | plywood |
| --- | --- | --- |
| even pressure | 11.1 / 10.2 | 16.1 / 13.5 |
| 3 corners (MuJoCo) | 15.4 / 30.4 | 12.3 / 22.7 |
| 3 inset points copying even pressure | 14.8 / 11.0 | 16.1 / 15.6 |
| even pressure with 25 % of the weight at the corners | **6.0 / 5.8** | **7.4 / 7.8** |

For scale, the screws with their known loads score 5 to 11 (twist) and 7 to 20
(wrench) over eight sets, and are the best model on twist in seven of them.

- **The corner points are clearly off in the wrench:** mean error 17 degrees
  (hardboard) and 9 (plywood) above even pressure.
- **On twist it depends on the surface.** The corners are 3 degrees worse than
  even pressure on hardboard and 3 degrees *better* on plywood.
- **In between fits best, and it predicts data it was not fitted to.** The share
  is fitted on one surface (0 to 100 % in steps of 1) and scored on the other:

  | fitted on | share (95 % range) | scored on | twist / wrench | even / corners there |
  | --- | --- | --- | --- | --- |
  | hardboard | 20 % (16 to 24) | plywood | 8.3 / 9.2 | 16.1 / 13.5 and 12.3 / 22.7 |
  | plywood | 34 % (23 to 41) | hardboard | 7.5 / 7.6 | 11.1 / 10.2 and 15.4 / 30.4 |

- **The share is not one fixed number.** The two surfaces give different values
  and their ranges barely overlap. The table above uses 25 % for both.
- **So the inset points of this repo aim at the wrong target here:** they copy
  even pressure, and do no better than it on this block.

This is one block, one lab and 50 pushes per surface. The pushes are slow, so
inertia is ignored. The real pressure under the face was not measured: "25 % at
the corners" describes what fits, and other layouts could fit as well. The
authors fitted limit surfaces to these logs; I did not find a comparison of
corner contacts with even pressure on them.

```
python experiments/real_push.py  # downloads about 30 MB from the authors, 5 minutes
```

## Replaying whole pushes, in MuJoCo too

The table above tests one instant of each push. Here each push is simulated from
start to end: the pusher follows its recorded path and the error is how far the
block ends from where the real one did (`replay.py`). Two simulators are used:
the textbook slow-push model (rigid contacts, Coulomb friction) and MuJoCo
4.2.0 with the block on small spheres at the chosen points. The pusher's friction
is not in the data, so it is chosen per surface and simulator on the screws and
then used unchanged on the flat block.

Median error of the final pose in mm, **hardboard / plywood**. The block moved
about 11 mm in a push; turning counts with a 71 mm lever arm.

| simulator | screws (control) | 3 corners | 3 inset points | even pressure | 25 % at corners |
| --- | --- | --- | --- | --- | --- |
| ideal slow push | 1.29 / 1.48 | 2.76 / 1.88 | 1.69 / 1.71 | 2.19 / 2.23 | **1.06 / 1.43** |
| MuJoCo default options | 2.69 / 2.97 | 3.85 / 3.73 | 2.84 / 3.30 | 4.94 / 5.37 | 4.26 / 5.21 |
| MuJoCo elliptic, `impratio=10` | 6.22 / 6.90 | 7.32 / 8.00 | 6.16 / 7.18 | 6.19 / 7.35 | 6.57 / 7.52 |
| MuJoCo elliptic, `impratio=10`, noslip 20, stiff pusher, 0.5 ms | 1.74 / 1.85 | 3.19 / 2.61 | 1.95 / 1.92 | 2.45 / 2.55 | **1.79 / 1.83** |

- **The whole push agrees with the instant test:** in the ideal model, a quarter
  of the weight at the corners ends closest to the real block, about as close as
  the screws with their known loads.
- **With default options MuJoCo hides this.** Contact points that are better in
  theory (even pressure, 25 % at corners: many spheres) end *further* from the
  real block than 3 corners.
- **With tight options the ranking comes back:** 25 % at corners beats 3 corners
  by 1.0 mm on average on hardboard (95 % bootstrap 0.7 to 1.4) and 0.35 mm on
  plywood (-0.04 to 0.71, so not clear there). 3 inset points do nearly as well.
- **Elliptic cones alone made it much worse.** With the same default `solref`,
  the driven pusher sank about 7 mm into the block with elliptic cones against
  0.5 mm with the default pyramidal ones (one screw set), so the block lags
  behind. A 1 ms time constant on the pusher brings it to 0.03 mm. If a pusher
  or finger is driven hard in your model, check how deep it sinks.

The options in the last row were picked by trying them on these same logs, both
screws and flat block; they are not a general recommendation. The pusher is
forced along its path, which a real actuator in a model would not be. The 25 %
share was fitted on the same logs (by the instant test). The centre of mass is
put in the floor plane, so no load moves between supports while pushing.

```
python experiments/replay.py  # about 15 minutes on 3 cores
```

## Does it matter for a trained policy?

For a feedback policy trained on MuJoCo's corners, not much in this pushing task. A PPO policy that pushes a 10 cm
square block to a goal pose was trained on one set of contact points and tested
on others. Success means within 1 cm and 5 degrees after 10 s. Each entry is the
mean of 3 training seeds (each seed in brackets), 500 episodes each, the same
starts for every policy.

| trained on | tested on corners | 25 % corners, 75 % even | even face |
| --- | --- | --- | --- |
| corners (MuJoCo's box) | 89 % (90, 87, 92) | 86 % (85, 84, 88) | 79 % (79, 75, 82) |
| even face (16 points) | 63 % (70, 65, 53) | 81 % (85, 81, 76) | 84 % (88, 82, 80) |
| 4 inset spheres | 58 % (65, 60, 49) | 78 % (85, 74, 76) | 83 % (85, 79, 85) |
| random radius each episode | 85 % (86, 80, 87) | 87 % (89, 82, 88) | 84 % (88, 79, 85) |

- **Trained on corners, tested on an even face:** 10 points below its own
  simulator, but only 5 below a policy trained on the even face, and the seeds of
  those two overlap. On the mix, which is closest to the one
  [real block](#against-real-pushes) checked here, it loses 3 points.
- **The other direction is worse.** A policy trained on an even face loses 21
  points on corners. So "more realistic" contact points are not automatically
  safer if your real object rests on its rim.
- **A random contact radius** (4 points at 0.5 to 1 times the half side) stayed
  between 84 and 87 % on all three. It gave up 4 points on corners.
- **Without feedback it matters a lot.** The corner-trained policy's actions,
  chosen on corners and replayed blind on an even face, succeed in 22 % of
  episodes. Blind replay is fragile anyway: changing only the floor friction from
  0.3 to 1.0 already takes it from 89 to 72 %, a change the feedback policy does
  not notice (89 %).
- Changing the floor friction coefficient hardly changes how the block moves
  under a push ([test](tests/test_pushing.py)), so randomizing it does not stand
  in for randomizing the contact points. Policies trained with a random
  coefficient were not tested.

This is one task, one block and one algorithm, in simulation only. The "even" and
"mix" layouts are assumptions about real surfaces. The policy sees the exact pose
with no noise or delay, which favours feedback. The box stand-in (4 small
spheres) gives the same success rates as a real box geom for the corner-trained
policies.

## How deep a contact sinks

With the same `solref` and `solimp`, the two cones do not give the same normal
contact. A body resting on a pyramidal contact behaves as if the contact were

    (condim - 1) * impratio / (mu^2 * (1 + mu^2))

times as stiff as the elliptic one. Elliptic depth does not depend on friction.
With a constant impedance `d` it is `g * timeconst^2 * (1 - d)` (damping ratio 1,
one contact point), and the pyramidal depth is that divided by the factor.

Sphere, default `solref`, MuJoCo 4.2.0, depth in micrometres, elliptic / pyramidal:

| mu | impratio | condim | factor | `d` = 0.9 everywhere | default `solimp` |
| --- | --- | --- | --- | --- | --- |
| 0.2 | 1 | 3 | 48 | 392 / 8.2 | 367 / 9.1 |
| 0.4 | 1 | 3 | 10.8 | 392 / 36 | 367 / 41 |
| 1.0 | 1 | 3 | 1 | 392 / 392 | 367 / 367 |
| 1.5 | 1 | 3 | 0.27 | 392 / 1430 | 367 / 789 |
| 0.3 | 10 | 3 | 204 | 392 / 1.9 | 367 / 2.1 |
| 1.0 | 1 | 6 | 2.5 | 392 / 157 | 367 / 169 |

- **Randomizing friction with pyramidal cones also randomizes contact
  hardness.** `impratio` changes it too.
- With the default `solimp` the impedance rises with depth, so the measured
  ratio is smaller than the factor: 5.4 instead of 6.4 at mu 0.5, and 0.47
  instead of 0.27 at mu 1.5.
- Resting contacts only. On a box at mu 0.5, a side load of 0.3 mu m g leaves the depth unchanged; at
  0.6 its pyramidal contact sinks 20 % less (15.3 to 12.3 um).
- MJX 4.2.1 dev gives the same depths at mu 0.4 and 1 (sphere, `d` = 0.9). MuJoCo
  Warp was not checked.

It follows from the source. `engine_core_constraint.c` gives every pyramid edge
`R = 2 mu^2 / impratio * R0`, chosen to match the elliptic *friction* impedance
(a comment there notes that matching the normal would need another value), and
the `2 (condim - 1)` edges push in parallel. I did not find the resulting depth
stated in MuJoCo's documentation or issues.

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
python experiments/raised.py  # raised centre of mass, about 5 minutes
python experiments/pinch.py # pinch numbers, about 20 seconds
python experiments/sinking.py  # sinking depths, a few seconds
pip install torch           # only for the policy test
python experiments/policy.py train corners 0 corners-0.pt  # 35 to 55 minutes, one core
python experiments/policy.py eval corners-0.pt             # a few minutes
```

## Limits

- "Uniform patch" is an assumption. Real flat surfaces are never exactly flat;
  one that is slightly hollow touches on its rim and behaves like MuJoCo's
  points. A rounded (Hertz) contact holds *less* torque than a uniform one.
  `limit.capacity` takes any weighted points, so other pressures can be used.
- One [real data set](#against-real-pushes) of one flat block. The other numbers
  are simulation only.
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
and the use of `impratio` and `noslip_iterations` against it are well known. Unknown pressure under a
pushed object is a known source of uncertainty (Zhou, Bagnell and Mason,
arXiv 1705.10664, sample limit surfaces for it), and randomizing dynamics to
train pushing policies is standard (Peng et al., arXiv 1710.06537). The test
above asks what MuJoCo's choice of contact points does to such a policy.
