# A flat box in MuJoCo is too hard to twist

**Simulation only**, except where the real block is mentioned at the end.

![Where friction acts on a flat face, and the torque needed to start turning](docs/twist.svg)

## The problem

Put a flat box on a flat floor and try to turn it. Real friction would act all
over the bottom face. MuJoCo puts the contact only at the 4 corners.

The total friction force is the same, so **pushing** the box along x or y comes out right.
**Twisting** does not: torque is force times distance from the centre, and the
corners are the farthest points of the face. For a square of half side `a`, a
corner is `1.41 a` away, while the points of an evenly pressed face are `0.765 a`
away when averaged.

In the breakaway test, the box needed **1.71 times** (default pyramidal cone) or
**1.87 times** (elliptic cone) the torque of an evenly pressed face. A disc on 3
rim points is also too high: 1.33 and 1.53 times.

## A fix

Keep the box and add 4 small spheres under it, `0.57 a` from the centre lines,
reaching 0.2 mm below the face. The box rests on the spheres. When it starts to
tip, the flat face catches it, so it topples almost as late as before. Twist torque becomes 0.97 (pyramidal) or 1.07
(elliptic) times the reference.

```xml
<!-- 6 cm box, 4 cm tall, friction 0.5 -->
<geom type="box" size="0.03 0.03 0.02" friction="0.5 0.005 0.0001"/>
<geom type="sphere" size="0.001" pos=" 0.0171  0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos="-0.0171  0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos="-0.0171 -0.0171 -0.0192" friction="0.5 0 0"/>
<geom type="sphere" size="0.001" pos=" 0.0171 -0.0171 -0.0192" friction="0.5 0 0"/>
```

MuJoCo takes the larger friction of the two touching geoms, so set the floor's
friction too: on a default floor (1.0) this box has friction 1.0.

## When not to use it

- With the **pyramidal** cone, loads that mix pushing and twisting come out about
  12 % too low for this square, and up to 19 % too low when the centre of mass is
  2 cm above the floor. The elliptic cone does better.
- Not for gripper pads, which sink much deeper than 0.2 mm.
- Not for a box pressed down hard: at one extra body weight or more the face
  touches again.

## Is an even face what real objects do?

Not necessarily. The reference above is an assumption. In public logs of one real
aluminium block pushed on hardboard and plywood
([Zhou et al., ICRA 2016](https://arxiv.org/abs/1602.06056)), the face behaved
between "only the corners" and "evenly pressed". So measure your object if the
twist matters, and do not read the feet as "more realistic" for every object.

## Reproduce

```
pip install -e .
python experiments/figure.py   # the picture and its numbers
python experiments/run.py      # disc and push numbers, about 5 minutes
```

All numbers, methods and limits are in the [README](README.md).
