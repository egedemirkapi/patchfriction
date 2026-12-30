"""Reproduce the recessed-feet numbers in the README: python experiments/feet.py"""

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from patchfriction import layout, pinch, rig

A = 0.03  # half side of the square, or radius of the disc
XY = {"box": layout.corners(0.57 * A), "cylinder": layout.ring(0.70 * A)}
CONES = ("pyramidal", "elliptic")
GAP = 0.0002


def row(*cells):
    print("| " + " | ".join(str(c) for c in cells) + " |", flush=True)


def header(*cells):
    print()
    row(*cells)
    row(*["---"] * len(cells))


def model(layout_name, kind="box", gap=GAP, mu=0.5, cone="elliptic", mass=0.1):
    """``flat``: the geom alone. ``spheres``: inset spheres alone. ``footed``: both."""
    height = 0.02
    if layout_name == "flat":
        geoms = rig.face(kind, A, mu=mu)
    elif layout_name == "spheres":
        geoms = rig.feet(XY[kind], mu=mu)
    else:
        geoms, height = rig.footed(kind, A, XY[kind], gap, mu=mu)
    return rig.build(geoms, height=height, mu=mu, cone=cone, mass=mass)


def held(m, beta, press=0.0):
    """Held load over mu * (total normal load). ``press`` is extra load over weight."""
    m.opt.gravity[2] = -9.81 * (1 + press)  # a press adds the same to every contact
    return rig.breakaway(m, beta, A)


def friction(m, press=0.0):
    return [f"{held(m, b, press):.3f}" for b in (np.pi / 4, np.pi / 2)]


def tipping(m, half=A):
    """Largest sudden push that does not topple the body, over the push that
    tips a face supported to its edge (m g a / arm)."""
    rest, arm = rig.settle(m), 4 * half
    full = m.body_mass[1] * 9.81 * half / arm
    lo, hi = 0.0, 2.0
    while hi - lo > 0.005:
        mid = (lo + hi) / 2
        if rig.max_tilt(m, rest, mid * full, arm) > 10:
            hi = mid
        else:
            lo = mid
    return lo, rig.max_tilt(m, rest, 0.9 * full, arm)


def main():
    print(f"MuJoCo {mujoco.__version__}")

    print("\nHow deep the spheres sink at rest (um).")
    header("solref time constant (s)", "20 g", "100 g", "1 kg")
    for tc in (0.01, 0.02, 0.04):
        depths = []
        for mass in (0.02, 0.1, 1.0):
            m = model("spheres", mass=mass)
            m.geom_solref[:, 0] = tc
            depths.append(f"{rig.rest_depth(m, rig.settle(m, 1.0)) * 1e6:.0f}")
        row(tc, *depths)

    print("\nSquare face: gap under the face. Held load / (mu m g).")
    header("gap (um)", "contacts at rest", "mixed pyr", "twist pyr", "mixed ell", "twist ell")
    for gap in (0, 20e-6, 50e-6, 100e-6, 200e-6, 500e-6, 1e-3):
        ncon = rig.settle(model("footed", gap=gap)).ncon
        row(round(gap * 1e6), ncon,
            *(v for c in CONES for v in friction(model("footed", gap=gap, cone=c))))

    print("\nAll three shapes. Mixed and twist: held load / (mu m g). Tipping: largest push"
          " that does not topple, 1 = a face supported to its edge.")
    header("shape", "cone", "mixed", "twist", "tipping", "tilt at 0.9 (deg)")
    for name, kw in (("flat geom", {"layout_name": "flat"}),
                     ("inset spheres", {"layout_name": "spheres"}),
                     ("geom on 200 um feet", {"layout_name": "footed"}),
                     ("geom on 500 um feet", {"layout_name": "footed", "gap": 5e-4})):
        for cone in CONES:
            m = model(cone=cone, **kw)
            top, tilt = tipping(m)
            row(name, cone, *friction(m), f"{top:.2f}",
                f"{tilt:.2f}" if tilt <= 10 else "topples")

    print("\nRound face (cylinder geom), 4 feet at 0.70 radius.")
    header("shape", "cone", "mixed", "twist")
    for name, kind in (("flat geom", "flat"), ("geom on 200 um feet", "footed")):
        for cone in CONES:
            row(name, cone, *friction(model(kind, "cylinder", cone=cone)))

    print("\nOther friction coefficients, square face on 200 um feet.")
    header("mu", "cone", "mixed", "twist")
    for mu in (0.2, 1.0):
        for cone in CONES:
            row(mu, cone, *friction(model("footed", mu=mu, cone=cone)))

    print("\nPressed down with an extra load (multiple of the weight), 200 um feet.")
    header("extra load", "contacts", "mixed pyr", "twist pyr", "mixed ell", "twist ell")
    for press in (0, 0.5, 0.75, 1, 2, 5):
        m = model("footed")
        m.opt.gravity[2] = -9.81 * (1 + press)
        row(press, rig.settle(m).ncon,
            *(v for c in CONES for v in friction(model("footed", cone=c), press)))

    print("\nSmall square face, half side 1 cm, 200 um gap.")
    header("shape", "cone", "twist", "tipping")
    half = 0.01
    for name in ("inset spheres", "geom on 200 um feet"):
        for cone in CONES:
            xy = layout.corners(0.57 * half)
            if name == "inset spheres":
                geoms, height = rig.feet(xy), 0.02
            else:
                geoms, height = rig.footed("box", half, xy, GAP)
            m = rig.build(geoms, height=height, cone=cone, half=half)
            row(name, cone, f"{rig.breakaway(m, np.pi / 2, half):.3f}",
                f"{tipping(m, half)[0]:.2f}")

    print("\nSinking depth of the pinch pads (20 g, inset spheres).")
    header("grip (N)", "depth (mm)")
    for grip in (2.0, 5.0):
        m, d = pinch.build(pinch.inset(0.008), grip=grip)
        row(grip, f"{rig.rest_depth(m, d) * 1e3:.2f}")


if __name__ == "__main__":
    main()
