"""Reproduce the flat-floor numbers in the README: python experiments/run.py"""

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from patchfriction import layout, limit, rig

A = 0.03  # half side of the square, or radius of the disc
BETAS = (0.0, np.pi / 4, np.pi / 2)
PATCH = {"box": limit.rectangle(A, A, 200), "cylinder": limit.disc(A, 200)}


def row(*cells):
    print("| " + " | ".join(str(c) for c in cells) + " |", flush=True)


def header(*cells):
    print()
    row(*cells)
    row(*["---"] * len(cells))


def sim(geoms, cone, beta, heading=0.0, half=A, **kwargs):
    m = rig.build(geoms, cone=cone, half=half, **kwargs)
    return rig.breakaway(m, beta, half, heading=heading)


def main():
    print(f"MuJoCo {mujoco.__version__}")
    print("\nHeld load / (mu m g). beta: 0 push, 45 deg mixed, 90 deg twist.")
    header("face", "beta", "uniform patch", "Coulomb at MuJoCo's points",
           "MuJoCo pyramidal", "MuJoCo elliptic")
    for kind in ("box", "cylinder"):
        m = rig.build(rig.face(kind, A))
        xy = rig.contact_xy(m, rig.settle(m))
        for beta in BETAS:
            row(kind, round(np.degrees(beta)),
                f"{limit.capacity(PATCH[kind], beta, A):.3f}",
                f"{limit.capacity(limit.points(xy), beta, A):.3f}",
                *(f"{sim(rig.face(kind, A), c, beta):.3f}" for c in ("pyramidal", "elliptic")))

    print("\nOther knobs, box face.")
    header("cone", "condim", "torsion coefficient", "twist", "push at 45 deg heading")
    for cone in ("pyramidal", "elliptic"):
        for condim, torsion in ((3, 0.0), (4, 0.005), (4, 0.02)):
            g = rig.face("box", A, condim=condim, torsion=torsion)
            row(cone, condim, torsion if condim == 4 else "-",
                f"{sim(g, cone, np.pi / 2):.3f}", f"{sim(g, cone, 0, np.pi / 4):.3f}")

    print("\nDoes the twist error depend on size, mass or friction? Box, elliptic.")
    header("half side (m)", "mass (kg)", "mu", "MuJoCo / uniform patch")
    for half, mass, mu in ((0.01, 0.1, 0.5), (0.03, 0.02, 0.5), (0.03, 1.0, 0.5),
                           (0.03, 0.1, 0.2), (0.03, 0.1, 1.0), (0.08, 0.5, 0.8)):
        held = sim(rig.face("box", half, mu=mu), "elliptic", np.pi / 2,
                   half=half, mass=mass, mu=mu)
        row(half, mass, mu, f"{held / limit.capacity(limit.rectangle(half, half, 200), np.pi / 2, half):.2f}")

    print("\nSettings, box face: largest change in any of push, mixed, twist and either cone.")
    header("change", "largest change")
    base = None
    for name, model_kw, test_kw in (
            ("none", {}, {}), ("time step 0.5 ms", {"timestep": 0.0005}, {}),
            ("time step 5 ms", {"timestep": 0.005}, {}), ("impratio=10", {"impratio": 10}, {}),
            ("run 0.5 s", {}, {"duration": 0.5}), ("run 3 s", {}, {"duration": 3.0}),
            ("threshold 0.005", {}, {"threshold": 0.005}),
            ("threshold 0.04", {}, {"threshold": 0.04})):
        out = []
        for cone in ("pyramidal", "elliptic"):
            m = rig.build(rig.face("box", A), cone=cone, **model_kw)
            out += [rig.breakaway(m, beta, A, **test_kw) for beta in BETAS]
        base = base or out
        row(name, f"{max(abs(v / b - 1) for v, b in zip(out, base)):.1%}")

    layouts = {
        "box": [
            ("flat geom (corners)", layout.corners(A)),
            ("4 inset spheres", layout.best(lambda s: layout.corners(s * A), np.linspace(.45, .65, 21),
                                            PATCH["box"], A)),
            ("4 corners + 4 central", np.vstack([layout.corners(A), layout.ring(.02 * A)])),
        ],
        "cylinder": [
            ("flat geom (rim)", None),
            ("4 inset spheres", layout.best(lambda s: layout.ring(s * A), np.linspace(.55, .85, 31),
                                            PATCH["cylinder"], A)),
            ("4 rim + 2 central", np.vstack([layout.ring(A), layout.ring(.02 * A, 2)])),
        ],
    }
    print("\nRepair. Worst error in held load over 10 values of beta and 3 headings"
          " (theory), and MuJoCo checks.")
    header("face", "layout", "size", "worst error", "support radius / face",
           "MuJoCo twist pyr / ell", "MuJoCo mixed pyr / ell")
    for kind, items in layouts.items():
        for name, item in items:
            size = "-"
            if item is None:
                geoms = rig.face(kind, A)
                m = rig.build(geoms)
                xy = rig.contact_xy(m, rig.settle(m))
            elif isinstance(item, tuple):
                size, xy = f"{item[0]:.3f}", item[1]
                geoms = rig.feet(xy)
            else:
                xy = item
                geoms = rig.face(kind, A) if name.startswith("flat") else rig.feet(xy)
            worst = np.abs(layout.error(xy, PATCH[kind], A)).max()
            # Smallest distance from the centre to the edge of the support polygon.
            angles = np.linspace(0, 2 * np.pi, 721)
            support = min((xy @ [np.cos(t), np.sin(t)]).max() for t in angles) / A
            row(kind, name, size, f"{worst:.1%}", f"{support:.2f}",
                *(" / ".join(f"{sim(geoms, c, b):.3f}" for c in ("pyramidal", "elliptic"))
                  for b in (np.pi / 2, np.pi / 4)))


if __name__ == "__main__":
    main()
