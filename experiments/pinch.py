"""Reproduce the pinch-grasp numbers in the README: python experiments/pinch.py"""

import pathlib
import sys

import mujoco

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from patchfriction import layout, limit, pinch

A = 0.008  # half side of the square pad, or radius of the round one
RATIOS = (0.1, 0.25, 0.5)  # weight / (2 mu grip)


def row(*cells):
    print("| " + " | ".join(str(c) for c in cells) + " |", flush=True)


def header(*cells):
    print()
    row(*cells)
    row(*["---"] * len(cells))


def held(kind="box", ratio=0.25, a=A, **kwargs):
    model, rest = pinch.build(kind, ratio, a=a, **kwargs)
    return pinch.max_offset(model, rest, a)


def main():
    print(f"MuJoCo {mujoco.__version__}")
    print("\nLargest offset of the weight from the pad centre that does not slide,"
          " divided by the pad half side a.")
    header("pad", "weight / (2 mu grip)", "uniform pad", "Coulomb at MuJoCo's points",
           "MuJoCo elliptic", "MuJoCo pyramidal")
    for kind in ("box", "cylinder", "4 inset spheres"):
        geom = pinch.inset(A) if kind.startswith("4") else kind
        patch = pinch.uniform("cylinder" if kind == "cylinder" else "box", A)
        for ratio in RATIOS:
            model, rest = pinch.build(geom, ratio)
            points = limit.points(pinch.contact_xz(rest))
            row(kind, ratio, f"{pinch.predicted_offset(patch, ratio, A):.2f}",
                f"{pinch.predicted_offset(points, ratio, A):.2f}",
                f"{pinch.max_offset(model, rest, A):.2f}",
                f"{held(geom, ratio, cone='pyramidal'):.2f}")

    print("\nTurning speed (rad/s) under a load the grip holds, square pad, elliptic cone.")
    header("weight / (2 mu grip)", "offset", "default", "impratio=10", "noslip_iterations=20")
    for ratio in RATIOS:
        uniform = pinch.predicted_offset(pinch.uniform("box", A), ratio, A)
        corners = pinch.predicted_offset(limit.points(layout.corners(A)), ratio, A)
        for name, offset in (("0.5 x uniform limit", 0.5 * uniform),
                             ("0.9 x corner limit", 0.9 * corners)):
            speeds = []
            for kwargs in ({}, {"impratio": 10}, {"noslip": 20}):
                model, rest = pinch.build("box", ratio, **kwargs)
                speeds.append(f"{pinch.swing_speed(model, rest, offset * A):.4f}")
            row(ratio, name, *speeds)

    print("\nDoes the limit depend on settings? Square pad, elliptic cone,"
          " weight / (2 mu grip) = 0.25.")
    header("change", "largest offset / a")
    for name, kwargs in (("none", {}), ("impratio=10", {"impratio": 10}),
                         ("noslip_iterations=20", {"noslip": 20}),
                         ("timestep 0.5 ms", {"timestep": 0.0005}),
                         ("grip 2 N", {"grip": 2.0}), ("grip 10 N", {"grip": 10.0}),
                         ("mu 0.2", {"mu": 0.2}), ("mu 1.0", {"mu": 1.0}),
                         ("pad half side 4 mm", {"a": 0.004}),
                         ("pad half side 16 mm", {"a": 0.016, "half_width": 0.01}),
                         ("pad mass 200 g", {"pad_mass": 0.2})):
        row(name, f"{held(**kwargs):.2f}")


if __name__ == "__main__":
    main()
