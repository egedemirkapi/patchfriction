"""Reproduce the raised centre of mass numbers: python experiments/raised.py"""

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from patchfriction import layout, limit, rig

A = 0.03
XY = layout.corners(0.57 * A)
CONES = ("elliptic", "pyramidal")
SHAPES = ("flat geom", "inset spheres", "geom on 200 um feet")
BETAS = np.pi * np.array([1, 2, 3]) / 8  # mostly push, equal, mostly twist
HEADINGS = np.pi * np.array([0, 1, 2]) / 8  # along the face axis to the diagonal


def row(*cells):
    print("| " + " | ".join(str(c) for c in cells) + " |", flush=True)


def header(*cells):
    print()
    row(*cells)
    row(*["---"] * len(cells))


def model(shape, cone, mu, com):
    height = 0.02
    if shape == "flat geom":
        geoms = rig.face("box", A, mu=mu)
    elif shape == "inset spheres":
        geoms = rig.feet(XY, mu=mu)
    else:
        geoms, height = rig.footed("box", A, XY, 2e-4, mu=mu)
    return rig.build(geoms, height=height, mu=mu, cone=cone, com=com)


def main():
    print(f"MuJoCo {mujoco.__version__}")
    patch = limit.rectangle(A, A, 120)

    print("\nError of the load at which sliding starts, against a uniformly pressed square"
          " with the same load shift. Range over 3 push/twist mixes and 3 push directions.")
    header("mu", "centre of mass (cm)", "cone", *SHAPES)
    for mu in (0.5, 1.0):
        for com in (0.0, 0.01, 0.02):
            ref = {(b, h): limit.capacity_raised(patch, b, A, mu * com, h)
                   for b in BETAS for h in HEADINGS}
            for cone in CONES:
                cells = []
                for shape in SHAPES:
                    m = model(shape, cone, mu, com)
                    err = [100 * (rig.breakaway(m, b, A, h) / s - 1)
                           for (b, h), s in ref.items()]
                    cells.append(f"{min(err):+.0f} to {max(err):+.0f} %")
                row(mu, round(com * 100), cone, *cells)

    print("\nWhat the face adds after sliding starts: load over the reference at which the"
          " mean speed passes 0.1 m/s, and at which it passes 0.5 m/s. Mostly twist.")
    header("mu", "centre of mass (cm)", "cone", "shape", "0.1 m/s", "0.5 m/s")
    beta = 3 * np.pi / 8
    for mu, com in ((0.5, 0.0), (0.5, 0.02), (1.0, 0.01)):
        ref = limit.capacity_raised(patch, beta, A, mu * com)
        for cone in CONES:
            for shape in SHAPES[1:]:
                m = model(shape, cone, mu, com)
                row(mu, round(com * 100), cone, shape,
                    *(f"{rig.breakaway(m, beta, A, speed=v) / ref:.2f}" for v in (0.1, 0.5)))

    print("\nTipping: largest sudden push that does not topple the body, over m g a / arm."
          " Centre of mass in the floor plane, push 4a above it.")
    header("shape", "cone", "along a face axis", "diagonal")
    for shape in SHAPES:
        for cone in CONES:
            m = model(shape, cone, 0.5, 0.0)
            row(shape, cone, *(f"{tipping(m, h):.2f}" for h in (0.0, np.pi / 4)))


def tipping(m, heading):
    rest, arm = rig.settle(m), 4 * A
    full = m.body_mass[1] * 9.81 * A / arm
    lo, hi = 0.0, 3.0
    while hi - lo > 0.005:
        mid = (lo + hi) / 2
        if rig.max_tilt(m, rest, mid * full, arm, heading=heading) > 10:
            hi = mid
        else:
            lo = mid
    return lo


if __name__ == "__main__":
    main()
