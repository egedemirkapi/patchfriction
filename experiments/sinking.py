"""Resting depth of a contact with pyramidal and elliptic cones."""

import mujoco

from patchfriction.sinking import rest_depth, stiffness_ratio

CASES = [(0.2, 1, 3), (0.4, 1, 3), (0.5, 1, 3), (1.0, 1, 3), (1.5, 1, 3), (1.0, 10, 3),
         (0.3, 10, 3), (1.0, 1, 4), (1.0, 1, 6)]


def main():
    print(f"MuJoCo {mujoco.__version__}, sphere, depth in um\n")
    print("| mu | impratio | condim | formula | fixed d=0.9: ell / pyr | default solimp: ell / pyr |")
    print("| --- | --- | --- | --- | --- | --- |")
    for mu, impratio, condim in CASES:
        cells = []
        for solimp in [(0.9, 0.9, 0.001), (0.9, 0.95, 0.001)]:
            e, p = (rest_depth(c, mu, impratio, condim, solimp=solimp) * 1e6
                    for c in ("elliptic", "pyramidal"))
            cells.append(f"{e:.0f} / {p:.3g} ({e / p:.3g}x)")
        print(f"| {mu} | {impratio} | {condim} | {stiffness_ratio(mu, impratio, condim):.3g}x | "
              f"{cells[0]} | {cells[1]} |")

    print("\nSide load as a share of mu m g (box, mu 0.5): elliptic / pyramidal, um")
    for side in [0.0, 0.3, 0.6]:
        e, p = (rest_depth(c, 0.5, shape="box", solimp=(0.9, 0.9, 0.001), side_load=side) * 1e6
                for c in ("elliptic", "pyramidal"))
        print(f"{side}: {e:.1f} / {p:.1f}")


if __name__ == "__main__":
    main()
