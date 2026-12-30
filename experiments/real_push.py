"""Which contact model predicts real pushes of a flat block?

Run: python experiments/real_push.py [cache_dir]   (about 30 MB, 5 minutes)

Downloads the robot logs of Zhou, Paolini, Bagnell and Mason (ICRA 2016) from
their repository at a fixed commit. The logs are not copied into this repository.
A 1.518 kg aluminium triangle was pushed by a point pusher, either flat on its
face ("patch") or on three screws whose positions are known. The screws are the
control: statics fixes their loads, so the right model is known there.
"""

import sys
import urllib.request
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from patchfriction import limit, push

URL = ("https://raw.githubusercontent.com/robinzhoucmu/Pushing/"
       "1ff9b01c345c205372ca59f29e9d12af7592844e/icra_data_proc/SensorLogs/")
# screw positions in mm from the lower left corner, and the log on each surface
SETS = {
    "patch": (None, "exp_08_18_1435_50", "exp_08_17_0839_50"),
    "30_63.33_43.33_30_43.33_63.33": ([(30, 30), (63.33, 43.33), (43.33, 63.33)],
                                      "exp_08_17_50", "exp_08_18_1330_50"),
    "10_130_10_10_10_130": ([(10, 10), (10, 130), (130, 10)], "exp_08_17_50", "exp_08_17_50"),
    "30_90_30_30_30_90": ([(30, 30), (90, 30), (30, 90)],
                          "exp_08_11_50_mixed", "exp_08_17_0922_50"),
    "10_90_10_10_30_130": ([(10, 10), (90, 30), (10, 130)],
                           "exp_08_15_50", "exp_08_18_1100_50"),
}
SURFACES = (("hardboard", ""), ("plywood", "wood_"))

MUJOCO_XML = """<mujoco><option cone="elliptic"/>
<asset><mesh name="t" vertex="{}"/></asset><worldbody><geom type="plane" size="1 1 .1"/>
<body pos="0 0 .01"><freejoint/><geom type="mesh" mesh="t" mass="1.518"/></body></worldbody></mujoco>
"""


def fetch(cache, name):
    path = cache / name
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        part = path.with_suffix(".part")
        urllib.request.urlretrieve(URL + name, part)
        part.rename(path)
    return path.read_text()


def mujoco_contacts():
    """Where MuJoCo puts the contacts of the flat block, and their normal forces."""
    vertices = " ".join(f"{x} {y} {z}" for z in (-0.01, 0.01) for x, y in push.TRIANGLE)
    model = mujoco.MjModel.from_xml_string(MUJOCO_XML.format(vertices))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, 2000)
    out = []
    for i in range(data.ncon):
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, force)
        out.append((*(data.contact[i].pos[:2] - data.qpos[:2]), force[0]))
    return np.array(out)


def blend(share):
    """Even pressure with ``share`` of the weight moved to the three corners."""
    xy, w = push.triangle(n=60)
    return (np.vstack([xy, push.TRIANGLE]),
            np.r_[(1 - share) * w, np.full(3, share / 3)])


def inset_factor():
    """k for which points at k * corners best copy even pressure (theory only)."""
    q = np.random.default_rng(0).normal(size=(300, 3))
    q /= np.linalg.norm(q, axis=1)[:, None] * [1, 1, push.LENGTH]
    even = push.triangle()
    target = [push.predict(even, t) for t in q]

    def error(k):
        contact = limit.points(push.TRIANGLE * k)
        return np.mean([push.angle(a, push.predict(contact, t)) for a, t in zip(target, q)])

    return min(np.arange(0.3, 1.001, 0.01), key=error)


def errors(contact, measured):
    """Per push: (twist error, wrench direction error) in degrees."""
    return np.array([(push.twist_angle(t, push.predict_twist(contact, w)),
                      push.angle(w, push.predict(contact, t))) for t, w in measured])


def fit_share(measured, shares=None, draws=1000):
    """The corner share with the smallest error on these pushes.

    The score is the mean of the median twist and median wrench error. Also
    returns the 95 % range of the share when the pushes are resampled.
    """
    shares = np.linspace(0, 1, 101) if shares is None else shares
    err = np.array([errors(blend(s), measured) for s in shares])  # share, push, 2

    def best(rows):
        return shares[np.median(err[:, rows], axis=1).mean(axis=1).argmin()]

    rng = np.random.default_rng(0)
    n = len(measured)
    resampled = [best(rng.integers(0, n, n)) for _ in range(draws)]
    return best(np.arange(n)), np.percentile(resampled, [2.5, 97.5])


def main():
    cache = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/patchfriction-push")
    print("MuJoCo", mujoco.__version__, "contacts (x, y, normal N):")
    print(np.round(mujoco_contacts(), 3))
    k = inset_factor()
    models = {"even pressure": push.triangle(),
              "3 corners (MuJoCo)": limit.points(push.TRIANGLE),
              f"3 points inset to {k:.2f}": limit.points(push.TRIANGLE * k),
              **{f"even + {s:.0%} at corners (fitted)": blend(s) for s in (0.25, 0.5, 0.75)}}
    rng = np.random.default_rng(0)
    patch = {}
    print("\nMedian error over the pushes, degrees: twist / wrench direction")
    for name, (feet, *logs) in SETS.items():
        for (surface, prefix), log in zip(SURFACES, logs):
            pushes = push.parse(fetch(cache, f"{prefix}{name}/{log}.txt"))
            measured = [m for m in map(push.measure, pushes) if m]
            chosen = dict(models)
            if feet:
                screws = np.array(feet) / 1000 - 0.05
                chosen = {"screws (known loads)": push.supported(screws), **models}
            err = {key: errors(contact, measured) for key, contact in chosen.items()}
            print(f"\n{surface}, {name}, {len(measured)} pushes")
            for key, e in err.items():
                t, w = np.median(e, axis=0)
                print(f"  {key:34s} {t:5.1f} / {w:5.1f}")
            if not feet:
                patch[surface] = measured
                diff = err["3 corners (MuJoCo)"] - err["even pressure"]
                for j, label in enumerate(("twist", "wrench")):
                    means = rng.choice(diff[:, j], (5000, len(diff))).mean(axis=1)
                    low, high = np.percentile(means, [2.5, 97.5])
                    print(f"  corners minus even, mean {label} error: {diff[:, j].mean():+.1f} "
                          f"(95 % bootstrap {low:+.1f} to {high:+.1f})")

    print("\nCorner share fitted on one surface, scored on the other")
    for (fitted, _), (scored, _) in (SURFACES, SURFACES[::-1]):
        share, (low, high) = fit_share(patch[fitted])
        t, w = np.median(errors(blend(share), patch[scored]), axis=0)
        print(f"  {fitted} gives {share:.0%} (95 % {low:.0%} to {high:.0%}); "
              f"on {scored}: {t:.1f} / {w:.1f}")


if __name__ == "__main__":
    main()
