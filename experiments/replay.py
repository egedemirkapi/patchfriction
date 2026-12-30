"""Replay every real push: which simulation ends where the block really did?

Run: python experiments/replay.py [cache_dir]   (about 15 minutes on 3 cores)

Uses the logs of ``real_push.py``. The pusher's friction is not in the data, so it
is chosen per surface and simulator from the screw sets, where the supports are
known, and then used unchanged for the flat block.
"""

import sys
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
sys.path.insert(0, str(Path(__file__).parent))
from real_push import SETS, SURFACES, fetch

from patchfriction import limit, push, replay

MU_PUSHER = (0.2, 0.3, 0.45, 0.6)
SIMULATORS = {
    "ideal quasi-static": None,
    "MuJoCo default options": {"cone": "pyramidal", "impratio": 1},
    "MuJoCo elliptic, impratio 10": {},
    "MuJoCo elliptic, impratio 10, noslip, stiff pusher":
        {"noslip": 20, "pusher_time": 0.001, "timestep": 0.0005},
}
FLAT = ("3 corners (MuJoCo)", "3 inset points", "even pressure", "even + 25% at corners")
SHARE, INSET = 0.25, 0.59  # both from real_push.py


def supports(name, ideal):
    """Contact points and weights of the flat block for one layout."""
    corners = push.TRIANGLE
    if name == "3 corners (MuJoCo)":
        return limit.points(corners)
    if name == "3 inset points":
        return limit.points(INSET * corners)
    xy, w = push.triangle(n=20 if ideal else 6)
    if name == "even pressure":
        return xy, w
    if ideal:
        return (np.vstack([xy, corners]),
                np.r_[(1 - SHARE) * w, np.full(3, SHARE / 3)])
    # MuJoCo: equal loads per sphere, so 36 spread out and 4 more on each corner
    return limit.points(np.vstack([xy] + [corners] * 4))


def one(job):
    """Errors (mm) over the pushes of one set, surface, layout and simulator."""
    cache, name, surface, layout, simulator, mu = job
    feet, *logs = SETS[name]
    index = [s for s, _ in SURFACES].index(surface)
    text = fetch(cache, f"{SURFACES[index][1]}{name}/{logs[index]}.txt")
    pushes = [p for p in push.parse(text) if push.measure(p)]
    options = SIMULATORS[simulator]
    ideal = options is None
    if feet:
        xy = np.array(feet) / 1000 - 0.05
        contact = push.supported(xy) if ideal else limit.points(xy)
    else:
        contact = supports(layout, ideal)
    m = None if ideal else replay.model(contact[0], mu, **options)
    out = []
    for p in pushes:
        start, end = push.centre(p["pre"]), push.centre(p["post"])
        times, path = p["tip"][:, 0], p["tip"][:, 1:3] / 1000
        pose = (replay.quasistatic(contact, start, path, mu) if ideal
                else replay.run(m, start, times, path))
        out.append((replay.error(pose, end), replay.error(start, end)))
    return job, 1000 * np.array(out)


def main():
    cache = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/patchfriction-push")
    jobs = []
    for name, (feet, *logs) in SETS.items():
        for (surface, prefix), log in zip(SURFACES, logs):
            fetch(cache, f"{prefix}{name}/{log}.txt")
            jobs += [(cache, name, surface, layout, simulator, mu)
                     for layout in (["screws"] if feet else FLAT)
                     for simulator in SIMULATORS for mu in MU_PUSHER]
    with Pool(3) as pool:
        result = {job[1:]: e for job, e in pool.map(one, jobs, chunksize=1)}
    print("MuJoCo", mujoco.__version__)
    rng = np.random.default_rng(0)
    for surface, _ in SURFACES:
        moved = result[("patch", surface, FLAT[0], "ideal quasi-static", MU_PUSHER[0])][:, 1]
        print(f"\n{surface}: flat block moved {np.median(moved):.1f} mm (median)")
        for simulator in SIMULATORS:
            screws = {mu: np.median(np.concatenate(
                [e[:, 0] for key, e in result.items()
                 if key[1:] == (surface, "screws", simulator, mu)])) for mu in MU_PUSHER}
            mu = min(screws, key=screws.get)
            flat = {k: result[("patch", surface, k, simulator, mu)][:, 0] for k in FLAT}
            print(f"  {simulator} (pusher mu {mu})")
            print(f"    screws {screws[mu]:.2f}; flat block: "
                  + ", ".join(f"{k} {np.median(e):.2f}" for k, e in flat.items()))
            diff = flat[FLAT[0]] - flat[FLAT[3]]
            low, high = np.percentile(rng.choice(diff, (5000, len(diff))).mean(axis=1),
                                      [2.5, 97.5])
            print(f"    corners minus 25% at corners, mean error: {diff.mean():+.2f} mm "
                  f"(95 % bootstrap {low:+.2f} to {high:+.2f})")


if __name__ == "__main__":
    main()
