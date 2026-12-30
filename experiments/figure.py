"""Draw the picture of the write-up: python experiments/figure.py (writes docs/twist.svg).

Every number in the picture is measured when the script runs.
"""

import pathlib
import sys

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from patchfriction import layout, limit, rig

A = 0.03  # half side of the square face, m
TWIST = np.pi / 2
BLUE, INK, GREY, GRID, SURFACE = "#2a78d6", "#0b0b0b", "#52514e", "#c9c8c0", "#fcfcfb"


def measure():
    """Twist torque held, as a multiple of an evenly pressed face."""
    target = limit.capacity(limit.rectangle(A, A, 200), TWIST, A)
    geoms, height = rig.footed("box", A, layout.corners(0.57 * A), gap=2e-4)
    shapes = (("box as it is", rig.face("box", A), 0.02), ("box with 4 feet", geoms, height))
    return [(name, cone, rig.breakaway(rig.build(g, height=h, cone=cone), TWIST, A) / target)
            for name, g, h in shapes for cone in ("pyramidal", "elliptic")]


def text(x, y, s, size=13, fill=INK, anchor="start", bold=False):
    weight = ' font-weight="600"' if bold else ""
    return (f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}"{weight}>{s}</text>')


def face(cx, cy, title, points=(), even=False):
    """Top view of the 6 cm face with the places where friction acts."""
    half = 45
    fill = BLUE if even else "none"
    out = [text(cx, cy - half - 14, title, anchor="middle"),
           (f'<rect x="{cx - half}" y="{cy - half}" width="{2 * half}" height="{2 * half}" '
           f'fill="{fill}" fill-opacity="0.35" stroke="{GREY}" stroke-width="1.5"/>')]
    out += [f'<circle cx="{cx + x / A * half:.1f}" cy="{cy - y / A * half:.1f}" r="7" '
            f'fill="{BLUE}" stroke="{SURFACE}" stroke-width="2"/>' for x, y in points]
    return out


def draw(results):
    width, height = 720, 500
    out = [(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
           f'width="{width}" height="{height}" font-family="Helvetica, Arial, sans-serif">'),
           f'<rect width="{width}" height="{height}" fill="{SURFACE}"/>',
           text(20, 30, "Twisting a flat box on a flat floor in MuJoCo", 18, bold=True),
           text(20, 50, f"Simulation only. MuJoCo {mujoco.__version__}, 6 cm square face, "
                "top view: where friction acts", 13, GREY)]
    out += face(150, 140, "evenly pressed face (reference)", even=True)
    out += face(360, 140, "MuJoCo box: 4 corners", layout.corners(A))
    out += face(570, 140, "box with 4 small feet", layout.corners(0.57 * A))

    left, scale, top = 210, 220, 262  # scale: pixels per 1x
    out.append(text(20, top - 26, "Torque needed to start turning, "
                    "as a multiple of the evenly pressed face", 14, bold=True))
    for i, (name, cone, ratio) in enumerate(results):
        y = top + i * 40 + (16 if i >= 2 else 0)
        w, r = ratio * scale, 4
        out.append(text(left - 10, y + 17, f"{name}, {cone}", anchor="end"))
        out.append(f'<path d="M{left} {y}h{w - r:.1f}a{r} {r} 0 0 1 {r} {r}v{24 - 2 * r}'
                   f'a{r} {r} 0 0 1 -{r} {r}h-{w - r:.1f}z" fill="{BLUE}"/>')
        label = left + w + 8
        if abs(ratio - 1) < 0.15:  # keep the number clear of the dashed line
            label = max(label, left + scale + 8)
        out.append(text(f"{label:.1f}", y + 17, f"{ratio:.2f}x", bold=True))
    bottom = top + 4 * 40 + 16
    x = left + scale
    out += [f'<line x1="{left}" y1="{top - 8}" x2="{left}" y2="{bottom}" stroke="{GREY}"/>',
            (f'<line x1="{x}" y1="{top - 8}" x2="{x}" y2="{bottom}" stroke="{INK}" '
            'stroke-width="1.5" stroke-dasharray="5 4"/>'),
            text(x, bottom + 18, "1x = evenly pressed face", anchor="middle"),
            text(20, height - 12, "pyramidal and elliptic are MuJoCo's two friction cone "
                 "settings. Real faces are not exactly evenly pressed.", 12, GREY),
            "</svg>"]
    return "\n".join(out) + "\n"


def main():
    results = measure()
    for row in results:
        print(*row[:2], f"{row[2]:.3f}")
    (ROOT / "docs" / "twist.svg").write_text(draw(results))


if __name__ == "__main__":
    main()
