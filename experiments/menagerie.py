"""Twist torque held by the grippers of MuJoCo Menagerie models.

python experiments/menagerie.py <path to mujoco_menagerie>
"""

import subprocess
import sys

import mujoco
import numpy as np

from patchfriction import gripper as patch
from patchfriction.gripper import Gripper

G = Gripper

GRIPPERS = [
    G(
        "Franka Panda",
        "franka_emika_panda/hand.xml",
        None,
        "actuator8",
        ("left_finger", ""),
        ("right_finger", ""),
    ),
    G(
        "Robotiq 2F-85",
        "robotiq_2f85/2f85.xml",
        None,
        "fingers_actuator",
        ("left_pad", "left_pad"),
        ("right_pad", "right_pad"),
    ),
    G(
        "Robotiq 2F-85 v4",
        "robotiq_2f85_v4/2f85.xml",
        None,
        "fingers_actuator",
        ("left_pad", "left_pad"),
        ("right_pad", "right_pad"),
    ),
    G(
        "xArm7 gripper",
        "ufactory_xarm7/hand.xml",
        None,
        "fingers_actuator",
        ("left_finger", "left_finger_pad"),
        ("right_finger", "right_finger_pad"),
    ),
    G(
        "SO-101",
        "robotstudio_so101/so101.xml",
        ("gripper",),
        "gripper",
        (
            "gripper",
            (
                "fixed_jaw_sph",
                "fixed_jaw_box3",
                "fixed_jaw_box4",
                "fixed_jaw_box5",
                "fixed_jaw_box6",
                "fixed_jaw_box7",
            ),
        ),
        ("moving_jaw_so101_v1", ("moving_jaw_sph", "moving_jaw_box2", "moving_jaw_box3")),
    ),
    G(
        "SO-ARM100",
        "trs_so_arm100/so_arm100.xml",
        ("Jaw",),
        "Jaw",
        ("Fixed_Jaw", "fixed_jaw_pad"),
        ("Moving_Jaw", "moving_jaw_pad"),
    ),
    G(
        "Trossen WXAI",
        "trossen_wxai/wxai_follower.xml",
        ("right_carriage_joint", "left_carriage_joint"),
        "right_carriage_joint",
        ("gripper_left", "gripper_left_pad"),
        ("gripper_right", "gripper_right_pad"),
    ),
    G(
        "Trossen VX300s",
        "trossen_vx300s/vx300s.xml",
        ("left_finger", "right_finger"),
        "gripper",
        ("left_finger_link", "left_finger_pad"),
        ("right_finger_link", "right_finger_pad"),
    ),
    G(
        "AgileX Piper",
        "agilex_piper/piper.xml",
        ("joint7", "joint8"),
        "gripper",
        ("link7", ""),
        ("link8", ""),
    ),
    G("ARX L5", "arx_l5/arx_l5.xml", ("joint7", "joint8"), "gripper", ("link7", ""), ("link8", "")),
    G(
        "Low-cost arm",
        "low_cost_robot_arm/low_cost_robot_arm.xml",
        ("gripper",),
        "gripper",
        ("gripper_static_finger", "gripper_static_finger_pad"),
        ("gripper_moving_finger", "gripper_moving_finger_pad"),
    ),
]


def variations(g, menagerie, thickness):
    """radius / rise at 2 rad/s with one thing changed at a time."""
    changes = {
        "5 N": {"force": 5.0},
        "plate rolled": {"roll": 0.6},
        "thicker": {"thickness": 2 * thickness if thickness < 0.02 else 1.5 * thickness},
        "tilted 2 deg": {"tilt": np.radians(2)},
    }
    values, failed = [], []
    for name, change in changes.items():
        try:
            r = patch.measure(g, menagerie, **{"thickness": thickness, **change})
            values.append(1e3 * r.radius / r.load)
        except RuntimeError:
            failed.append(name)
    text = f"{min(values):.1f} to {max(values):.1f}" if values else "-"
    return text + (f" (failed: {', '.join(failed)})" if failed else "")


def plate_widths(menagerie):
    """radius / rise at 2 rad/s on wider plates of the same 50 g.

    In brackets: Coulomb at the contact points with their normal forces at 99 %.
    """
    halves = (0.025, 0.04, 0.06)
    print("\n| gripper | " + " | ".join(f"{2e3 * h:.0f} mm plate" for h in halves) + " |")
    print("|" + " --- |" * (len(halves) + 1))
    for g in GRIPPERS:
        cells = []
        for half in halves:
            patch.PLATE_HALF = half
            try:
                r = patch.measure(g, menagerie, thickness=0.020 if "VX" in g.name else 0.008)
                cells.append(
                    f"{1e3 * r.radius / r.load:.1f} ({1e3 * r.loaded_point_radius:.1f})"
                )
            except RuntimeError:
                cells.append("failed")
        print(f"| {g.name} | " + " | ".join(cells) + " |", flush=True)
    patch.PLATE_HALF = halves[0]


def main():
    menagerie = sys.argv[1]
    commit = subprocess.run(
        ["git", "-C", menagerie, "rev-parse", "--short", "HEAD"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()
    spins = (1.0, 2.0, 5.0)
    print(f"MuJoCo {mujoco.__version__}, Menagerie {commit}\n")
    print(
        "| gripper | cone | condim | plate mm | N per jaw | radius mm at 1 / 2 / 5 rad/s "
        "| force rise | radius / rise mm | same, varied | points theory mm | same, loads at 99 % mm | other parts in plate |"
    )
    print("|" + " --- |" * 12)
    for g in GRIPPERS:
        thickness = 0.020 if g.name == "Trossen VX300s" else 0.008
        try:
            runs = []
            for spin in spins:
                patch.SPIN = spin
                runs.append(patch.measure(g, menagerie, thickness=thickness))
        except RuntimeError as error:
            print(f"| {g.name} | not measured: {error} |", flush=True)
            continue
        patch.SPIN = 2.0
        varied = variations(g, menagerie, thickness)
        spec = mujoco.MjSpec.from_file(f"{menagerie}/{g.xml}")
        cone = "elliptic" if spec.option.cone else "pyramidal"
        r = runs[1]
        radius = " / ".join(f"{1e3 * x.radius:.1f}" for x in runs)
        rise = " / ".join(f"{x.load:.2f}" for x in runs)
        fixed = " / ".join(f"{1e3 * x.radius / x.load:.1f}" for x in runs)
        print(
            f"| {g.name} | {cone} | {r.condim} | {1e3 * thickness:.0f} | {r.force:.1f} | {radius} "
            f"| {rise} | {fixed} | {varied} | {1e3 * r.point_radius:.1f} "
            f"| {1e3 * r.loaded_point_radius:.1f} | {', '.join(r.others) or '-'} |",
            flush=True,
        )
    plate_widths(menagerie)


if __name__ == "__main__":
    main()
