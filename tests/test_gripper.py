import mujoco
import numpy as np
import pytest

from patchfriction import gripper
from patchfriction.gripper import Gripper, measure

# gripper.py edits models with MjSpec, which older releases do not have in this form.
pytestmark = pytest.mark.skipif(
    tuple(int(v) for v in mujoco.__version__.split(".")[:2]) < (3, 3), reason="needs MuJoCo 3.3"
)

A = 0.008  # pad half side

XML = f"""
<mujoco>
  <option cone="CONE" impratio="10" integrator="implicitfast"/>
  <worldbody>
    <body name="left" pos="-0.02 0 0">
      <joint name="left" type="slide" axis="1 0 0" range="-0.001 0.018"/>
      <geom name="left_pad" type="box" size="0.002 {A} {A}" mass="0.05"/>
    </body>
    <body name="right" pos="0.02 0 0">
      <joint name="right" type="slide" axis="-1 0 0" range="-0.001 0.018"/>
      <geom name="right_pad" type="box" size="0.002 {A} {A}" mass="0.05"/>
    </body>
  </worldbody>
  <equality>
    <joint joint1="left" joint2="right"/>
  </equality>
  <actuator>
    <position name="grip" joint="left" kp="10000" kv="100" ctrlrange="-0.001 0.018"/>
  </actuator>
</mujoco>
"""

TOY = Gripper("toy", "toy.xml", None, "grip", ("left", "left_pad"), ("right", "right_pad"))


@pytest.fixture(scope="module")
def folder(tmp_path_factory):
    path = tmp_path_factory.mktemp("models")
    (path / "toy.xml").write_text(XML.replace("CONE", "elliptic"))
    return path


def test_square_pads_hold_at_their_corners(folder):
    """Four contacts at the corners: Coulomb gives a radius of sqrt(2) a."""
    grasp = measure(TOY, folder, force=4.0)
    assert grasp.contacts == 8
    assert grasp.force == pytest.approx(4, rel=0.03)
    assert grasp.point_radius == pytest.approx(np.sqrt(2) * A, rel=0.02)
    assert grasp.radius / grasp.load == pytest.approx(np.sqrt(2) * A, rel=0.05)


def test_radius_under_load_does_not_depend_on_grip_or_roll(folder):
    def under_load(**kwargs):
        grasp = measure(TOY, folder, **kwargs)
        return grasp.radius / grasp.load

    base = under_load(force=4.0)
    assert under_load(force=2.0) == pytest.approx(base, rel=0.05)
    assert under_load(force=4.0, roll=0.6) == pytest.approx(base, rel=0.05)


def test_jaw_force_rises_under_twist_and_explains_the_radius(folder):
    """Soft jaws are pushed apart near breakaway, so a light grip holds more.

    Divided by the force at that moment, the radius is Coulomb's again.
    """
    grasp = measure(TOY, folder, force=1.0)
    assert grasp.load > 1.4
    assert grasp.radius > 1.4 * np.sqrt(2) * A
    assert grasp.radius / grasp.load == pytest.approx(np.sqrt(2) * A, rel=0.05)


# One jaw is fixed and its pad is thick, as on the SO arms: the middle between
# the two pads' centres is then inside the fixed pad.
FIXED = f"""
<mujoco>
  <option cone="elliptic" impratio="10" integrator="implicitfast"/>
  <worldbody>
    <body name="left" pos="-0.02 0 0">
      <geom name="left_pad" type="box" size="0.015 {A} {A}" mass="0.05"/>
    </body>
    <body name="right" pos="0.02 0 0">
      <joint name="right" type="slide" axis="-1 0 0" range="0 0.024"/>
      <geom name="right_pad" type="box" size="0.002 {A} {A}" mass="0.05"/>
    </body>
  </worldbody>
  <actuator>
    <position name="grip" joint="right" kp="10000" kv="100" ctrlrange="0 0.024"/>
  </actuator>
</mujoco>
"""


@pytest.mark.parametrize("tilt", [0, 20])
def test_fixed_jaw_does_not_start_inside_the_plate(tmp_path, tilt):
    """tilt turns both pads away from the direction the jaw moves in."""
    xml = FIXED.replace('type="box"', f'type="box" euler="0 0 {tilt}"')
    (tmp_path / "toy.xml").write_text(xml)
    grasp = measure(TOY, tmp_path, force=4.0)
    assert grasp.contacts == 8
    assert grasp.force == pytest.approx(4, rel=0.03)
    assert grasp.radius / grasp.load == pytest.approx(grasp.point_radius, rel=0.05)
    if not tilt:  # tilted, the faces overlap off centre and load the corners unevenly
        assert grasp.point_radius == pytest.approx(np.sqrt(2) * A, rel=0.02)


def two_radii(half=0.008, inner=0.005, outer=0.015):
    """Toy pads made of small spheres: four at each of two radii."""

    def spheres(name, x):
        return "".join(
            f'<geom name="{name}_pad{k}{int(1000 * r)}" type="sphere" size="0.003" mass="0.005" '
            f'pos="{x} {r * np.cos(a)} {r * np.sin(a)}"/>'
            for r in (inner, outer)
            for k, a in enumerate(np.pi / 4 + np.arange(4) * np.pi / 2)
        )

    xml = XML.replace("CONE", "elliptic")
    for name, x in (("left", 0.001), ("right", -0.001)):
        box = f'<geom name="{name}_pad" type="box" size="0.002 {half} {half}" mass="0.05"/>'
        assert box in xml
        xml = xml.replace(box, spheres(name, x))
    return xml


def test_load_moves_to_the_outer_points_under_twist(tmp_path):
    """At rest the eight points of a pad share the grip, so Coulomb gives 10 mm.

    Under twist MuJoCo moves the normal force outwards, and a light grip holds
    what it would with every point at 15 mm.
    """
    (tmp_path / "toy.xml").write_text(two_radii())
    grasp = measure(TOY, tmp_path, force=0.2)
    under_load = grasp.radius / grasp.load
    assert grasp.point_radius == pytest.approx(0.010, rel=0.03)
    assert grasp.loaded_point_radius == pytest.approx(0.015, rel=0.03)
    assert under_load == pytest.approx(0.015, rel=0.03)


def test_wide_plate_that_is_slow_to_spin_up_is_not_held(tmp_path, monkeypatch):
    """A wider plate of the same mass turns less easily but holds no more torque."""
    (tmp_path / "toy.xml").write_text(two_radii())
    monkeypatch.setattr(gripper, "PLATE_HALF", 0.1)
    grasp = measure(TOY, tmp_path, force=0.2)
    assert grasp.radius / grasp.load == pytest.approx(0.015, rel=0.05)  # 0.0167 by speed alone
