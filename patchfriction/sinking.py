"""How deep a resting contact sinks with each friction cone."""

import mujoco
import numpy as np


def stiffness_ratio(mu, impratio=1.0, condim=3):
    """Normal stiffness of a pyramidal contact over that of an elliptic one.

    MuJoCo gives every pyramid edge R = 2 mu^2 / impratio * R0, with R0 taken
    from a diagonal inertia that is (1 + mu^2) times the elliptic one. The
    2 (condim - 1) edges of a resting contact push in parallel.
    """
    if condim == 1:
        return 1.0
    return (condim - 1) * impratio / (mu**2 * (1 + mu**2))


def rest_depth(cone, mu, impratio=1.0, condim=3, shape="sphere", solimp=(0.9, 0.95, 0.001),
               timeconst=0.02, side_load=0.0, seconds=6.0):
    """Depth (m) at which a free 0.3 kg body rests on a plane.

    side_load is a horizontal force as a share of mu * m * g.
    """
    size = {"sphere": 'type="sphere" size=".02"', "box": 'type="box" size=".04 .04 .02"'}[shape]
    contact = (f'condim="{condim}" friction="{mu} .005 .0001" solref="{timeconst} 1" '
               f'solimp="{" ".join(map(str, solimp))}"')
    model = mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <option cone="{cone}" impratio="{impratio}" tolerance="1e-12" iterations="200"/>
      <worldbody>
        <geom type="plane" size="1 1 .1" {contact}/>
        <body name="object" pos="0 0 .0201">
          <freejoint/><geom {size} mass=".3" {contact}/>
        </body>
      </worldbody>
    </mujoco>""")
    data = mujoco.MjData(model)
    force = side_load * mu * 0.3 * 9.81
    for _ in range(int(seconds / model.opt.timestep)):
        # applied at the height of the contacts, so it does not turn the body
        point = data.qpos[:3] - [0, 0, 0.02]
        data.qfrc_applied[:] = 0
        mujoco.mj_applyFT(model, data, [force, 0, 0], [0, 0, 0], point,
                          model.body("object").id, data.qfrc_applied)
        mujoco.mj_step(model, data)
    if np.abs(data.qvel[[2, 3, 4, 5]]).max() > 1e-5 or not data.ncon:
        raise RuntimeError(f"not at rest: {data.qvel}")
    return float(np.mean([-c.dist for c in data.contact]))
