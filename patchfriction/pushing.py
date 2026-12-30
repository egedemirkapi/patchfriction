"""A pushing task for robot learning: move a square block to a goal pose.

The block rests on small spheres whose positions decide its friction torque, so
the same task can be run with MuJoCo's corner contacts or with an evenly pressed
face. A point pusher is driven by velocity. The goal is the origin with yaw 0.
Lengths are in metres.
"""

import math

import mujoco
import numpy as np

HALF = 0.05          # half side of the square block
TIP = 0.005          # pusher radius
SPEED = 0.1          # largest pusher speed along x or y, m/s
SUBSTEPS = 20        # of 5 ms: one action lasts 0.1 s
HORIZON = 100        # actions per episode
NEAR = (0.01, np.radians(5))  # success: this close in position and yaw


def square(a):
    """The 4 points (±a, ±a)."""
    return a * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], float)


def grid(n):
    """n x n points spread evenly over the face."""
    s = ((np.arange(n) + 0.5) / n * 2 - 1) * HALF
    return np.array([(x, y) for x in s for y in s])


LAYOUTS = {
    "corners": square(HALF),                      # what MuJoCo gives a box on a plane
    "even": grid(4),                              # an evenly pressed face, within 2 %
    "mid": np.vstack([grid(6)] + [square(HALF)] * 3),  # 75 % even, 25 % at corners
    "inset": square(0.57 * HALF),                 # the 4-sphere repair
}
RANDOM = [square(a * HALF) for a in np.linspace(0.5, 1.0, 16)]


def model(supports, mu=0.3, mu_pusher=0.3):
    ball = "".join(f'<geom type="sphere" size="0.001" pos="{x} {y} 0.001" mass="0" '
                   f'priority="1" friction="{mu} 0 0"/>' for x, y in supports)
    return mujoco.MjModel.from_xml_string(f"""<mujoco>
<option cone="elliptic" impratio="10" timestep="0.005"/>
<worldbody>
  <geom name="floor" type="plane" size="1 1 .1"/>
  <body name="block"><freejoint/>
    <inertial pos="0 0 0" mass="0.2" diaginertia="3.3e-4 3.3e-4 3.3e-4"/>
    <geom type="box" size="{HALF} {HALF} 0.03" mass="0" contype="2" conaffinity="2"/>{ball}</body>
  <body name="pusher" pos="0 0 0.002">
    <joint type="slide" axis="1 0 0" armature="1000"/>
    <joint type="slide" axis="0 1 0" armature="1000"/>
    <geom type="sphere" size="{TIP}" mass="0.01" contype="2" conaffinity="2"
          priority="2" solref="0.01 1" friction="{mu_pusher} 0 0"/></body>
</worldbody></mujoco>""")


def start(rng):
    """A random block pose and pusher position: (x, y, yaw, px, py)."""
    x, y = rng.uniform(-0.1, 0.1, 2)
    yaw = rng.uniform(-np.pi / 3, np.pi / 3)
    around = rng.uniform(0, 2 * np.pi)
    return np.array([x, y, yaw, x + 0.11 * np.cos(around), y + 0.11 * np.sin(around)])


class Push:
    """One episode at a time. ``supports`` is a list: each reset picks one."""

    def __init__(self, supports, seed=0, **friction):
        self.models = [model(s, **friction) for s in supports]
        self.rng = np.random.default_rng(seed)

    def reset(self, state=None):
        self.m = self.models[self.rng.integers(len(self.models))]
        self.d = mujoco.MjData(self.m)
        x, y, yaw, px, py = start(self.rng) if state is None else state
        self.d.qpos[:] = [x, y, 0, np.cos(yaw / 2), 0, 0, np.sin(yaw / 2), px, py]
        mujoco.mj_forward(self.m, self.d)
        self.t = 0
        self.potential = self._potential()
        return self.obs()

    def pose(self):
        q = self.d.qpos
        return float(q[0]), float(q[1]), 2 * math.atan2(q[6], q[3])

    def errors(self):
        x, y, yaw = self.pose()
        return math.hypot(x, y), abs((yaw + math.pi) % (2 * math.pi) - math.pi)

    def success(self):
        position, angle = self.errors()
        return bool(position < NEAR[0] and angle < NEAR[1])

    def obs(self):
        x, y, yaw = self.pose()
        px, py = self.d.qpos[7:9].tolist()
        c, s = math.cos(yaw), math.sin(yaw)

        def back(u, v):  # world to block frame, in units of 10 cm
            return 10 * (c * u + s * v), 10 * (c * v - s * u)

        return np.array([10 * x, 10 * y, s, c, *back(px - x, py - y), *back(-x, -y),
                         10 * px, 10 * py, self.t / HORIZON], np.float32)

    def _potential(self):
        x, y, _ = self.pose()
        position, angle = self.errors()
        px, py = self.d.qpos[7:9].tolist()
        return -(position / 0.05 + angle / 0.5 + 0.3 * math.hypot(px - x, py - y) / 0.05)

    def step(self, action):
        """Returns (obs, reward, done). ``action`` is in [-1, 1] squared."""
        ax, ay = action.tolist()
        self.d.qvel[6] = SPEED * min(max(ax, -1), 1)
        self.d.qvel[7] = SPEED * min(max(ay, -1), 1)
        mujoco.mj_step(self.m, self.d, nstep=SUBSTEPS)
        # the pusher stays on the table
        for i in (7, 8):
            if abs(self.d.qpos[i]) > 0.3:
                self.d.qpos[i] = math.copysign(0.3, self.d.qpos[i])
        self.t += 1
        new = self._potential()
        position, angle = self.errors()
        near = math.exp(-position / NEAR[0] - angle / NEAR[1])
        reward = new - self.potential + 0.1 * near + 0.1 * self.success()
        self.potential = new
        return self.obs(), float(reward), self.t >= HORIZON
