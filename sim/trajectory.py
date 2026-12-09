"""Pick-and-place reference: the README IK demo's task (scripts/ik_demo.py) as a timed joint trajectory.

The arm starts upright (J2 = -pi/2, every other joint 0: the centre of mass is over the shoulder, so the
drive can calibrate and align without holding gravity), moves in joint space to the tool-down home pose,
then follows the tool-down TCP path (minimum-jerk Cartesian segments with a 90 deg wrist turn), solved
sample by sample with the M1 closed-form IK. Velocities and accelerations are central differences of the
joint samples at the host rate.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from helix.kinematics import ik
from helix.kinematics.workspace import tool_down
from helix.spec import Spec, load_spec

PICK = np.array([0.34, -0.20, 0.05])     # TCP at the grasp (the block rests on the table below it)
PLACE = np.array([0.20, 0.30, 0.05])
LIFT = 0.17
HOME_TCP = np.array([0.30, 0.0, 0.30])
UPRIGHT = np.array([0.0, -np.pi / 2, 0.0, 0.0, 0.0, 0.0])
SETTLE_S = 0.5          # hold at the upright pose while the drive calibrates its ADC and aligns (~0.31 s)
TO_HOME_S = 2.0


def segments():
    """(from, to, yaw0, yaw1, seconds, carrying, label): the TCP path after the home pose."""
    up = np.array([0.0, 0.0, LIFT])
    return [
        (HOME_TCP, PICK + up, 0.0, 0.0, 1.6, False, "approach"),
        (PICK + up, PICK, 0.0, 0.0, 1.0, False, "descend"),
        (PICK, PICK, 0.0, 0.0, 0.4, False, "grasp"),
        (PICK, PICK + up, 0.0, 0.0, 1.0, True, "lift"),
        (PICK + up, PLACE + up, 0.0, np.pi / 2, 2.2, True, "transfer + 90 deg wrist turn"),
        (PLACE + up, PLACE, np.pi / 2, np.pi / 2, 1.0, True, "place"),
        (PLACE, PLACE, np.pi / 2, np.pi / 2, 0.4, False, "release"),
        (PLACE, HOME_TCP, np.pi / 2, 0.0, 1.8, False, "return"),
    ]


def min_jerk(s):
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def target(p, yaw: float) -> np.ndarray:
    T = tool_down(p)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ T[:3, :3]
    return T


@dataclass
class Trajectory:
    dt: float
    q: np.ndarray        # (n, 6) rad
    qd: np.ndarray       # (n, 6) rad/s
    qdd: np.ndarray      # (n, 6) rad/s^2
    carry: np.ndarray    # (n,) bool: the block is in the gripper
    label: list[str]

    @property
    def duration(self) -> float:
        return len(self.q) * self.dt

    def index(self, t: float) -> int:
        return min(max(int(t / self.dt), 0), len(self.q) - 1)


def pick_place(dt: float = 1e-3, time_scale: float = 1.0, spec: Spec | None = None,
               duration: float | None = None) -> Trajectory:
    """Sampled at ``dt``; ``time_scale`` < 1 runs the same path faster; ``duration`` truncates (CI)."""
    spec = spec or load_spec()
    g = ik.Geometry.from_spec(spec)
    q_home = ik.nearest(g, target(HOME_TCP, 0.0), np.zeros(6))
    qs, carry, lab = [], [], []
    for _ in range(int(round(SETTLE_S / dt))):
        qs.append(UPRIGHT.copy()); carry.append(False); lab.append("settle")
    n = int(round(TO_HOME_S * time_scale / dt))
    for s in min_jerk(np.arange(1, n + 1) / n):
        qs.append(UPRIGHT + (q_home - UPRIGHT) * s); carry.append(False); lab.append("to home")
    q = q_home
    for a, b, y0, y1, sec, c, name in segments():
        n = int(round(sec * time_scale / dt))
        for s in min_jerk(np.arange(1, n + 1) / n):
            q = ik.nearest(g, target(a + (b - a) * s, y0 + (y1 - y0) * s), q)
            qs.append(q); carry.append(c); lab.append(name)
    Q = np.array(qs)
    if duration is not None:
        k = int(round(duration / dt))
        Q, carry, lab = Q[:k], carry[:k], lab[:k]
    Qd = np.gradient(Q, dt, axis=0)
    Qdd = np.gradient(Qd, dt, axis=0)
    assert np.all(Q >= spec.lower - 1e-12) and np.all(Q <= spec.upper + 1e-12), "reference leaves the limits"
    return Trajectory(dt, Q, Qd, Qdd, np.array(carry), lab)
