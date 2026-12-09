"""MuJoCo model of the arm, generated from ``spec/arm.yaml`` (never hand-edited).

Bodies follow the ADR 0001 joint chain: each body sits at its joint's ``origin`` in the parent frame with
no rotation (all frames are base-aligned at the zero pose), and each hinge turns about the spec ``axis``,
so MuJoCo's right-hand convention gives the spec signs (+pitch moves +x toward -z). Mass properties come
from the spec's interim ``mass_estimate`` (ADR 0004) until M2 sizing exists. Collision is off: the M1
capsule envelope is checked kinematically, and the capsules here are only for viewing.
"""
from __future__ import annotations

import mujoco
import numpy as np

from helix.spec import Spec, load_spec

PAYLOAD_BODY = "payload"
TCP_SITE = "tcp"
GRAVITY = 9.81


def _v(x) -> str:
    return " ".join(f"{float(a):.9g}" for a in x)


def mjcf(spec: Spec, timestep: float, armature: dict[str, float] | None = None) -> str:
    raw = spec.raw
    me = raw["mass_estimate"]
    k2 = float(me["gyration_radius_m"]) ** 2
    caps: dict[str, list[dict]] = {}
    for c in raw["collision"]["capsules"]:
        caps.setdefault(c["link"], []).append(c)
    armature = armature or {}

    def geoms(link: str) -> str:
        return "".join(
            f'<geom type="capsule" fromto="{_v(c["a"])} {_v(c["b"])}" size="{c["r"]}" '
            f'contype="0" conaffinity="0" rgba="0.35 0.55 0.85 0.5"/>' for c in caps.get(link, []))

    xml = geoms("base")
    close = ""
    for j in spec.joints:
        lm = me["links"][j.name]
        m = float(lm["mass"])
        lo, hi = j.limits
        xml += (f'<body name="{j.name}" pos="{_v(j.origin)}">'
                f'<joint name="{j.name}" type="hinge" axis="{_v(j.axis)}" range="{lo} {hi}" limited="true" '
                f'armature="{armature.get(j.name, 0.0):.9g}" damping="0"/>'
                f'<inertial pos="{_v(lm["com"])}" mass="{m}" diaginertia="{_v([m * k2] * 3)}"/>'
                + geoms(j.name))
        close += "</body>"
    xml += (f'<site name="{TCP_SITE}" pos="{_v(spec.tcp)}" size="0.01"/>'
            f'<body name="{PAYLOAD_BODY}" pos="{_v(spec.tcp)}">'
            f'<inertial pos="0 0 0" mass="1e-6" diaginertia="1e-9 1e-9 1e-9"/></body>')
    return (f'<mujoco model="helix_arm"><compiler angle="radian"/>'
            f'<option timestep="{timestep:.9g}" gravity="0 0 {-GRAVITY}" integrator="Euler">'
            f'<flag contact="disable"/></option>'
            f'<worldbody>{xml}{close}</worldbody></mujoco>')


def build(timestep: float, armature: dict[str, float] | None = None, spec: Spec | None = None) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(mjcf(spec or load_spec(), timestep, armature))


def set_payload(model: mujoco.MjModel, mass: float) -> None:
    """Attach (mass > 0) or drop the carried block: a point mass at the TCP."""
    b = model.body(PAYLOAD_BODY).id
    model.body_mass[b] = max(mass, 1e-6)
    model.body_inertia[b] = np.full(3, 1e-9)
