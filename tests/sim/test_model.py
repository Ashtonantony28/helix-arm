"""The generated MuJoCo model against analytic references (CLAUDE.md: analytic before numeric)."""
import mujoco
import numpy as np
import pytest

from helix.spec import fk, load_spec
from sim import model as M

G = M.GRAVITY


@pytest.fixture(scope="module")
def mdl():
    return M.build(5e-5, armature={"shoulder_pitch": 0.12})


def test_kinematics_match_spec_fk(mdl):
    """MuJoCo's TCP equals helix.spec.fk (the ADR 0001 reference chain) at random in-limit poses."""
    s = load_spec()
    d = mujoco.MjData(mdl)
    rng = np.random.default_rng(0)
    site = mdl.site(M.TCP_SITE).id
    for _ in range(50):
        q = rng.uniform(s.lower, s.upper)
        d.qpos[:] = q
        mujoco.mj_kinematics(mdl, d)
        T = fk(s, q)["tcp"]
        assert np.allclose(d.site_xpos[site], T[:3, 3], atol=1e-12)
        assert np.allclose(d.site_xmat[site].reshape(3, 3), T[:3, :3], atol=1e-12)


def test_limits_are_radians(mdl):
    s = load_spec()
    assert np.allclose(mdl.jnt_range, np.c_[s.lower, s.upper])


def _gravity_j2_zero_pose(payload: float) -> float:
    """Hand sum: at the zero pose every link lies along +x from the shoulder, so the J2 holding torque is
    -g * sum(m_i * x_i) with x_i the horizontal distance of each mass from the shoulder axis."""
    s = load_spec()
    me = s.raw["mass_estimate"]["links"]
    x0 = 0.0
    tot = 0.0
    for j in s.joints:
        if j.name == "base_yaw":
            continue
        if j.name != "shoulder_pitch":
            x0 += j.origin[0]
        tot += me[j.name]["mass"] * (x0 + me[j.name]["com"][0])
    tcp_x = sum(j.origin[0] for j in s.joints[2:]) + s.tcp[0]
    return -G * (tot + payload * tcp_x)


@pytest.mark.parametrize("payload", [0.0, 1.0])
def test_static_gravity_torque_matches_hand_sum(mdl, payload):
    d = mujoco.MjData(mdl)
    M.set_payload(mdl, payload)
    try:
        d.qpos[:] = 0.0
        mujoco.mj_inverse(mdl, d)
        assert d.qfrc_inverse[1] == pytest.approx(_gravity_j2_zero_pose(payload), rel=1e-6)
    finally:
        M.set_payload(mdl, 0.0)


def test_upright_has_no_gravity_torque_on_j2(mdl):
    """The start pose: everything above the shoulder, so the drive can align without holding a load."""
    d = mujoco.MjData(mdl)
    d.qpos[:] = [0, -np.pi / 2, 0, 0, 0, 0]
    mujoco.mj_inverse(mdl, d)
    assert abs(d.qfrc_inverse[1]) < 1e-9


def test_armature_is_reflected_rotor_inertia():
    from sim.drive import DriveJoint, derive, load_drive_spec
    p = derive(load_drive_spec())
    assert DriveJoint.armature.fget(type("x", (), {"p": p})()) == pytest.approx(3.0e-4 * 20 ** 2)


def test_arm_mass_within_rating():
    raw = load_spec().raw
    moving = sum(v["mass"] for v in raw["mass_estimate"]["links"].values())
    assert moving <= raw["ratings"]["arm_mass_max_kg"]
    assert raw["mass_estimate"]["payload"]["mass"] == raw["ratings"]["payload_kg"]
