"""The motor plant against closed-form electrical results (locked rotor, back-EMF, torque constant)."""
import math

import pytest

from sim.drive import MotorPlant, derive, load_drive_spec

P = derive(load_drive_spec())


def _duty_for(vd: float, vq: float, th: float):
    """Average phase duties producing (vd, vq) at rotor angle th (inverse Park + inverse Clarke)."""
    e = P["pole_pairs"] * th
    al = vd * math.cos(e) - vq * math.sin(e)
    be = vd * math.sin(e) + vq * math.cos(e)
    va, vb = al, -0.5 * al + 0.5 * math.sqrt(3) * be
    vc = -va - vb
    return tuple(0.5 + v / P["vbus"] for v in (va, vb, vc))


def test_locked_rotor_step_settles_to_v_over_r():
    m = MotorPlant(P)
    th, vq = 0.3, 1.0
    duty = _duty_for(0.0, vq, th)
    tau = 0.0
    for _ in range(int(10 * P["l_phase"] / P["r_phase"] / P["ts"])):   # 10 electrical time constants
        tau = m.step(True, duty, th, 0.0, P["ts"])
    assert m.i_q == pytest.approx(vq / P["r_phase"], rel=1e-4)
    assert abs(m.i_d) < 1e-6
    assert tau == pytest.approx(P["kt"] * vq / P["r_phase"], rel=1e-4)
    # time constant: after one L/R the current is 1 - 1/e of final
    m2 = MotorPlant(P)
    for _ in range(int(round(P["l_phase"] / P["r_phase"] / P["ts"]))):
        m2.step(True, duty, th, 0.0, P["ts"])
    assert m2.i_q == pytest.approx(vq / P["r_phase"] * (1 - math.exp(-1)), rel=1e-3)


def test_back_emf_balances_at_no_load_speed():
    """With vq = w_e * lambda at the rotor angle, steady state is zero current. The duties are held for a
    tick while the rotor turns, so they are computed for the mid-tick angle (what the drive's angle
    compensation does)."""
    m = MotorPlant(P)
    w = 50.0
    th = 0.0
    for _ in range(2000):
        duty = _duty_for(0.0, P["pole_pairs"] * w * P["lambda_pm"], th + 0.5 * w * P["ts"])
        m.step(True, duty, th, w, P["ts"])
        th += w * P["ts"]
    # residual from the vector turning 0.05 rad electrical during a tick; tolerance 0.1 % of the current the
    # same EMF would drive through R if it were not balanced
    i_ref = P["pole_pairs"] * w * P["lambda_pm"] / P["r_phase"]
    assert abs(m.i_q) < 1e-3 * i_ref and abs(m.i_d) < 1e-3 * i_ref


def test_kt_matches_kv():
    """Kt (amplitude-invariant dq) = 60 / (2 pi Kv) * sqrt(3)/2 ... = 1.5 * pp * lambda; for KV100 ~0.0827."""
    assert P["kt"] == pytest.approx(60 / (2 * math.pi * 100) * math.sqrt(3) / 2, rel=1e-12)


def test_bridge_off_no_current():
    m = MotorPlant(P)
    m.i_q = 5.0
    assert m.step(False, (0.5, 0.5, 0.5), 0.0, 10.0, P["ts"]) == 0.0
    assert m.i_q == 0.0
