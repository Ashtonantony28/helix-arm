"""Firmware in the loop on a short pick-and-place prefix (CI). Full run: python -m sim.fil."""
import numpy as np
import pytest

from helix.spec import JOINT_ORDER
from sim import drive as D
from sim.fil import metrics, simulate
from sim.trajectory import pick_place

J2 = JOINT_ORDER.index("shoulder_pitch")
T0 = 0.5


@pytest.fixture(scope="module")
def runs():
    traj = pick_place(duration=3.5)       # settle + start-up, joint move to home, start of the approach
    return {v: simulate(traj, v) for v in ("ideal", "drive_ff", "drive_csv")}


def test_drive_starts_up_and_runs_without_faults(runs):
    for v in ("drive_ff", "drive_csv"):
        r = runs[v]
        assert r.faults == 0
        t_run = r.t[np.argmax(r.state == D.ST_RUN)]
        assert 0.30 < t_run < T0                       # ADC cal 256 ticks + align 0.30 s
        assert np.all(r.state[r.t >= T0] == D.ST_RUN)


def test_ideal_actuator_tracks(runs):
    m = metrics(runs["ideal"], T0)
    assert m["j_err_max_rad"] < 1e-5
    assert m["tcp_err_max_mm"] < 0.01


def test_position_mode_error_is_the_drive_planner_lag(runs):
    """Position mode follows a streamed target through the drive's own v/a-limited planner, so it lags;
    the servo itself (vs the planner's output) stays tight."""
    m = metrics(runs["drive_ff"], T0)
    assert m["servo_err_max_rad"] < 1.5e-3
    assert m["j_err_max_rad"] <= m["planner_lag_max_rad"] + m["servo_err_max_rad"] + 1e-6
    assert m["j_err_max_rad"] < 0.03


def test_velocity_mode_with_host_loop_tracks_tightly(runs):
    m = metrics(runs["drive_csv"], T0)
    assert m["j_err_max_rad"] < 5e-4
    assert m["tcp_err_max_mm"] < 0.2


def test_torque_matches_inverse_dynamics_and_never_saturates(runs):
    ideal = metrics(runs["ideal"], T0)
    for v in ("drive_ff", "drive_csv"):
        m = metrics(runs[v], T0)
        assert m["iq_saturated_frac"] == 0.0
        assert m["tau_peak_nm"] < m["tau_capability_nm"]
        r = runs[v]
        sl = r.t >= T0
        # delivered torque follows what the motion needs (1 kHz means; friction and current ripple aside)
        assert np.sqrt(np.mean((r.tau[sl] - r.tau_need[sl]) ** 2)) < 1.0
    assert ideal["need_over_capability_frac"] == 0.0
