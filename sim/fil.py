"""Firmware-in-the-loop arm simulation (ADR 0004).

    python -m sim.fil --scenario pick_place --joint J2            # full task, writes docs/sim/
    python -m sim.fil --scenario pick_place --duration 3 --no-plot  # short run (what CI checks)

MuJoCo steps the whole arm at the drive's current-loop rate (20 kHz). The driven joint (J2) is moved by
the Helix Drive control library through ``sim.drive.DriveJoint``: the host sends it a position target and,
optionally, an inverse-dynamics torque feed-forward at 1 kHz (the arm's joint_position rate), exactly the
``dc_cmd_t`` a CAN-FD host would send. Every other joint, and J2 in the ``ideal`` run, is an ideal actuator:
an unlimited torque source running computed-torque control on the true model (20 Hz, critically damped),
which tracks almost perfectly and shows what torque the motion really needs.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from helix.spec import JOINT_ORDER, load_spec
from sim import drive as D
from sim import model as M
from sim.trajectory import Trajectory, pick_place

ROOT = Path(__file__).resolve().parents[1]
IDEAL_BW_HZ = 20.0          # computed-torque bandwidth of the ideal actuators (critically damped)
VARIANTS = ("ideal", "drive", "drive_ff", "drive_csv")
# drive      position mode: the host streams pos_target; the drive's own point-to-point planner follows it
# drive_ff   the same plus the inverse-dynamics torque feed-forward (tau_ff)
# drive_csv  velocity mode with the position loop on the host (cyclic synchronous velocity): vel_target =
#            qd_ref + kp (q_ref - q_drive), kp = the drive's own position bandwidth, plus tau_ff


def joint_name(j: str) -> str:
    if j.upper().startswith("J") and j[1:].isdigit():
        return JOINT_ORDER[int(j[1:]) - 1]
    if j in JOINT_ORDER:
        return j
    raise ValueError(f"unknown joint {j}")


def _full_mass(model, data, out) -> None:
    """Dense joint-space inertia (MuJoCo 3.x takes data.qM, 4.x takes data)."""
    try:
        mujoco.mj_fullM(model, data, out)
    except TypeError:  # pragma: no cover - MuJoCo 3.x
        mujoco.mj_fullM(model, out, data.qM)


@dataclass
class Run:
    variant: str
    joint: str
    t: np.ndarray = field(repr=False)
    q_ref: np.ndarray = field(repr=False)        # (n, 6)
    q: np.ndarray = field(repr=False)            # (n, 6)
    tau: np.ndarray = field(repr=False)          # (n,) applied joint torque on the driven joint (N*m)
    tau_need: np.ndarray = field(repr=False)     # (n,) inverse-dynamics torque of the reference (N*m)
    tcp_err: np.ndarray = field(repr=False)      # (n,) |TCP - TCP_ref| (m)
    iq_ref: np.ndarray = field(repr=False)
    iq_limit: np.ndarray = field(repr=False)
    p_ref: np.ndarray = field(repr=False)        # drive's internal trajectory (rad)
    temp: np.ndarray = field(repr=False)
    state: np.ndarray = field(repr=False)
    faults: int = 0
    tau_capability: float = 0.0


def simulate(traj: Trajectory, variant: str = "drive_ff", joint: str = "J2") -> Run:
    if variant not in VARIANTS:
        raise ValueError(f"variant must be one of {VARIANTS}")
    spec = load_spec()
    jn = joint_name(joint)
    j = JOINT_ORDER.index(jn)
    dj = D.DriveJoint()
    ts = dj.p["ts"]
    div = int(round(traj.dt / ts))
    assert abs(div * ts - traj.dt) < 1e-12, "host period must be a whole number of drive ticks"
    # the motor's rotor inertia is on J2 in every variant, so all three move the same arm
    model = M.build(ts, armature={jn: dj.armature}, spec=spec)
    data, ref = mujoco.MjData(model), mujoco.MjData(model)
    site = model.site(M.TCP_SITE).id
    payload = float(spec.raw["mass_estimate"]["payload"]["mass"])
    data.qpos[:] = traj.q[0]
    mujoco.mj_forward(model, data)
    wn = 2 * math.pi * IDEAL_BW_HZ
    kp, kd = wn * wn, 2 * wn
    kp_host = 2 * math.pi * float(spec.raw["drives"][jn]["bandwidth_hz"]["position"])
    driven = variant != "ideal"
    nv = model.nv
    others = [i for i in range(nv) if i != j]
    if driven:
        dj.lib.enable(True)

    n_host = len(traj.q)
    log = {k: np.zeros(n_host) for k in ("tau", "tau_need", "tcp_err", "iq_ref", "iq_limit", "p_ref", "temp",
                                          "state")}
    q_log = np.zeros((n_host, 6))
    tau_acc = 0.0
    carrying = False
    for i in range(n_host):
        qr, qdr, qddr = traj.q[i], traj.qd[i], traj.qdd[i]
        if bool(traj.carry[i]) != carrying:
            carrying = bool(traj.carry[i])
            M.set_payload(model, payload if carrying else 0.0)
        # inverse dynamics of the reference: the torque the motion needs, and the drive's feed-forward
        ref.qpos[:], ref.qvel[:], ref.qacc[:] = qr, qdr, qddr
        mujoco.mj_inverse(model, ref)
        tau_need = float(ref.qfrc_inverse[j])
        if variant in ("drive", "drive_ff"):
            dj.lib.cmd(D.MODE_POSITION, float(qr[j]), 0.0, 0.0, tau_need if variant == "drive_ff" else 0.0)
        elif variant == "drive_csv":
            if dj.lib.state == D.ST_RUN:
                v = float(qdr[j]) + kp_host * (float(qr[j]) - dj.lib.telem("q"))
                dj.lib.cmd(D.MODE_VELOCITY, 0.0, v, 0.0, tau_need)
            else:
                dj.lib.cmd(D.MODE_POSITION, float(qr[j]))
        tau_acc = 0.0
        for k in range(div):
            mujoco.mj_step1(model, data)            # positions, velocities: qM and qfrc_bias of this state
            Mf = np.zeros((nv, nv))
            _full_mass(model, data, Mf)
            # ideal actuators see the reference interpolated inside the host period (they are ideal)
            tk = k * ts
            qi, qdi = qr + qdr * tk + 0.5 * qddr * tk * tk, qdr + qddr * tk
            acc = qddr + kp * (qi - data.qpos) + kd * (qdi - data.qvel)
            if driven:
                # J2's torque is the drive's; solve the joint-space equations for J2's acceleration and the
                # torques the ideal joints need to hold their computed-torque accelerations
                tj = dj.tick(float(data.qpos[j]), float(data.qvel[j]))
                o = others
                acc[j] = (tj - data.qfrc_bias[j] - Mf[j, o] @ acc[o]) / Mf[j, j]
            tau = Mf @ acc + data.qfrc_bias
            if driven:
                tau[j] = tj
            if k == 0:
                q_log[i] = data.qpos
                log["tcp_err"][i] = float(np.linalg.norm(data.site_xpos[site] - ref.site_xpos[site]))
            tau_acc += tau[j]
            data.qfrc_applied[:] = tau
            mujoco.mj_step2(model, data)
        log["tau"][i] = tau_acc / div
        log["tau_need"][i] = tau_need
        if driven:
            L = dj.lib
            log["iq_ref"][i], log["iq_limit"][i], log["p_ref"][i] = (L.telem("iq_ref"), L.telem("iq_limit"),
                                                                     L.telem("p_ref"))
            log["temp"][i], log["state"][i] = dj.motor.temp, L.state
    return Run(variant, jn, np.arange(n_host) * traj.dt, traj.q.copy(), q_log, log["tau"], log["tau_need"],
               log["tcp_err"], log["iq_ref"], log["iq_limit"], log["p_ref"], log["temp"], log["state"],
               dj.lib.faults if driven else 0, dj.tau_capability)


def metrics(r: Run, t0: float) -> dict:
    """Tracking and torque statistics from ``t0`` (after the drive's start-up) to the end."""
    j = JOINT_ORDER.index(r.joint)
    m = r.t >= t0
    e = (r.q[m, j] - r.q_ref[m, j])
    out = {
        "variant": r.variant,
        "joint": r.joint,
        "window_s": [float(t0), float(r.t[-1])],
        "j_err_rms_rad": float(np.sqrt(np.mean(e ** 2))),
        "j_err_max_rad": float(np.max(np.abs(e))),
        "tcp_err_rms_mm": float(1e3 * np.sqrt(np.mean(r.tcp_err[m] ** 2))),
        "tcp_err_max_mm": float(1e3 * np.max(r.tcp_err[m])),
        "tau_peak_nm": float(np.max(np.abs(r.tau[m]))),
        "tau_need_peak_nm": float(np.max(np.abs(r.tau_need[m]))),
        "tau_capability_nm": float(r.tau_capability),
        "need_over_capability_frac": float(np.mean(np.abs(r.tau_need[m]) > r.tau_capability)),
        "faults": int(r.faults),
    }
    if r.variant != "ideal":
        sat = (np.abs(r.iq_ref[m]) >= 0.999 * r.iq_limit[m]) & (r.state[m] == D.ST_RUN)
        es = r.q[m, j] - r.p_ref[m]
        out.update({
            "iq_saturated_frac": float(np.mean(sat)),
            "iq_ref_peak_a": float(np.max(np.abs(r.iq_ref[m]))),
            "servo_err_max_rad": float(np.max(np.abs(es))),   # vs the drive's own trajectory generator
            "planner_lag_max_rad": float(np.max(np.abs(r.p_ref[m] - r.q_ref[m, j]))),
            "winding_temp_max_c": float(np.max(r.temp[m])),
            "in_run_from_s": float(r.t[np.argmax(r.state == D.ST_RUN)]),
        })
    return out


def plot(runs: list[Run], path: Path, t0: float) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    j = JOINT_ORDER.index(runs[0].joint)
    col = {"ideal": "#8b949e", "drive": "#f0883e", "drive_ff": "#58a6ff", "drive_csv": "#3fb950"}
    lab = {"ideal": "ideal actuator", "drive": "Helix Drive, position mode", "drive_ff": "position mode + torque FF",
           "drive_csv": "velocity mode, host position loop + FF"}
    fig, ax = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    r0 = runs[0]
    ax[0].plot(r0.t, r0.q_ref[:, j], "k--", lw=1, label="reference")
    for r in runs:
        ax[0].plot(r.t, r.q[:, j], color=col[r.variant], lw=1.2, label=lab[r.variant])
        ax[1].plot(r.t, 1e3 * (r.q[:, j] - r.q_ref[:, j]), color=col[r.variant], lw=1.2, label=lab[r.variant])
        ax[2].plot(r.t, r.tau, color=col[r.variant], lw=1.2, label=lab[r.variant])
    ax[2].plot(r0.t, r0.tau_need, "k--", lw=1, label="needed (inverse dynamics)")
    for s in (1, -1):
        ax[2].axhline(s * r0.tau_capability, color="#f85149", lw=0.8, ls=":")
    ax[2].text(r0.t[0], 0.93 * r0.tau_capability, "drive iq limit (22 A)", color="#f85149", va="top", fontsize=8)
    ax[0].set_ylabel("J2 angle (rad)")
    ax[1].set_ylabel("J2 error (mrad, symlog)")
    ax[2].set_ylabel("J2 torque (N m)")
    ax[2].set_xlabel("time (s)")
    for a in ax:
        a.axvline(t0, color="#999", lw=0.6)
        a.grid(alpha=0.3)
        a.legend(fontsize=8, loc="upper right")
    ax[0].set_title("Helix Arm pick-and-place, J2 run by the Helix Drive firmware in the loop (simulated)")
    ax[1].set_yscale("symlog", linthresh=0.1)
    ax[1].set_ylim(-300, 300)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="pick_place", choices=["pick_place"])
    ap.add_argument("--joint", default="J2")
    ap.add_argument("--duration", type=float, default=None, help="truncate the trajectory (s)")
    ap.add_argument("--time-scale", type=float, default=1.0, help="<1 runs the same path faster")
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "sim")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args(argv)
    if joint_name(a.joint) != "shoulder_pitch":
        ap.error("only J2 has a Helix Drive so far (spec drives:)")
    traj = pick_place(time_scale=a.time_scale, duration=a.duration)
    t0 = 0.5    # metrics start once the drive is in RUN (cal + align ~0.31 s) at the end of the settle hold
    runs = [simulate(traj, v, a.joint) for v in VARIANTS]
    res = {"scenario": a.scenario, "time_scale": a.time_scale, "duration_s": traj.duration,
           "note": "simulated: no hardware; interim mass model (spec mass_estimate, ADR 0004)",
           "runs": [metrics(r, t0) for r in runs]}
    tag = f"{a.scenario}" + ("" if a.time_scale == 1.0 else f"_x{1 / a.time_scale:g}")
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / f"fil_{tag}.json").write_text(json.dumps(res, indent=2) + "\n")
    if not a.no_plot:
        plot(runs, a.out / f"fil_{tag}.png", t0)
    w = max(len(k) for k in res["runs"][0])
    for k in res["runs"][-1]:
        print(f"{k:<{w}} " + "  ".join(f"{str(r.get(k, '-')):>22.22}" for r in res["runs"]))
    return 0 if all(r["faults"] == 0 for r in res["runs"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
