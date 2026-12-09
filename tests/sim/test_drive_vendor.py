"""spec/arm.yaml agrees with the vendored Helix Drive (ADR 0004): the drive spec is the source of truth for
drive values, the arm spec mirrors them, and neither may drift silently."""
import math
import re

import pytest

from helix.spec import load_spec
from sim import drive as D


@pytest.fixture(scope="module")
def specs():
    return load_spec().raw, D.load_drive_spec()


def test_joint_mcu_is_g474(specs):
    arm, _ = specs
    jd = arm["joint_driver"]
    assert jd["mcu"].startswith("STM32G474")      # Helix Drive ADR 0005: the G431 cannot hold two MCUboot slots
    assert jd["flash_kb"] == 512
    assert jd["sysclk_hz"] == 170_000_000


def test_vendored_commit_pinned():
    c = (D.VENDOR / "HELIX_DRIVE_COMMIT").read_text().strip()
    assert re.fullmatch(r"[0-9a-f]{40}", c)


def test_drive_mirror_matches_drive_spec(specs):
    arm, dr = specs
    a = arm["drives"]["shoulder_pitch"]
    m, c, ra = dr["motor"], dr["control"], dr["rates"]
    assert a["motor"] == m["name"]
    for k in ("kv_rpm_per_v", "pole_pairs", "r_phase_ohm", "l_phase_h", "j_rotor_kgm2"):
        assert a[k] == m[k], k
    assert a["ratio"] == dr["reducer"]["ratio"] == arm["modules"]["L"]["ratio"]
    assert a["iq_max_a"] == c["iq_max_a"]
    assert a["f_current_hz"] == ra["f_current_hz"]
    assert a["velocity_div"] == ra["velocity_div"] and a["position_div"] == ra["position_div"]
    assert a["bandwidth_hz"] == {"current": c["current_bw_hz"], "velocity": c["velocity_bw_hz"],
                                 "position": c["position_bw_hz"]}
    assert a["amax_rad_s2"] == dr["load"]["amax_rad_s2"]
    assert a["following_error_rad"] == dr["faults"]["following_error_rad"]


def test_drive_limits_match_arm_joint(specs):
    arm, dr = specs
    j = load_spec().joint("shoulder_pitch")
    assert tuple(dr["load"]["q_limits_rad"]) == j.limits
    assert dr["load"]["vmax_rad_s"] == j.vmax
    assert dr["load"]["peak_torque_nm"] == arm["modules"]["L"]["peak_torque_nm"]
    assert dr["power"]["vbus_v"] == arm["ratings"]["bus_voltage_v"]
    assert dr["rates"]["f_current_hz"] in range(arm["rates_hz"]["foc"][0], arm["rates_hz"]["foc"][1] + 1)


def test_plant_constants_match_firmware_header():
    """The plant derives Kt, lambda and the ADC scale as Helix Drive does; the generated firmware header
    (float32) must agree, or the plant and the firmware would disagree about the same motor."""
    hdr = (D.LIB_DIR / "include" / "drivectl" / "drive_params.h").read_text()
    dp = {k: float(v) for k, v in re.findall(r"#define DP_(\w+) \(([-+0-9.e]+)f?U?\)", hdr)}
    p = D.derive(D.load_drive_spec())
    for name, key in (("KT", "kt"), ("LAMBDA_PM", "lambda_pm"), ("AMPS_PER_COUNT", "amps_per_count"),
                      ("RATIO", "ratio"), ("R_PHASE", "r_phase"), ("L_PHASE", "l_phase"), ("TS", "ts"),
                      ("IQ_MAX", "iq_max"), ("ADC_MID", "adc_mid")):
        assert dp[name] == pytest.approx(p[key], rel=1e-6), name
    assert dp["ENC_COUNTS"] == p["enc_counts"] and dp["POLE_PAIRS"] == p["pole_pairs"]
    assert math.isclose(D.DriveJoint.tau_capability.fget(type("x", (), {"p": p})()), 22 * p["kt"] * 20)
