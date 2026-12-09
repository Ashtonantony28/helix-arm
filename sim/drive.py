"""Firmware in the loop for one joint: the Helix Drive control library driving a motor model whose rotor is
the MuJoCo joint (ADR 0004).

* ``DriveLib`` builds the vendored ``third_party/helix-drive/drivectl`` (the same C11 sources the Zephyr app
  compiles) as a host shared library and calls it through its SIL API, once per 50 us current-loop tick.
* ``MotorPlant`` is Helix Drive's own plant (``helixdrive/plant.py`` at the vendored commit) cut at the rotor:
  surface-PM motor in the rotor dq frame, average-value inverter, first-order winding thermal model, and the
  sensor front end (ADC with offsets, motor and output encoders). Its mechanics are NOT integrated here: the
  rigid reducer ties the rotor to the MuJoCo joint (theta_motor = N q), the rotor inertia is the joint's
  armature, and the electromagnetic torque times N (minus friction) is applied to the joint.

Every constant comes from the vendored ``drive.yaml`` and is derived exactly as Helix Drive derives it.
"""
from __future__ import annotations

import ctypes as C
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / "third_party" / "helix-drive"
LIB_DIR = VENDOR / "drivectl"
BUILD = ROOT / "build" / "drivectl"
SQRT3 = math.sqrt(3.0)
TWO_PI = 2.0 * math.pi

# drivectl enums (drive.h)
ST_IDLE, ST_CAL_ADC, ST_ALIGN, ST_RUN, ST_FAULT = range(5)
MODE_POSITION, MODE_VELOCITY, MODE_TORQUE = range(3)
TELEM_KEYS = ("ia", "ib", "id", "iq", "vd", "vq", "id_ref", "iq_ref", "vel_ref", "q", "qd", "p_ref",
              "theta_e", "iq_limit")


def load_drive_spec(path: Path = VENDOR / "drive.yaml") -> dict:
    return yaml.safe_load(path.read_text())


def derive(s: dict) -> dict[str, float]:
    """The plant-side constants, derived as helixdrive/params.py derives them (amplitude-invariant dq)."""
    m, r, se, ra, pm = s["motor"], s["reducer"], s["sensors"], s["rates"], s["plant_model"]
    pp = int(m["pole_pairs"])
    ke_ll = 60.0 / (TWO_PI * m["kv_rpm_per_v"])
    lam = ke_ll / SQRT3 / pp
    return {
        "pole_pairs": float(pp), "r_phase": m["r_phase_ohm"], "l_phase": m["l_phase_h"], "lambda_pm": lam,
        "kt": 1.5 * pp * lam, "j_rotor": m["j_rotor_kgm2"], "b_motor": m["b_viscous_nms"], "ratio": r["ratio"],
        "coulomb_out": r["coulomb_out_nm"], "viscous_out": r["viscous_out_nms"], "ts": 1.0 / ra["f_current_hz"],
        "vbus": s["power"]["vbus_v"], "enc_counts": float(1 << se["encoder_bits"]),
        "out_enc_counts": float(1 << se["out_encoder_bits"]), "adc_mid": float(1 << (se["adc_bits"] - 1)),
        "amps_per_count": se["adc_amps_full_scale"] / float(1 << se["adc_bits"]),
        "iq_max": s["control"]["iq_max_a"], "position_div": float(ra["position_div"]),
        "coulomb_smoothing": pm["coulomb_smoothing_rad_s"], "rth": pm["thermal_rth_k_per_w"],
        "cth": pm["thermal_cth_j_per_k"], "ambient": pm["ambient_c"], "substeps": float(pm["substeps"]),
        "enc_offset": pm["enc_mount_offset_rad"], "adc_off_a": float(pm["adc_offset_counts"][0]),
        "adc_off_b": float(pm["adc_offset_counts"][1]),
    }


def build_lib(force: bool = False) -> Path:
    so = BUILD / "libdrivectl_shared.so"
    srcs = [p for p in LIB_DIR.rglob("*") if p.is_file()]
    if force or not so.exists() or max(p.stat().st_mtime for p in srcs) > so.stat().st_mtime:
        subprocess.run(["cmake", "-S", str(LIB_DIR), "-B", str(BUILD), "-DCMAKE_BUILD_TYPE=Release"],
                       check=True, capture_output=True)
        subprocess.run(["cmake", "--build", str(BUILD), "--target", "drivectl_shared"], check=True,
                       capture_output=True)
    return so


class DriveLib:
    """One drivectl instance through sil_api.c (the host SIL entry points Helix Drive tests use)."""

    def __init__(self) -> None:
        L = self.lib = C.CDLL(str(build_lib()))
        L.sil_new.restype = C.c_void_p
        L.sil_free.argtypes = [C.c_void_p]
        L.sil_step.argtypes = [C.c_void_p, C.POINTER(C.c_int32), C.POINTER(C.c_float),
                               C.POINTER(C.c_float), C.POINTER(C.c_float)]
        L.sil_enable.argtypes = [C.c_void_p, C.c_int]
        L.sil_cmd.argtypes = [C.c_void_p, C.c_int, C.c_float, C.c_float, C.c_float, C.c_float]
        self.h = C.c_void_p(L.sil_new())
        self.im = (C.c_int32 * 5)()
        self.fm = (C.c_float * 2)()
        self.out = (C.c_float * 4)()
        self.tel = (C.c_float * 16)()

    def __del__(self) -> None:
        try:
            self.lib.sil_free(self.h)
        except Exception:  # pragma: no cover - interpreter shutdown
            pass

    def enable(self, en: bool = True) -> None:
        self.lib.sil_enable(self.h, 1 if en else 0)

    def cmd(self, mode: int, pos: float = 0.0, vel: float = 0.0, tau: float = 0.0, tau_ff: float = 0.0) -> None:
        self.lib.sil_cmd(self.h, mode, pos, vel, tau, tau_ff)

    def step(self, adc_a: int, adc_b: int, enc: int, enc_out: int, vbus: float, temp: float):
        im, fm = self.im, self.fm
        im[0], im[1], im[2], im[3], im[4] = adc_a, adc_b, enc, enc_out, 1
        fm[0], fm[1] = vbus, temp
        self.lib.sil_step(self.h, im, fm, self.out, self.tel)
        o = self.out
        return o[0] > 0.5, (o[1], o[2], o[3])

    def telem(self, key: str) -> float:
        return float(self.tel[TELEM_KEYS.index(key)])

    @property
    def state(self) -> int:
        return int(self.tel[14])

    @property
    def faults(self) -> int:
        return int(self.tel[15])


@dataclass
class MotorPlant:
    """Electrical + thermal motor model and sensors; the rotor angle and speed come from the joint."""

    p: dict
    i_d: float = 0.0
    i_q: float = 0.0
    temp: float = 25.0

    def __post_init__(self) -> None:
        self.temp = self.p["ambient"]

    def _vdq(self, duty, th):
        da, db, dc = duty
        vb_ = self.p["vbus"]
        va, vb, vc = da * vb_, db * vb_, dc * vb_
        vn = (va + vb + vc) / 3.0
        va, vb = va - vn, vb - vn
        al, be = va, (va + 2.0 * vb) / SQRT3
        e = self.p["pole_pairs"] * th
        s, c = math.sin(e), math.cos(e)
        return al * c + be * s, be * c - al * s

    def step(self, pwm_en: bool, duty, th0: float, w: float, dt: float) -> float:
        """Advance currents and temperature over one tick with the rotor at th0 + w t; return the mean
        electromagnetic torque over the tick (N*m, motor side)."""
        p = self.p
        R, Lp, lam, pp = p["r_phase"], p["l_phase"], p["lambda_pm"], p["pole_pairs"]
        we = pp * w
        if not pwm_en:
            self.i_d = self.i_q = 0.0   # bridge off: phases float, currents held at zero (as helixdrive/plant.py)
            self._thermal(dt)
            return 0.0
        n = int(p["substeps"])
        h = dt / n
        i_d, i_q = self.i_d, self.i_q
        iq_int = 0.0

        def f(t, x_d, x_q):
            vd, vq = self._vdq(duty, th0 + w * t)
            return ((vd - R * x_d + we * Lp * x_q) / Lp,
                    (vq - R * x_q - we * Lp * x_d - we * lam) / Lp)

        t = 0.0
        for _ in range(n):
            k1 = f(t, i_d, i_q)
            k2 = f(t + h / 2, i_d + h / 2 * k1[0], i_q + h / 2 * k1[1])
            k3 = f(t + h / 2, i_d + h / 2 * k2[0], i_q + h / 2 * k2[1])
            k4 = f(t + h, i_d + h * k3[0], i_q + h * k3[1])
            iq_new = i_q + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            iq_int += h * (i_q + iq_new) / 2
            i_d = i_d + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            i_q = iq_new
            t += h
        self.i_d, self.i_q = i_d, i_q
        self._thermal(dt)
        return 1.5 * pp * lam * iq_int / dt

    def _thermal(self, dt: float) -> None:
        p = self.p
        ploss = 1.5 * p["r_phase"] * (self.i_d ** 2 + self.i_q ** 2)
        self.temp += dt * (ploss - (self.temp - p["ambient"]) / p["rth"]) / p["cth"]

    def phase_currents(self, th: float) -> tuple[float, float]:
        e = self.p["pole_pairs"] * th
        s, c = math.sin(e), math.cos(e)
        al = self.i_d * c - self.i_q * s
        be = self.i_d * s + self.i_q * c
        return al, -0.5 * al + 0.5 * SQRT3 * be

    def sense(self, th: float, q: float) -> tuple[int, int, int, int, float, float]:
        p = self.p
        ia, ib = self.phase_currents(th)
        top = 2 * p["adc_mid"] - 1

        def adc(i, off):
            v = i / p["amps_per_count"] + p["adc_mid"] + off
            return int(min(max(math.floor(v + 0.5), 0), top))

        enc = int(math.floor(((th + p["enc_offset"]) % TWO_PI) / TWO_PI * p["enc_counts"])) % int(p["enc_counts"])
        enc_out = int(math.floor((q % TWO_PI) / TWO_PI * p["out_enc_counts"])) % int(p["out_enc_counts"])
        return adc(ia, p["adc_off_a"]), adc(ib, p["adc_off_b"]), enc, enc_out, p["vbus"], self.temp


class DriveJoint:
    """Helix Drive on one MuJoCo joint: call ``tick(q, qd)`` once per current-loop period; it returns the
    joint torque (N*m) to apply for that period."""

    def __init__(self, spec: dict | None = None) -> None:
        self.p = derive(spec or load_drive_spec())
        self.lib = DriveLib()
        self.motor = MotorPlant(self.p)
        self.te = 0.0
        self.tau = 0.0

    @property
    def armature(self) -> float:
        """Rotor inertia reflected to the joint (kg m^2): the MuJoCo joint armature."""
        return self.p["j_rotor"] * self.p["ratio"] ** 2

    @property
    def tau_capability(self) -> float:
        """Peak joint torque at the drive's iq limit, before friction (N*m)."""
        return self.p["iq_max"] * self.p["kt"] * self.p["ratio"]

    def tick(self, q: float, qd: float) -> float:
        p = self.p
        n = p["ratio"]
        th, w = n * q, n * qd
        pwm, duty = self.lib.step(*self.motor.sense(th, q))
        self.te = self.motor.step(pwm, duty, th, w, p["ts"])
        tau_f = p["coulomb_out"] * math.tanh(qd / p["coulomb_smoothing"]) + p["viscous_out"] * qd
        self.tau = n * (self.te - p["b_motor"] * w) - tau_f
        return self.tau
