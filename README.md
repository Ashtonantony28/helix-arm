# Helix Arm

A desktop 6-axis robot arm (6 joints + gripper, 1.0 kg at 600 mm reach) designed from the actuator up and
proven entirely in simulation: own BLDC + cycloidal/planetary joint modules, joint-driver and hub PCBs,
FOC firmware, rigid-body dynamics and a firmware-in-the-loop MuJoCo twin. Its hub speaks the
[vla-arm](https://github.com/Ashtonantony28/vla-arm) protocol so vla-arm's policies can run on it.

The plan is in [docs/PLAN.md](docs/PLAN.md). Nothing has been built or measured on hardware.

## Demo

![Closed-form IK on a pick-and-place path](docs/media/ik-demo.gif)

The M1 kinematics drive a tool-down pick-and-place path (`python scripts/ik_demo.py`, [MP4](docs/media/ik-demo.mp4)).
At every frame the closed-form IK picks the in-limit branch nearest the previous one. Before the frame is
drawn, the script checks that forward kinematics reproduces the target pose (error < 1e-9), that every joint
is inside its spec limit, and that the capsule envelope is collision-free with the 5 mm margin. The arm is
drawn as its M1 collision capsules, because CAD comes in M3. This is kinematics only, with no dynamics or
hardware.

| Reachable workspace (arm plane) | Manipulability, gripper pointing down |
|---|---|
| ![workspace](docs/kinematics/workspace_rz.png) | ![manipulability](docs/kinematics/manipulability_rz.png) |

## Firmware in the loop: Helix Drive on J2

![J2 tracking and torque with the Helix Drive firmware in the loop](docs/sim/fil_pick_place.png)

`python -m sim.fil --scenario pick_place --joint J2` runs the same pick-and-place task in MuJoCo with the
shoulder joint driven by the [Helix Drive](https://github.com/Ashtonantony28/helix-drive) control library
(the C that its Zephyr image runs, vendored at a pinned commit) at its 20 kHz current-loop rate, against a
motor model whose rotor is the MuJoCo joint ([ADR 0004](docs/adr/0004-joint-mcu-g474-and-drive-in-the-loop.md)).
The other joints are ideal actuators. Simulated only, on an interim mass model (spec `mass_estimate`):

| J2 on the pick-and-place task (11.9 s) | ideal actuator | drive, position mode | position mode + torque FF | drive velocity mode, host position loop + FF |
|---|---|---|---|---|
| J2 tracking error, max / rms (mrad) | 0.001 / 0.001 | 53.9 / 14.2 | 53.9 / 14.2 | 0.10 / 0.04 |
| TCP error, max (mm) | 0.0005 | 15.6 | 15.6 | 0.04 |
| J2 torque peak (N m); needed 12.3 | 12.3 | 13.4 | 13.4 | 13.1 |
| drive iq peak / limit (A), ticks saturated | | 8.4 / 22, 0 % | 8.3 / 22, 0 % | 8.5 / 22, 0 % |

Position-mode error is the drive's own point-to-point planner lagging the streamed target; the servo stays
within 0.9 mrad of that planner. At twice the speed (`--time-scale 0.5`) the task needs 16.3 N m, still
under half the 36.4 N m the drive can deliver, so the torque never saturates; what binds there is the drive's
2 rad/s and 10 rad/s^2 limits (J2 error 27 mrad in velocity mode). Metrics: `docs/sim/*.json`.

## Status

| | |
|---|---|
| Spec | `spec/arm.yaml` v1.1: geometry frozen in M1 ([ADR 0003](docs/adr/0003-elbow-offset-envelope-and-m1-freeze.md)); joint MCU STM32G474 and J2 drive parameters ([ADR 0004](docs/adr/0004-joint-mcu-g474-and-drive-in-the-loop.md)) |
| Kinematics | [docs/kinematics/kinematics.md](docs/kinematics/kinematics.md): DH table, derived joint limits, workspace and manipulability maps |
| Milestones | [STATUS.md](STATUS.md) |

```
pip install -e ".[test]"
pytest -q                                  # everything (~45 s)
python -m helix.kinematics.workspace       # regenerate docs/kinematics/
python -m helix.kinematics.limits          # joint-limit derivation from the collision envelope
python -m helix.kinematics.golden          # regenerate the golden IK fixture (reviewed change)
python -m sim.fil                          # J2 firmware-in-the-loop pick-and-place -> docs/sim/ (needs cmake + a C compiler)
```
