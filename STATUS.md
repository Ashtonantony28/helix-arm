# Status

| Milestone | State | Verify |
|---|---|---|
| M0 Repo skeleton | merged (#1) | `pytest -q` |
| M1 Kinematics + spec freeze | merged (#2): PoE/DH, closed-form IK (8 branches, exact on 20k poses) + LM fallback, collision envelope, derived limits, workspace maps, spec 1.0 (ADR 0003) | `pytest -q tests/kinematics` |
| M2 Dynamics + actuator sizing | next | `pytest -q tests/dynamics` |
| M6 (early part) J2 firmware in the loop | Helix Drive `drivectl` on J2 in MuJoCo at 20 kHz, pick-and-place vs ideal actuator, spec 1.1 (STM32G474, drive parameters), ADR 0004. Interim mass model until M2 | `pytest -q tests/sim` + `python -m sim.fil --scenario pick_place --joint J2` |
