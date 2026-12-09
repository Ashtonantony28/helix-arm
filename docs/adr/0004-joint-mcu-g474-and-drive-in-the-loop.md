# 0004. STM32G474 joint MCU, and the Helix Drive firmware in the arm simulation

- **Status:** Accepted
- **Date:** 2026-12-09

## Context

The plan put an STM32G431 on every joint-driver board. Building the J2 drive
([helix-drive](https://github.com/Ashtonantony28/helix-drive), its ADR 0005) showed that the signed drive
image (51.6 KB) plus MCUboot (31.2 KB) cannot fit two swap slots in the G431's 128 KB. The STM32G474 is
pin-compatible (LQFP64), has the same 170 MHz Cortex-M4F core and the same timers and ADCs, and has 512 KB.

Helix Drive also gives the arm its first real joint controller: a portable C11 library (`drivectl`) with
current, velocity and position loops, limits, a start-up sequence (ADC calibration, rotor alignment,
dual-encoder homing) and a fault manager. Plan M6/M9 call for firmware in the loop in the MuJoCo twin.
The options were (a) the Zephyr image in QEMU, lock-stepped over its HIL UART link; (b) the same library
built for the host and called once per current-loop tick; (c) re-implementing the controller in Python.
(a) is what Helix Drive's own HIL does, but it costs a QEMU process per joint and seconds of wall time per
simulated second, too slow for a CI test on the full arm. (c) would not be the firmware.

## Decision

- `spec/arm.yaml` records `joint_driver.mcu: STM32G474RE` (spec 1.1).
- We vendor Helix Drive's `firmware/lib/drivectl` and `spec/drive.yaml` unchanged into
  `third_party/helix-drive/` at a pinned commit (`HELIX_DRIVE_COMMIT`), refreshed only with
  `scripts/sync_helix_drive.sh`. Helix Drive stays the source of truth for drive values; `spec/arm.yaml`
  mirrors them in `drives:` and `tests/sim/test_drive_vendor.py` fails if the two disagree.
- `sim.fil` builds the vendored library for the host (option b, through its `sil_api.c`) and runs it on J2
  at the drive's 20 kHz current-loop rate. MuJoCo steps the whole arm at the same 50 us. The drive's plant
  is cut at the rotor: the motor's electrical and thermal model and the sensor front end are Helix Drive's
  equations, the rigid reducer ties the rotor to the joint (theta_motor = N q), the rotor inertia is the
  joint's armature, and N times the electromagnetic torque, minus the reducer friction, is the joint torque.
- Until M2 sizing exists, link masses come from an interim, clearly labelled `mass_estimate` section
  (point masses, isotropic inertia). M2 replaces it.
- The host talks to the drive only through `dc_cmd_t` at 1 kHz, the message a CAN-FD hub would send.

## Consequences

- The arm sim runs the same C the Zephyr image runs, fast enough for CI (about 1 s of wall time per
  simulated second per run). The RTOS itself (threads, watchdogs, UART link, timing) is not in this loop;
  Helix Drive's QEMU HIL covers that, and M9 can swap a QEMU-backed joint in behind the same interface.
- First finding: in position mode the drive feeds streamed targets through its own point-to-point
  planner (v/a-limited braking curve), which lags a moving target by up to v^2 / 2a. On the pick-and-place
  task that is 53 mrad on J2 (15.6 mm at the TCP) while the servo itself stays within 0.9 mrad of its
  planner. Velocity mode with the position loop on the host tracks within 0.1 mrad. A streaming
  position mode (target plus velocity feed-forward, no planner) in Helix Drive is follow-on work there.
- The spec now has two sources of drive numbers; the vendor test keeps them equal.
