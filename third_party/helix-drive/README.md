# Vendored Helix Drive (read-only copy)

The J2 servo-drive control library from [Ashtonantony28/helix-drive](https://github.com/Ashtonantony28/helix-drive)
at the commit in `HELIX_DRIVE_COMMIT`, copied unchanged:

| Here | Upstream |
|---|---|
| `drivectl/` | `firmware/lib/drivectl/` (the C11 library the Zephyr app runs, plus its host SIL API) |
| `drive.yaml` | `spec/drive.yaml` (motor, reducer, rates, limits; the plant model reads it) |

Do not edit these files here. Change Helix Drive upstream, then run `scripts/sync_helix_drive.sh <path-to-clone>`;
`tests/sim/test_drive_vendor.py` checks that `spec/arm.yaml` still agrees with the vendored drive spec.
Firmware-in-the-loop design: docs/adr/0004.
