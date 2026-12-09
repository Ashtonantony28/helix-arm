#!/usr/bin/env bash
# Refresh the vendored Helix Drive library from a helix-drive clone (ADR 0004). Usage: sync_helix_drive.sh <clone>
set -euo pipefail
src=${1:?usage: sync_helix_drive.sh <path-to-helix-drive-clone>}
dst=$(cd "$(dirname "$0")/.." && pwd)/third_party/helix-drive
rm -rf "$dst/drivectl"
cp -r "$src/firmware/lib/drivectl" "$dst/drivectl"
cp "$src/spec/drive.yaml" "$dst/drive.yaml"
git -C "$src" rev-parse HEAD > "$dst/HELIX_DRIVE_COMMIT"
echo "vendored helix-drive $(cat "$dst/HELIX_DRIVE_COMMIT")"
