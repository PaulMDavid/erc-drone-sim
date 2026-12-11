#!/usr/bin/env bash
# Copy the CAD export (FreeCAD build_assembly.py -> cad/out/meshes) into assets/cad/meshes.
#   CAD_OUT  mesh export directory (default: ../cad/out/meshes)
set -euo pipefail
cd "$(dirname "$0")/.."
CAD_OUT=${CAD_OUT:-../cad/out/meshes}
[[ -d $CAD_OUT ]] || { echo "no CAD export at $CAD_OUT" >&2; exit 1; }
rsync -a --delete --delete-excluded --include '*.stl' --exclude '*' \
    "$CAD_OUT/" assets/cad/meshes/
echo "synced $(ls assets/cad/meshes/*.stl | wc -l) meshes from $CAD_OUT"
