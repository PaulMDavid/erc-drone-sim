# CAD meshes (display only)

STL meshes of the MAVEX V2, drawn by the `viewer` feature (`dronesim sitl --viewer --cad-meshes assets/cad/meshes`).
The physics never reads them.

- Source: FreeCAD model `build_assembly.py` (outside this repo), export of 2026-11-30.
  Refresh with `scripts/sync_cad_meshes.sh` (`CAD_OUT=<path>/cad/out/meshes`).
- Frame: mm, x forward, y left, z up; x/y origin centred between the motors, z = 0 at the underside of the bottom plate. Prop plane at z = 9.2 mm
  (`--cad-prop-plane-mm 9.2`).
- Propeller meshes are named `P<rotor>_<CW|CCW>.stl`; the viewer spins them at the simulated rotor speed.
- The frame is modelled from photos and the team's measurements (15 of 51 measured); battery size and part
  masses are assumptions. Treat the geometry as approximate.

## Licences
- Propellers `P*_CW.stl`, `P*_CCW.stl`: derived from Printables model #948910 (5.1x5 tri-blade), CC BY 4.0,
  scaled to 128 mm and mirrored for CW.
- `CubeFMUBoard_official.stl`: converted from CubePilot's published Cube STEP model; CubePilot's terms apply.
- All other meshes: own modelling, MIT like the rest of the repo.
