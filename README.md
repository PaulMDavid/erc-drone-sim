# MAVEX V2 drone simulator

Physics-based simulator for the ERC drone. The real flight code (ArduPilot ArduCopter, as on the
Cube Black) runs in software-in-the-loop (SITL) and talks to this Rust physics engine over
ArduPilot's JSON interface. The controller is not re-implemented. SITL runs the same firmware,
with the drone's own parameter file.

```
 ArduPilot SITL (ArduCopter)  --servo PWM (UDP 9002)-->  dronesim  --sensor JSON-->  SITL
        ^  Mission Planner / MAVProxy                      physics + wind
```

## Rule: no guessed physics

Every physical value in `config/mavex_v2.toml` carries its source. Unknown values are written as
`{ todo = "how to get it" }`, and `dronesim sitl` refuses to run while any TODO is open.
`dronesim check` lists everything. How to measure each value: [MEASUREMENTS.md](MEASUREMENTS.md).

Status (2026-11-30): 11 known, 23 TODO.

## Layout

| crate | role |
|---|---|
| `crates/params` | TOML schema. `Param<T>` = value + source, or TODO. `Resolver` reports all TODOs at once. |
| `crates/physics` | rigid body + rotors, RK4 integration, rotor aerodynamics, motor/ESC, battery, ground effect, body drag, ground contact |
| `crates/wind` | log-law mean wind, Dryden turbulence (MIL-F-8785C), 1-cos gusts |
| `crates/ardupilot-json` | SITL JSON protocol: servo packet parser, sensor line, UDP link |
| `crates/sim` | `dronesim` binary: `check`, `sitl`; optional `viewer` feature (rerun.io 3D view, CAD meshes) |

Config: `config/mavex_v2.toml` (vehicle), `config/scenarios/*.toml` (wind and run settings).
CAD meshes for the 3D view: `assets/cad/meshes` (see [assets/cad/README.md](assets/cad/README.md); refresh with
`scripts/sync_cad_meshes.sh`). Drone's own ArduPilot parameters: `config/ardupilot/mavex_v2_cube_2026-12-08.parm`
(pulled from the Cube Black, ArduCopter 4.5.5).

## Physics models

| Part | Model | Reference |
|---|---|---|
| Rigid body | Newton-Euler for body + spinning rotors (gyroscopic terms, yaw reaction), quaternion attitude, RK4 at 1 kHz or faster | |
| Rotor | Blade-element theory + Glauert momentum theory, uniform inflow. Thrust and torque vary with climb, descent and edgewise flow; H-force from blade profile drag. Twist from geometric pitch. | Leishman, *Principles of Helicopter Aerodynamics*, ch. 2-3, 5 |
| Ground effect | Image-rotor model with forward-speed correction | Cheeseman & Bennett 1955, ARC R&M 3021 |
| Motor + ESC | `V = IR + w/Kv`, `Q = Kt(I - I0)`, ESC duty, current limit, optional active braking | |
| Battery | Open-circuit voltage curve vs. state of charge, plus internal resistance. Bus voltage solved jointly for all motors (sag). | |
| Body drag | Quadratic, Cd*A per body axis | |
| Wind | Log-law mean profile, Dryden low-altitude turbulence, discrete 1-cos gusts | MIL-F-8785C |
| Ground | Kinematic contact on flat ground: stands level, lifts off when thrust > weight | |

Known limits (planned work, see Roadmap):
- No vortex-ring state model. Momentum theory is invalid in steep descent at about 0.5-2x the
  hover induced velocity.
- No rotor-rotor or rotor-frame interference; the guard rings and duct effects are not modelled.
- Wind is sampled at the centre of gravity only.
- Ground contact is kinematic: no feet springs, no tip-over.
- ESC switching losses and motor inductance are neglected.

## Usage

```bash
cargo test --release                  # 31 tests: protocol, aero, wind statistics, whole-vehicle mechanics
cargo run --release -- check          # parameter report (exit 1 while TODOs are open)
cargo run --release -- sitl --scenario config/scenarios/breezy.toml
```

ArduPilot SITL (not installed on this laptop yet, and not yet run against `dronesim`):

```bash
git clone --recursive https://github.com/ArduPilot/ardupilot && cd ardupilot
Tools/environment_install/install-prereqs-arch.sh -y     # or build in docker
./waf configure --board sitl && ./waf copter
Tools/autotest/sim_vehicle.py -v ArduCopter -f quad --model JSON:127.0.0.1 --console --map \
    --add-param-file=<drone params exported from Mission Planner>
```

Demo with a live 3D view: ArduPilot flies the **test-fixture quad** (not the MAVEX) through a square,
drawn with the MAVEX CAD meshes from `assets/cad/meshes`. Needs the rerun viewer 0.43.2 (`pip install rerun-sdk==0.43.2`) and pymavlink:

```bash
ARDUPILOT_DIR=~/ardupilot PYTHON=<python with pymavlink> ./scripts/fly_demo.sh
```

Controller settings for the demo: `config/ardupilot/demo_5inch.parm`, taken unchanged from ArduPilot's
Holybro QAV250 frame file.

`dronesim` must run first, or at the same time. SITL sends 400 Hz frames by default (`SIM_RATE_HZ`);
each frame is split into physics steps no longer than `run.max_step_s` (1 ms).

## Roadmap
1. Fill the TODOs (MEASUREMENTS.md). Add `dronesim fit-stand` to turn thrust-stand CSVs into
   `lift_slope_per_rad` / `profile_drag_coeff` / `spinning_inertia_kgm2`.
2. First SITL flight with the drone's real parameter file; compare hover throttle with the real drone.
3. Sensors crate: TF-Luna (`rng_1`), GPS, simulated Pi camera for the autonomy stack.
4. Find out why the demo draws 25-46 A while steady hover needs about 3.5 A (suspect: the attitude loop
   oscillating fast against the fixture's motor dynamics).
5. **CFD (next step after the measurements):** OpenFOAM on the measured CAD. First the body drag per axis (props
   removed) to fill `drag_area_m2`; then rotors as actuator discs to calibrate ground effect, guard-ring and
   rotor-rotor interference. Results feed the fast model as coefficients; CFD itself is far too slow to fly with.
6. Vortex-ring state model, feet contact.
7. Validation against flight logs: hover throttle, step responses, wind drift.
