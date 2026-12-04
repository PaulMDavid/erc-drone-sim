# Measurements for the simulator

Every `todo` in `config/mavex_v2.toml` points to a section here. When you fill a value, write the source:
what was measured, how, and when. Example:
`mass_kg = { value = 0.987, source = "kitchen scale, RTF with 6S pack, 2026-12-03" }`.

Fly configuration means: everything mounted as flown, battery included, props on.

## 1. Mass
Scale with 1 g resolution or better, drone in fly configuration. Also weigh the battery alone: the battery
section uses it, and you can then simulate other packs.

## 2. Centre of gravity and datum height
The datum is the centre of the four motor axes, in the propeller plane.
- **x and y:** balance the drone on a thin edge (ruler edge, dowel) across the roll axis, then across the
  pitch axis. Mark each balance line and measure its offset from the datum.
- **z:** hang the drone from a string at one corner, then from a second corner; photograph each with a
  plumb line. The lines cross at the CoG. Read its height relative to the prop plane.
  FRD axes: x forward, y right, z down, so a CoG below the prop plane has z > 0.
- **datum_height_on_ground_m:** drone standing on its feet on a table; height of the prop plane above the
  table.

## 3. Inertia (bifilar pendulum)
Hang the drone level from two parallel strings of length L, spaced d apart and symmetric about the CoG.
Twist it slightly about the vertical axis, release, and time 20 periods.
`I = m g d^2 T^2 / (16 pi^2 L)`, with T the period of one oscillation.
- Hang it flat for Izz, on its side for Ixx (roll), nose-up for Iyy (pitch).
- Use L of about 1 m and d of about 0.2 m. Repeat 3 times, then take the mean.
- **Products of inertia:** compute them from the CAD once part masses are weighed. If they are below 5 % of
  the diagonal, enter `[0, 0, 0]` with that as the source.

## 4. Motor and ESC
- **resistance_ohm:** milliohm meter or 4-wire measurement across two of the three motor leads,
  disconnected from the ESC. Average all three pairs.
- **no_load_current_a:** prop off, bench supply at 22.2 V, about 50 % throttle; read the current. Note the
  RPM too, which checks Kv.
- **current_limit_a, active_braking:** read the ESC configuration (BLHeli_32 / AM32 / Bluejay configurator:
  "current limit", "damped light" or "braking"). Also note the ESC brand and model.

## 5. Propeller geometry
- **pitch_m:** printed on the prop hub, or the brand's product page. "5153" usually means 5.1 in diameter
  and 5.3 in pitch. Confirm with the actual label.
- **chord_m:** caliper, blade width at 75 % radius (48 mm from the hub centre for a 128 mm prop).
  Measure 3 blades, take the mean.

## 6. Thrust stand (one motor + prop + ESC)
Sweep throttle 0 to 100 % in 10 % steps, about 3 s each, at a known supply voltage. Log thrust, torque,
RPM, voltage and current.
- Static thrust and torque against RPM give `lift_slope_per_rad` and `profile_drag_coeff`
  (fit tool planned: `dronesim fit-stand`).
- A throttle step, for example 30 % to 70 %, gives the motor time constant and `spinning_inertia_kgm2`.
- Current against torque checks Kv and I0 from section 4.

Options: a Tyto Robotics 1585 (ask the uni's aero chairs) or DIY with two HX711 load cells, an ESP32,
an optical RPM sensor and a current sensor (about 40 €).

## 7. Spinning inertia
Best: fit from the throttle step on the stand (section 6). Fallback: the prop mesh in
`../cad/downloads/prop_948910_CCW.stl`, scaled to the weighed prop mass, plus the motor bell treated as a
thin cylinder shell (weigh a spare bell if possible). Mark it as computed, not measured.

## 8. Body drag area (Cd*A per axis)
- From flight logs, the cheapest way: fly steady forward legs at 2, 4, 6 and 8 m/s in calm air. Read pitch
  angle and throttle; the drag follows from the force balance. Repeat sideways.
- Or OpenFOAM on the CAD STEP (own compute, not kronos: taojue property), props removed, at 5-10 m/s per axis.

## 9. Battery and air
- **Cells:** identify the exact "Tesla" cell (open the wrap or ask the team), e.g. 18650 vs 21700 and the
  manufacturer code. From its datasheet take the capacity, DC internal resistance, and the open-circuit
  voltage curve (a low-C discharge curve, sampled at about 10 points as `[[soc, volts], ...]`).
- **Pack resistance:** apply a known load step (for example 5 A to 20 A) and log the voltage;
  `R = dV / dI`. This number covers cells and wiring together; write it as cell resistance x 6 and set
  wiring to 0 with that note.
- **Air density** at the field: `rho = p / (287.05 * T)`, with p in Pa and T in K.

## 10. Ground-effect validation
Hover at 0.1, 0.2, 0.3, 0.5 and 1.0 m (read off the TF-Luna) in calm air and log the throttle. Thrust
needed is constant, so the throttle ratio shows the ground-effect gain. Compare with the
Cheeseman-Bennett curve in the sim.

## 11. Motor spin directions and output mapping
Read `FRAME_CLASS` and `FRAME_TYPE` on the Cube (Mission Planner: Config, Full Parameter List). Check the
CW/CCW sticker on each arm, and in the motor test (Setup, Optional Hardware, Motor Test) check which
motor spins for outputs 1-4. ArduPilot Quad-X default: 1 front-right CCW, 2 rear-left CCW,
3 front-left CW, 4 rear-right CW.

## 12. ArduPilot parameters
Export the full parameter list from the real Cube (Mission Planner: Config, Full Parameter List,
Save to file). SITL loads it, so the simulated controller uses the same tuning as the drone.
