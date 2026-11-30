//! Whole-vehicle checks against basic mechanics, on a test-fixture quad (not the real drone).

use std::path::Path;

use drone_physics::frames::Vec3;
use drone_physics::{Inputs, Vehicle, VehicleModel};

fn fixture() -> VehicleModel {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/test_quad.toml");
    drone_physics::build(&drone_params::load_vehicle(&path).unwrap()).unwrap()
}

fn airborne(model: VehicleModel, altitude_m: f64, rotor_speed: f64) -> Vehicle {
    let mut v = Vehicle::new(model, 0.0);
    v.state.position_ned_m.z = -altitude_m;
    v.state.rotor_speeds_radps.fill(rotor_speed);
    v.on_ground = false;
    v
}

/// Rotor speed and duty at which the fixture hovers far from the ground.
fn hover_trim(model: &VehicleModel) -> (f64, f64) {
    let weight = model.mass.mass_kg * model.atmosphere.gravity_mps2;
    let rotors = model.rotors.len() as f64;
    let thrust =
        |w: f64| model.propeller.loads(w, Vec3::zeros(), model.atmosphere.air_density_kgpm3, |_, _| 1.0).thrust_n;
    let omega = bisect(|w| rotors * thrust(w) - weight, 10.0, 10_000.0);

    let v = airborne(model.clone(), 50.0, omega);
    let duty = bisect(
        |d| {
            let duties = vec![d; model.rotors.len()];
            model.evaluate(&v.state, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() }).0.rotor_speeds[0]
        },
        0.0,
        1.0,
    );
    (omega, duty)
}

fn bisect(f: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    assert!(f(lo) < 0.0 && f(hi) > 0.0, "root not bracketed");
    for _ in 0..100 {
        let mid = f64::midpoint(lo, hi);
        if f(mid) < 0.0 { lo = mid } else { hi = mid }
    }
    f64::midpoint(lo, hi)
}

#[test]
fn hover_trim_is_an_equilibrium() {
    let model = fixture();
    let (omega, duty) = hover_trim(&model);
    let v = airborne(model.clone(), 50.0, omega);
    let duties = vec![duty; 4];
    let (d, eval) = model.evaluate(&v.state, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });

    // Trim ignores ground effect, which is still ~1e-7 of thrust at 50 m.
    assert!(d.velocity.norm() < 1e-5, "accel {:?}", d.velocity);
    assert!(d.angular_velocity.norm() < 1e-6, "ang accel {:?}", d.angular_velocity);
    assert!(d.rotor_speeds.iter().all(|a| a.abs() < 1e-3));
    assert!(duty > 0.0 && duty < 1.0);
    assert!(eval.power.bus_voltage_v < model.battery.open_circuit_voltage(0.0), "no voltage sag under load");
}

#[test]
fn hover_holds_altitude_for_two_seconds() {
    let model = fixture();
    let (omega, duty) = hover_trim(&model);
    let mut v = airborne(model, 50.0, omega);
    let duties = vec![duty; 4];
    for _ in 0..2000 {
        v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });
    }
    // Only the battery discharging (lower voltage -> less thrust) moves it.
    assert!((v.state.position_ned_m.z + 50.0).abs() < 0.05, "z {}", v.state.position_ned_m.z);
    assert!(v.state.angular_velocity_body_radps.norm() < 1e-6);
}

#[test]
fn free_fall_reads_zero_specific_force() {
    let mut v = airborne(fixture(), 100.0, 0.0);
    let duties = [0.0; 4];
    v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });
    assert!(v.specific_force_body().norm() < 1e-6);
    let g = v.model.atmosphere.gravity_mps2;
    assert!((v.state.velocity_ned_mps.z - g * 0.001).abs() < 1e-9);
}

#[test]
fn resting_on_ground_reads_minus_g() {
    let mut v = Vehicle::new(fixture(), 0.3);
    let duties = [0.0; 4];
    for _ in 0..100 {
        v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });
    }
    assert!(v.on_ground);
    let f = v.specific_force_body();
    assert!((f.z + v.model.atmosphere.gravity_mps2).abs() < 1e-9 && f.x.abs() < 1e-9);
}

#[test]
fn tumbling_conserves_angular_momentum() {
    let mut model = fixture();
    model.body_drag.drag_area_m2 = Vec3::zeros();
    let mut v = airborne(model, 1000.0, 0.0);
    v.state.angular_velocity_body_radps = Vec3::new(3.0, -1.0, 2.0);
    let inertia = v.model.mass.inertia_kgm2;
    let momentum_world = |v: &Vehicle| v.state.attitude * (inertia * v.state.angular_velocity_body_radps);
    let before = momentum_world(&v);
    let duties = [0.0; 4];
    for _ in 0..2000 {
        v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });
    }
    assert!((momentum_world(&v) - before).norm() / before.norm() < 1e-6);
}

#[test]
fn speeding_up_cw_rotors_yaws_the_body_counter_clockwise() {
    let model = fixture();
    let (omega, duty) = hover_trim(&model);
    let mut v = airborne(model, 50.0, omega);
    // Outputs 3 and 4 (indices 2, 3) are CW.
    let duties = [duty, duty, duty + 0.05, duty + 0.05];
    for _ in 0..200 {
        v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::zeros() });
    }
    assert!(v.state.angular_velocity_body_radps.z < 0.0);
}

#[test]
fn headwind_pushes_the_drone_downwind() {
    let model = fixture();
    let (omega, duty) = hover_trim(&model);
    let mut v = airborne(model, 50.0, omega);
    let duties = vec![duty; 4];
    for _ in 0..500 {
        v.step(0.001, &Inputs { duties: &duties, wind_ned_mps: Vec3::new(0.0, 5.0, 0.0) });
    }
    assert!(v.state.velocity_ned_mps.y > 0.0);
}
