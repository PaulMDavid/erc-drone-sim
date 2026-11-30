//! Build a [`VehicleModel`] from the vehicle TOML. Fails if any physical value is still a TODO.

use drone_params::{Entry, MissingParams, Resolver, VehicleConfig};

use crate::atmosphere::Atmosphere;
use crate::battery::Battery;
use crate::body_drag::BodyDrag;
use crate::frames::Vec3;
use crate::ground_effect::GroundEffect;
use crate::mass::MassProperties;
use crate::motor::Motor;
use crate::rotor::{PropellerAero, PropellerGeometry};
use crate::vehicle::{RotorMount, VehicleModel};

#[derive(Debug, thiserror::Error)]
pub enum BuildError {
    #[error(transparent)]
    Missing(#[from] MissingParams),
    #[error("invalid vehicle parameter: {0}")]
    Invalid(String),
}

/// Every parameter with its value and source, or its TODO.
pub fn parameter_report(cfg: &VehicleConfig) -> Vec<Entry> {
    let mut r = Resolver::new();
    read(cfg, &mut r);
    r.entries().to_vec()
}

pub fn build(cfg: &VehicleConfig) -> Result<VehicleModel, BuildError> {
    let mut r = Resolver::new();
    let raw = read(cfg, &mut r);
    r.finish()?;
    raw.into_model()
}

/// Plain values, read before any derived quantity is computed.
struct Raw {
    gravity: f64,
    rho: f64,
    mass: f64,
    cog_from_datum: Vec3,
    inertia_diag: Vec3,
    inertia_products: Vec3,
    drag_area: Vec3,
    datum_height_on_ground: f64,
    prop: PropellerGeometry,
    lift_slope: f64,
    cd0: f64,
    spinning_inertia: f64,
    motor: Motor,
    battery: Battery,
    ground_effect: GroundEffect,
    rotors: Vec<(String, usize, Vec3, f64)>,
}

fn read(cfg: &VehicleConfig, r: &mut Resolver) -> Raw {
    let v3 = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let (env, af, pr, mo, ba) = (&cfg.environment, &cfg.airframe, &cfg.propeller, &cfg.motor, &cfg.battery);
    Raw {
        gravity: r.get("environment.gravity_mps2", &env.gravity_mps2),
        rho: r.get("environment.air_density_kgpm3", &env.air_density_kgpm3),
        mass: r.get("airframe.mass_kg", &af.mass_kg),
        cog_from_datum: v3(r.get("airframe.cog_from_datum_m", &af.cog_from_datum_m)),
        inertia_diag: v3(r.get("airframe.inertia_diag_kgm2", &af.inertia_diag_kgm2)),
        inertia_products: v3(r.get("airframe.inertia_products_kgm2", &af.inertia_products_kgm2)),
        drag_area: v3(r.get("airframe.drag_area_m2", &af.drag_area_m2)),
        datum_height_on_ground: r.get("airframe.datum_height_on_ground_m", &af.datum_height_on_ground_m),
        prop: PropellerGeometry {
            diameter_m: r.get("propeller.diameter_m", &pr.diameter_m),
            pitch_m: r.get("propeller.pitch_m", &pr.pitch_m),
            blade_count: r.get("propeller.blade_count", &pr.blade_count),
            chord_m: r.get("propeller.chord_m", &pr.chord_m),
        },
        lift_slope: r.get("propeller.lift_slope_per_rad", &pr.lift_slope_per_rad),
        cd0: r.get("propeller.profile_drag_coeff", &pr.profile_drag_coeff),
        spinning_inertia: r.get("propeller.spinning_inertia_kgm2", &pr.spinning_inertia_kgm2),
        motor: Motor::from_kv_rpm(
            r.get("motor.kv_rpm_per_volt", &mo.kv_rpm_per_volt),
            r.get("motor.resistance_ohm", &mo.resistance_ohm),
            r.get("motor.no_load_current_a", &mo.no_load_current_a),
            r.get("motor.current_limit_a", &mo.current_limit_a),
            r.get("motor.active_braking", &mo.active_braking),
        ),
        battery: Battery {
            cells_in_series: r.get("battery.cells_in_series", &ba.cells_in_series),
            capacity_ah: r.get("battery.capacity_ah", &ba.capacity_ah),
            cell_resistance_ohm: r.get("battery.cell_resistance_ohm", &ba.cell_resistance_ohm),
            wiring_resistance_ohm: r.get("battery.wiring_resistance_ohm", &ba.wiring_resistance_ohm),
            cell_ocv_curve: r
                .get("battery.cell_ocv_curve", &ba.cell_ocv_curve)
                .into_iter()
                .map(|[s, v]| (s, v))
                .collect(),
        },
        ground_effect: GroundEffect { model: r.get("ground_effect.model", &cfg.ground_effect.model) },
        rotors: cfg
            .rotors
            .iter()
            .map(|rc| {
                let pos = v3(r.get(format!("rotors.{}.position_from_datum_m", rc.label), &rc.position_from_datum_m));
                let spin = r.get(format!("rotors.{}.spin", rc.label), &rc.spin);
                (rc.label.clone(), rc.ardupilot_output, pos, spin.sign())
            })
            .collect(),
    }
}

impl Raw {
    fn into_model(self) -> Result<VehicleModel, BuildError> {
        let invalid = |msg: &str| Err(BuildError::Invalid(msg.to_owned()));
        let positive = [
            ("gravity", self.gravity),
            ("air density", self.rho),
            ("mass", self.mass),
            ("propeller diameter", self.prop.diameter_m),
            ("propeller chord", self.prop.chord_m),
            ("spinning inertia", self.spinning_inertia),
            ("motor resistance", self.motor.resistance_ohm),
            ("motor Kv", self.motor.kv_radps_per_v),
            ("current limit", self.motor.current_limit_a),
            ("battery capacity", self.battery.capacity_ah),
        ];
        if let Some((name, _)) = positive.iter().find(|(_, v)| *v <= 0.0) {
            return invalid(&format!("{name} must be > 0"));
        }
        let curve = &self.battery.cell_ocv_curve;
        if curve.len() < 2 || curve.windows(2).any(|w| w[1].0 <= w[0].0) {
            return invalid("battery.cell_ocv_curve needs >= 2 points with ascending state of charge");
        }
        let mut outputs: Vec<usize> = self.rotors.iter().map(|r| r.1).collect();
        outputs.sort_unstable();
        if outputs.is_empty() || outputs.windows(2).any(|w| w[0] == w[1]) || outputs[0] == 0 {
            return invalid("rotors need unique, 1-based ardupilot_output numbers");
        }
        let Some(mass) = MassProperties::new(self.mass, self.inertia_diag, self.inertia_products) else {
            return invalid("inertia tensor is singular");
        };

        Ok(VehicleModel {
            atmosphere: Atmosphere { air_density_kgpm3: self.rho, gravity_mps2: self.gravity },
            mass,
            body_drag: BodyDrag { drag_area_m2: self.drag_area },
            propeller: PropellerAero::from_geometry(self.prop, self.lift_slope, self.cd0),
            spinning_inertia_kgm2: self.spinning_inertia,
            motor: self.motor,
            battery: self.battery,
            ground_effect: self.ground_effect,
            rotors: self
                .rotors
                .into_iter()
                .map(|(label, ardupilot_output, pos, spin_sign)| RotorMount {
                    label,
                    ardupilot_output,
                    position_body_m: pos - self.cog_from_datum,
                    spin_sign,
                })
                .collect(),
            cog_height_on_ground_m: self.datum_height_on_ground - self.cog_from_datum.z,
        })
    }
}
