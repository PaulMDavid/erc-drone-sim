//! Electrical side of all rotors together: battery -> shared bus -> ESCs -> motors.
//!
//! The bus voltage depends on the total current, which depends on the bus voltage. Without
//! current limiting the loop is linear and solved in closed form:
//! `V = (E + R_b * sum(d_i * e_i) / R_m) / (1 + R_b * sum(d_i^2) / R_m)`
//! with E the open-circuit voltage, d_i the duty, e_i the back-EMF. If an ESC limits its current,
//! the bus voltage is recomputed once from the limited currents.

use crate::motor::Motor;

#[derive(Debug, Clone, Default)]
pub struct PowerState {
    pub bus_voltage_v: f64,
    pub battery_current_a: f64,
    pub motor_currents_a: Vec<f64>,
}

pub fn solve(
    motor: &Motor,
    open_circuit_v: f64,
    battery_resistance_ohm: f64,
    duties: &[f64],
    omegas: &[f64],
) -> PowerState {
    let rb = battery_resistance_ohm;
    let rm = motor.resistance_ohm;
    let (sum_de, sum_dd) =
        duties.iter().zip(omegas).fold((0.0, 0.0), |(de, dd), (&d, &w)| (de + d * motor.back_emf_v(w), dd + d * d));
    let mut bus = (open_circuit_v + rb * sum_de / rm) / (1.0 + rb * sum_dd / rm);

    let currents_at = |bus: f64| -> Vec<f64> {
        duties.iter().zip(omegas).map(|(&d, &w)| motor.limit_current(motor.free_current_a(d * bus, w))).collect()
    };
    let battery_current = |currents: &[f64]| -> f64 { duties.iter().zip(currents).map(|(d, i)| d * i).sum() };

    let mut currents = currents_at(bus);
    let limited = currents
        .iter()
        .zip(duties.iter().zip(omegas))
        .any(|(&i, (&d, &w))| (i - motor.free_current_a(d * bus, w)).abs() > 1e-9);
    if limited {
        bus = open_circuit_v - rb * battery_current(&currents);
        currents = currents_at(bus);
    }
    PowerState { bus_voltage_v: bus, battery_current_a: battery_current(&currents), motor_currents_a: currents }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_form_is_self_consistent() {
        let m = Motor::from_kv_rpm(1800.0, 0.05, 1.0, 1000.0, true);
        let duties = [0.4, 0.5, 0.6, 0.7];
        let omegas = [1500.0, 1600.0, 1700.0, 1800.0];
        let p = solve(&m, 24.0, 0.1, &duties, &omegas);
        let i_batt: f64 = duties.iter().zip(&p.motor_currents_a).map(|(d, i)| d * i).sum();
        assert!((p.bus_voltage_v - (24.0 - 0.1 * i_batt)).abs() < 1e-9);
    }
}
