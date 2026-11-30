//! Battery pack: open-circuit voltage from a per-cell curve, plus a series resistance.
//!
//! Static (R0) model. Relaxation dynamics (RC pairs) and temperature are not modelled yet.

#[derive(Debug, Clone)]
pub struct Battery {
    pub cells_in_series: u32,
    pub capacity_ah: f64,
    pub cell_resistance_ohm: f64,
    pub wiring_resistance_ohm: f64,
    /// `(state_of_charge, cell_volts)`, state of charge ascending in 0..=1.
    pub cell_ocv_curve: Vec<(f64, f64)>,
}

impl Battery {
    pub fn state_of_charge(&self, charge_used_ah: f64) -> f64 {
        (1.0 - charge_used_ah / self.capacity_ah).clamp(0.0, 1.0)
    }

    pub fn open_circuit_voltage(&self, charge_used_ah: f64) -> f64 {
        f64::from(self.cells_in_series) * interpolate(&self.cell_ocv_curve, self.state_of_charge(charge_used_ah))
    }

    pub fn internal_resistance_ohm(&self) -> f64 {
        f64::from(self.cells_in_series) * self.cell_resistance_ohm + self.wiring_resistance_ohm
    }
}

/// Piecewise-linear interpolation, held constant outside the table.
fn interpolate(table: &[(f64, f64)], x: f64) -> f64 {
    let (first, last) = (table[0], table[table.len() - 1]);
    if x <= first.0 {
        return first.1;
    }
    if x >= last.0 {
        return last.1;
    }
    let i = table.partition_point(|&(xi, _)| xi <= x);
    let ((x0, y0), (x1, y1)) = (table[i - 1], table[i]);
    y0 + (y1 - y0) * (x - x0) / (x1 - x0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolates_and_clamps() {
        let t = [(0.0, 3.0), (0.5, 3.6), (1.0, 4.2)];
        assert!((interpolate(&t, 0.25) - 3.3).abs() < 1e-12);
        assert!((interpolate(&t, -1.0) - 3.0).abs() < 1e-12);
        assert!((interpolate(&t, 2.0) - 4.2).abs() < 1e-12);
    }
}
