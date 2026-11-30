//! Ground effect: extra thrust at constant power when the rotor is close to the ground.

use drone_params::GroundEffectModel;

/// Below this height/radius the image-vortex models diverge; the factor is held constant there.
const MIN_HEIGHT_OVER_RADIUS: f64 = 0.5;

#[derive(Debug, Clone, Copy)]
pub struct GroundEffect {
    pub model: GroundEffectModel,
}

impl GroundEffect {
    /// Thrust ratio in / out of ground effect at the same power.
    ///
    /// Cheeseman & Bennett (1955), ARC R&M 3021, image-source method with forward-speed correction:
    /// `T_IGE / T_OGE = 1 / (1 - (R/(4z))^2 / (1 + (mu/lambda_i)^2))`.
    pub fn thrust_factor(&self, radius_m: f64, height_m: f64, mu: f64, lambda_induced: f64) -> f64 {
        match self.model {
            GroundEffectModel::None => 1.0,
            GroundEffectModel::CheesemanBennett => {
                let z = height_m.max(MIN_HEIGHT_OVER_RADIUS * radius_m);
                let r4z = radius_m / (4.0 * z);
                let speed_ratio = if lambda_induced > 1e-9 { mu / lambda_induced } else { 0.0 };
                1.0 / (1.0 - r4z * r4z / (1.0 + speed_ratio * speed_ratio))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CB: GroundEffect = GroundEffect { model: GroundEffectModel::CheesemanBennett };

    #[test]
    fn far_from_ground_no_effect() {
        assert!((CB.thrust_factor(0.064, 10.0, 0.0, 0.05) - 1.0).abs() < 1e-4);
    }

    #[test]
    fn one_radius_above_ground() {
        // z = R: 1 / (1 - 1/16) = 16/15.
        assert!((CB.thrust_factor(0.064, 0.064, 0.0, 0.05) - 16.0 / 15.0).abs() < 1e-12);
    }

    #[test]
    fn forward_speed_weakens_ground_effect() {
        let hover = CB.thrust_factor(0.064, 0.064, 0.0, 0.05);
        let moving = CB.thrust_factor(0.064, 0.064, 0.1, 0.05);
        assert!(moving < hover && moving > 1.0);
    }
}
