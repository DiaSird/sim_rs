//! Structural materials with their mechanical and thermal properties.

use crate::aircraft::Dim;
use serde::Deserialize;
use std::sync::LazyLock;

/// Isotropic (or in-plane averaged) properties at room temperature.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub id: String,
    pub name: String,
    /// kg/m³
    pub density: Dim,
    /// GPa
    pub youngs_modulus: Dim,
    pub poisson_ratio: Dim,
    /// MPa. Yield for metals, laminate failure for composites.
    pub strength: Dim,
    /// W/(m·K)
    pub thermal_conductivity: Dim,
    /// J/(kg·K)
    pub specific_heat: Dim,
    /// 1e-6/K
    pub thermal_expansion: Dim,
}

#[derive(Deserialize)]
struct Table {
    material: Vec<Material>,
}

static MATERIALS: LazyLock<Vec<Material>> = LazyLock::new(|| {
    toml::from_str::<Table>(include_str!("../materials.toml"))
        .map_or_else(|_| Vec::new(), |t| t.material)
});

pub fn materials() -> &'static [Material] {
    &MATERIALS
}

pub fn material(id: &str) -> Option<&'static Material> {
    MATERIALS.iter().find(|m| m.id == id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn database_is_readable_and_plausible() {
        assert_eq!(materials().len(), 3);
        for m in materials() {
            assert!((1000.0..9000.0).contains(&m.density.value), "{}", m.id);
            assert!((10.0..300.0).contains(&m.youngs_modulus.value), "{}", m.id);
            assert!((0.0..0.5).contains(&m.poisson_ratio.value), "{}", m.id);
            assert!(m.thermal_conductivity.value > 0.0 && m.specific_heat.value > 0.0);
        }
    }
}
