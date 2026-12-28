/// Properties of the still air at one altitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Air {
    /// Pa
    pub pressure: f64,
    /// K
    pub temperature: f64,
    /// kg/m³
    pub density: f64,
    /// m/s
    pub sound_speed: f64,
}

/// International standard atmosphere, valid from sea level to 20 km.
pub fn atmosphere(altitude_m: f64) -> Air {
    const R: f64 = 287.053;
    const G_OVER_R: f64 = super::dynamics::GRAVITY / R;
    const LAPSE: f64 = 0.0065;

    let temperature = LAPSE.mul_add(-altitude_m.min(11_000.0), 288.15);
    let mut pressure = 101_325.0 * (temperature / 288.15).powf(G_OVER_R / LAPSE);

    if altitude_m > 11_000.0 {
        pressure *= (-G_OVER_R * (altitude_m - 11_000.0) / temperature).exp();
    }

    Air {
        pressure,
        temperature,
        density: pressure / (R * temperature),
        sound_speed: (1.4 * R * temperature).sqrt(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_reference_values() {
        for (h, p, a, t) in [
            (0.0, 101_325.0, 340.3, 288.15),
            (11_000.0, 22_632.0, 295.1, 216.65),
        ] {
            let air = atmosphere(h);
            for (got, want) in [
                (air.pressure, p),
                (air.sound_speed, a),
                (air.temperature, t),
            ] {
                assert!((got / want - 1.0_f64).abs() < 0.005, "{got} {want}");
            }
        }
        assert!((atmosphere(0.0).density - 1.225).abs() < 0.001);
    }
}
