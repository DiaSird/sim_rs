//! Turbofan cycle: pressure, temperature, velocity and stress from the fan to the nozzles.
//!
//! One-dimensional gas-turbine theory with typical component efficiencies. It is separate from
//! the outer flow, where the nacelle is a closed body.

use crate::aircraft::AircraftSpec;
use crate::flight::atmosphere;
use std::f64::consts::PI;

const COLD: Gas = Gas {
    gamma: 1.4,
    cp: 1005.0,
};
const HOT: Gas = Gas {
    gamma: 1.333,
    cp: 1148.0,
};
/// Polytropic efficiencies and losses; typical values.
const FAN_EFFICIENCY: f64 = 0.91;
const COMPRESSOR_EFFICIENCY: f64 = 0.90;
const TURBINE_EFFICIENCY: f64 = 0.90;
const COMBUSTOR_PRESSURE: f64 = 0.95;
const INLET_RECOVERY: f64 = 0.99;
const COMBUSTION: f64 = 0.995;
/// Heat of combustion of kerosene, J/kg.
const FUEL_HEAT: f64 = 43.1e6;
/// Axial Mach number and hub over tip radius at the fan.
const FAN_MACH: f64 = 0.55;
const FAN_HUB: f64 = 0.3;

#[derive(Clone, Copy)]
struct Gas {
    gamma: f64,
    cp: f64,
}

impl Gas {
    fn r(self) -> f64 {
        self.cp * (self.gamma - 1.0) / self.gamma
    }

    /// Static temperature and pressure and the velocity of a stream with total state (`t`, `p`).
    fn at_mach(self, t: f64, p: f64, mach: f64) -> [f64; 3] {
        let ratio = (0.5 * (self.gamma - 1.0) * mach).mul_add(mach, 1.0);
        let ts = t / ratio;
        let ps = p * ratio.powf(-self.gamma / (self.gamma - 1.0));
        [ts, ps, mach * (self.gamma * self.r() * ts).sqrt()]
    }

    /// Convergent nozzle: static temperature and pressure and velocity at the exit.
    fn nozzle(self, t: f64, p: f64, ambient: f64) -> [f64; 3] {
        let g = self.gamma;
        let mach2 = 2.0 / (g - 1.0) * ((p / ambient).max(1.0).powf((g - 1.0) / g) - 1.0);
        self.at_mach(t, p, mach2.max(0.0).sqrt().min(1.0))
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Component {
    Fan,
    Bypass,
    Booster,
    Compressor,
    Combustor,
    HighTurbine,
    LowTurbine,
    CoreNozzle,
}

impl Component {
    pub const ALL: [Self; 8] = [
        Self::Fan,
        Self::Bypass,
        Self::Booster,
        Self::Compressor,
        Self::Combustor,
        Self::HighTurbine,
        Self::LowTurbine,
        Self::CoreNozzle,
    ];
}

/// Gas state at the inlet or the exit of a component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    /// Total temperature in K and pressure in Pa.
    pub temperature: f64,
    pub pressure: f64,
    /// Axial velocity in m/s.
    pub velocity: f64,
    /// Inner and outer radius of the duct in m.
    pub inner: f64,
    pub outer: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Section {
    pub component: Component,
    /// Start and end as fractions of the nacelle length.
    pub from: f64,
    pub to: f64,
    pub inlet: State,
    pub exit: State,
    /// Pa. Blade roots under centrifugal load for rotors, hoop stress of the case otherwise.
    pub stress: f64,
    /// Rotor speed in rad/s, zero for fixed parts.
    pub speed: f64,
}

#[derive(Clone, Debug)]
pub struct Engine {
    pub sections: Vec<Section>,
    /// Net thrust of one engine in N.
    pub thrust: f64,
    /// Air flow in kg/s.
    pub air_flow: f64,
    /// Fuel flow in kg/s.
    pub fuel_flow: f64,
    pub fan_rpm: f64,
    pub core_rpm: f64,
}

/// Mean root stress of a tapered blade: the centrifugal load of a constant section times a
/// taper factor.
fn blade_stress(density: f64, speed: f64, s: &State) -> f64 {
    const TAPER: f64 = 0.55;
    TAPER * density * speed * speed * s.outer.mul_add(s.outer, -s.inner * s.inner) / 2.0
}

/// Duct of mean radius `mean` that passes the flow at Mach number `mach`.
fn duct(gas: Gas, flow: f64, t: f64, p: f64, mach: f64, mean: f64) -> State {
    let [ts, ps, v] = gas.at_mach(t, p, mach);
    let area = flow * gas.r() * ts / (ps * v);
    let half = area / (4.0 * PI * mean);
    State {
        temperature: t,
        pressure: p,
        velocity: v,
        inner: (mean - half).max(0.1 * mean),
        outer: mean + half,
    }
}

impl Engine {
    /// `throttle` scales the turbine inlet temperature relative to the air entering the engine;
    /// 1 is the take-off rating.
    pub fn new(spec: &AircraftSpec, mach: f64, altitude: f64, throttle: f64) -> Self {
        let d = &spec.engine;
        let air = atmosphere(altitude);
        let ram = (0.2 * mach).mul_add(mach, 1.0);
        let (t2, p2) = (
            air.temperature * ram,
            INLET_RECOVERY * air.pressure * ram.powf(3.5),
        );
        // Same corrected operating line at every altitude. Below the rating the pressure rises
        // shrink with the temperature ratio; the exponents are a fit, not measured data.
        let throttle = throttle.clamp(0.5, 1.0);
        let t4 = d.turbine_inlet_temperature.value * t2 / 288.15 * throttle;
        let rise = |ratio: f64, power: f64| (ratio - 1.0).mul_add(throttle.powf(power), 1.0);
        let fan_ratio = rise(d.fan_pressure_ratio.value, 2.5);
        let overall = rise(d.overall_pressure_ratio.value, 2.5);
        let spool = throttle.powf(1.25) * (t2 / 288.15).sqrt();
        let (fan_rpm, core_rpm) = (
            d.fan_rpm.value * spool,
            d.core_rpm.value * throttle.sqrt() * (t2 / 288.15).sqrt(),
        );
        let (w1, w2) = (fan_rpm * PI / 30.0, core_rpm * PI / 30.0);

        let tip = d.fan_diameter.value / 2.0;
        let fan_area = PI * tip * tip * FAN_HUB.mul_add(-FAN_HUB, 1.0);
        let [ts, ps, v2] = COLD.at_mach(t2, p2, FAN_MACH * throttle);
        let flow = ps / (COLD.r() * ts) * v2 * fan_area;
        let bypass = d.bypass_ratio.value;
        let core = flow / (1.0 + bypass);
        let bypassed = flow - core;

        let compress = |t: f64, ratio: f64, e: f64| t * ratio.powf(0.4 / 1.4 / e);
        let (p13, t13) = (p2 * fan_ratio, compress(t2, fan_ratio, FAN_EFFICIENCY));
        // The booster and the core side of the fan share the low-pressure spool.
        let p25 = p2 * overall.powf(0.3).max(fan_ratio);
        let t25 = compress(t2, p25 / p2, COMPRESSOR_EFFICIENCY);
        let p3 = p2 * overall;
        let t3 = compress(t25, p3 / p25, COMPRESSOR_EFFICIENCY);
        let p4 = p3 * COMBUSTOR_PRESSURE;
        let fuel = HOT.cp.mul_add(t4, -COLD.cp * t3) / HOT.cp.mul_add(-t4, FUEL_HEAT * COMBUSTION);
        let gas = core * (1.0 + fuel);
        let expand = |t: f64, p: f64, drop: f64| {
            let out = t - drop;
            (out, p * (out / t).powf(1.333 / 0.333 / TURBINE_EFFICIENCY))
        };
        let (t45, p45) = expand(t4, p4, core * COLD.cp * (t3 - t25) / (gas * HOT.cp));
        let low = bypassed.mul_add(t13 - t2, core * (t25 - t2)) * COLD.cp;
        let (t5, p5) = expand(t45, p45, low / (gas * HOT.cp));

        let [tb, pb, vb] = COLD.nozzle(t13, 0.985 * p13, air.pressure);
        let [tc, pc, vc] = HOT.nozzle(t5, p5, air.pressure);
        let area =
            |gas: Gas, flow: f64, t: f64, p: f64, v: f64| flow * gas.r() * t / (p * v.max(1.0));
        let (ab, ac) = (area(COLD, bypassed, tb, pb, vb), area(HOT, gas, tc, pc, vc));
        let speed = mach * air.sound_speed;
        let thrust = flow.mul_add(-speed, bypassed.mul_add(vb, gas * vc))
            + (pb - air.pressure).mul_add(ab, (pc - air.pressure) * ac);

        let ring = |t: f64, p: f64, v: f64, inner: f64, area: f64| State {
            temperature: t,
            pressure: p,
            velocity: v,
            inner,
            outer: inner.mul_add(inner, area / PI).sqrt(),
        };
        let fan_in = State {
            temperature: t2,
            pressure: p2,
            velocity: v2,
            inner: FAN_HUB * tip,
            outer: tip,
        };
        let fan_out = State {
            temperature: t13,
            pressure: p13,
            inner: 0.42 * tip,
            outer: 0.98 * tip,
            ..fan_in
        };
        let mean = 0.40 * tip;
        let boost_in = duct(COLD, core, t13, p13, 0.45, 0.48 * tip);
        let boost_out = duct(COLD, core, t25, p25, 0.42, mean);
        let press_out = duct(COLD, core, t3, p3, 0.27, 0.8 * mean);
        let burn_out = duct(HOT, gas, t4, p4, 0.22, 0.95 * mean);
        let high_out = duct(HOT, gas, t45, p45, 0.4, mean);
        let low_out = duct(HOT, gas, t5, p5, 0.42, 1.25 * mean);
        let core_exit = ring(t5, p5, vc, 0.15 * tip, ac);
        let splitter = 0.62 * tip;
        let side = State {
            temperature: t13,
            pressure: p13,
            velocity: vb,
            inner: splitter,
            outer: 0.98 * tip,
        };
        let bypass_exit = ring(t13, 0.985 * p13, vb, splitter, ab);

        const TITANIUM: f64 = 4430.0;
        const NICKEL: f64 = 8300.0;
        // The hollow fan blades have about half the mass of solid ones.
        let hoop = |s: &State, wall: f64| (s.pressure - air.pressure).max(0.0) * s.outer / wall;
        let section =
            |component, from, to, inlet: State, exit: State, stress: f64, speed: f64| Section {
                component,
                from,
                to,
                inlet,
                exit,
                stress,
                speed,
            };
        let sections = vec![
            section(
                Component::Fan,
                0.16,
                0.22,
                fan_in,
                fan_out,
                blade_stress(0.5 * TITANIUM, w1, &fan_in),
                w1,
            ),
            section(
                Component::Bypass,
                0.24,
                0.80,
                side,
                bypass_exit,
                hoop(&side, 0.003),
                0.0,
            ),
            section(
                Component::Booster,
                0.25,
                0.35,
                boost_in,
                boost_out,
                blade_stress(TITANIUM, w1, &boost_in),
                w1,
            ),
            section(
                Component::Compressor,
                0.37,
                0.55,
                boost_out,
                press_out,
                blade_stress(TITANIUM, w2, &boost_out),
                w2,
            ),
            section(
                Component::Combustor,
                0.56,
                0.64,
                press_out,
                burn_out,
                hoop(&burn_out, 0.006),
                0.0,
            ),
            section(
                Component::HighTurbine,
                0.65,
                0.69,
                burn_out,
                high_out,
                blade_stress(NICKEL, w2, &high_out),
                w2,
            ),
            section(
                Component::LowTurbine,
                0.70,
                0.82,
                high_out,
                low_out,
                blade_stress(NICKEL, w1, &low_out),
                w1,
            ),
            section(
                Component::CoreNozzle,
                0.83,
                1.0,
                low_out,
                core_exit,
                hoop(&low_out, 0.002),
                0.0,
            ),
        ];
        Self {
            sections,
            thrust,
            air_flow: flow,
            fuel_flow: fuel * core,
            fan_rpm,
            core_rpm,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn static_thrust_is_close_to_the_rating() {
        for a in Catalog::load(None).aircraft {
            let e = Engine::new(&a, 0.0, 0.0, 1.0);
            let ratio = e.thrust * 2.0 / (a.flight.max_thrust.value * 1000.0);
            println!(
                "{}: {:.0} kN, {ratio:.2} of rating, {:.0} kg/s, {:.2} kg/s fuel",
                a.id,
                e.thrust / 1e3,
                e.air_flow,
                e.fuel_flow
            );
            for s in &e.sections {
                println!(
                    "  {:?} T {:.0} p {:.0} kPa v {:.0} r {:.2}..{:.2} σ {:.0} MPa",
                    s.component,
                    s.exit.temperature,
                    s.exit.pressure / 1e3,
                    s.exit.velocity,
                    s.exit.inner,
                    s.exit.outer,
                    s.stress / 1e6
                );
            }
            assert!((0.8..1.2).contains(&ratio), "{} {ratio}", a.id);
        }
    }

    #[test]
    fn energy_is_conserved() {
        let a = &Catalog::load(None).aircraft[0];
        for throttle in [0.6, 0.8, 1.0] {
            let e = Engine::new(a, 0.78, 10_668.0, throttle);
            let find = |c| e.sections.iter().find(|s| s.component == c).unwrap();
            let core = e.air_flow / (1.0 + a.engine.bypass_ratio.value);
            let (gas, side) = (core + e.fuel_flow, e.air_flow - core);
            let t2 = find(Component::Fan).inlet.temperature;
            let heat = (e.air_flow * COLD.cp).mul_add(
                -t2,
                (side * COLD.cp).mul_add(
                    find(Component::Bypass).exit.temperature,
                    gas * HOT.cp * find(Component::CoreNozzle).exit.temperature,
                ),
            );
            let fuel = e.fuel_flow * FUEL_HEAT * COMBUSTION;
            assert!((heat / fuel - 1.0).abs() < 0.01, "{heat} {fuel}");
            assert!(e.thrust > 0.0);
        }
    }
}
