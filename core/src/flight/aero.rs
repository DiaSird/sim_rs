use crate::aircraft::{AircraftSpec, LiftingSurface};
use std::f64::consts::PI;

/// Dynamic pressure at the tail relative to the free stream.
const TAIL_EFFICIENCY: f64 = 0.95;
/// Change of effective incidence per control deflection.
const ELEVATOR_EFFECT: f64 = 0.5;
const RUDDER_EFFECT: f64 = 0.5;
const AILERON_EFFECT: f64 = 0.4;
/// Span fractions covered by the aileron.
pub const AILERON_SPAN: (f64, f64) = (0.70, 0.95);
const ZERO_LIFT_DRAG: f64 = 0.020;
const OSWALD: f64 = 0.80;
/// Moment coefficient of the cambered wing about its aerodynamic centre.
const WING_MOMENT: f64 = -0.05;
/// Largest lift coefficient of the clean wing, and what full flaps add to it.
const LIFT_MAX: f64 = 1.5;
const FLAP_LIFT: f64 = 1.1;
/// The lift stops growing in proportion to the incidence this far below its largest value.
const STALL_ROUNDING: f64 = 0.2;
const FLAP_DRAG: f64 = 0.045;
const FLAP_MOMENT: f64 = -0.06;
const GEAR_DRAG: f64 = 0.018;
const SPOILER_DRAG: f64 = 0.05;
/// Share of the lift that raised spoilers destroy.
const SPOILER_LOSS: f64 = 0.5;

/// Settings that change the shape of the aircraft, each from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Configuration {
    pub flaps: f64,
    /// 1 when the landing gear is down.
    pub gear: f64,
    pub spoilers: f64,
    pub brakes: f64,
}

impl Configuration {
    /// Lift added at the same incidence.
    pub fn lift(&self) -> f64 {
        FLAP_LIFT * self.flaps
    }

    /// Pitching moment coefficient added.
    pub fn moment(&self) -> f64 {
        FLAP_MOMENT * self.flaps
    }

    /// Lift coefficient up to which the lift is proportional to the incidence.
    pub fn linear_limit(&self) -> f64 {
        LIFT_MAX - STALL_ROUNDING + self.lift()
    }

    pub fn max_lift(&self) -> f64 {
        LIFT_MAX + self.lift()
    }

    /// Lift that remains of `linear` and the drag, both as coefficients.
    pub fn lift_and_drag(&self, linear: f64, d: &Derivatives) -> (f64, f64) {
        let beyond = linear.abs() - self.linear_limit();
        let (lift, separated) = if beyond > 0.0 {
            let rounded = STALL_ROUNDING * (beyond / STALL_ROUNDING).tanh();
            let lift = self.linear_limit() + rounded;
            (lift.copysign(linear), beyond - rounded)
        } else {
            (linear, 0.0)
        };
        let shape = self.flaps.mul_add(
            FLAP_DRAG,
            self.gear.mul_add(GEAR_DRAG, self.spoilers * SPOILER_DRAG),
        );
        let drag = 0.4_f64.mul_add(
            separated,
            (d.drag_lift2 * lift).mul_add(lift, d.drag_0) + shape,
        );
        (lift * self.spoilers.mul_add(-SPOILER_LOSS, 1.0), drag)
    }
}

/// Planform quantities of a wing or tail, both sides together unless noted.
#[derive(Clone, Copy, Debug)]
struct Planform {
    area: f64,
    aspect: f64,
    taper: f64,
    /// Tangent of the half-chord sweep.
    tan_half_sweep: f64,
    tan_quarter_sweep: f64,
    mean_chord: f64,
    /// Aerodynamic centre behind the nose, taken at the quarter point of the mean chord.
    center_x: f64,
}

impl Planform {
    /// Measures the surface outboard of span fraction `from`. `sides` is 2 for a wing and 1 for
    /// a fin.
    fn new(s: &LiftingSurface, from: f64, sides: f64) -> Self {
        const N: usize = 200;
        let step = (1.0 - from) / N as f64;
        let (mut c1, mut c2, mut cy) = (0.0, 0.0, 0.0);
        for i in 0..N {
            let eta = (i as f64 + 0.5).mul_add(step, from);
            let c = s.chord(eta);
            c1 = c.mul_add(step, c1);
            c2 = (c * c).mul_add(step, c2);
            cy = (c * eta).mul_add(step, cy);
        }
        let half_span = s.semi_span.value * (1.0 - from);
        let area = sides * c1 * s.semi_span.value;
        let span = sides * half_span;
        let tan_quarter_sweep = s.sweep_deg.value.to_radians().tan();
        let quarter_root = s.root_chord.value.mul_add(0.25, s.root_x.value);
        let (root, tip) = (s.chord(from), s.tip_chord.value);

        Self {
            area,
            aspect: span * span / area,
            taper: tip / root,
            tan_half_sweep: tan_quarter_sweep - (root - tip) / (4.0 * half_span),
            tan_quarter_sweep,
            mean_chord: c2 / c1,
            center_x: (cy / c1 * s.semi_span.value).mul_add(tan_quarter_sweep, quarter_root),
        }
    }

    /// Lift curve slope per radian in subsonic compressible flow (Polhamus formula).
    fn lift_slope(&self, mach: f64, aspect: f64) -> f64 {
        const SECTION: f64 = 0.97;
        let beta2 = mach.mul_add(-mach, 1.0).max(0.05);
        let sweep = self.tan_half_sweep.powi(2) / beta2;
        let root = (aspect * aspect * beta2 / (SECTION * SECTION)).mul_add(1.0 + sweep, 4.0);
        2.0 * PI * aspect / (2.0 + root.sqrt())
    }
}

/// Non-dimensional stability and control derivatives, per radian. Rates are scaled with
/// `chord / 2V` for pitch and `span / 2V` for roll and yaw.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Derivatives {
    pub lift_0: f64,
    pub lift_alpha: f64,
    pub lift_q: f64,
    pub lift_elevator: f64,
    pub drag_0: f64,
    /// Induced drag per squared lift coefficient.
    pub drag_lift2: f64,
    pub pitch_0: f64,
    pub pitch_alpha: f64,
    /// Includes the lag of the downwash, which is lumped with the pitch rate.
    pub pitch_q: f64,
    pub pitch_elevator: f64,
    pub side_beta: f64,
    pub side_r: f64,
    pub side_rudder: f64,
    /// Without the part caused by wing sweep, which grows with lift.
    pub roll_beta: f64,
    pub roll_beta_lift: f64,
    pub roll_p: f64,
    /// Per unit lift coefficient.
    pub roll_r_lift: f64,
    pub roll_aileron: f64,
    pub roll_rudder: f64,
    pub yaw_beta: f64,
    /// Per unit lift coefficient.
    pub yaw_p_lift: f64,
    pub yaw_r: f64,
    /// Per unit lift coefficient.
    pub yaw_aileron_lift: f64,
    pub yaw_rudder: f64,
}

/// Estimates derivatives from the geometry with textbook strip and tail-volume methods.
#[derive(Clone, Debug)]
pub struct AeroModel {
    pub wing_area: f64,
    pub span: f64,
    pub chord: f64,
    pub length: f64,
    /// Centre of gravity behind the nose.
    pub center_x: f64,
    wing: Planform,
    htail: Planform,
    fin: Planform,
    /// Distance from the centre of gravity back to each tail.
    htail_arm: f64,
    fin_arm: f64,
    fin_height: f64,
    /// Zero-lift line of the wing relative to the fuselage.
    wing_incidence: f64,
    dihedral: f64,
    body_pitch: f64,
    body_yaw: f64,
    /// Integral of chord times span position over one aileron.
    aileron_moment: f64,
}

impl AeroModel {
    /// The centre of gravity is placed at the quarter point of the mean chord.
    pub fn new(spec: &AircraftSpec) -> Self {
        let (body, w) = (&spec.fuselage, &spec.wing);
        let wing = Planform::new(w, 0.0, 2.0);
        let htail = Planform::new(&spec.htail, 0.0, 2.0);
        // The fin starts at the fuselage, not on its centreline.
        let buried = (0.45 * body.height.value / spec.vtail.semi_span.value).min(0.8);
        let fin = Planform::new(&spec.vtail, buried, 1.0);
        let cg = wing.center_x;
        let (width, height, length) = (body.width.value, body.height.value, body.length.value);
        let span = 2.0 * w.semi_span.value;
        let volume = 0.8 * PI / 4.0 * width * height * length;
        let mean_incidence = 0.5 * (w.root_incidence_deg.value + w.tip_incidence_deg.value);
        // A mean line cambered by 1 % has its zero-lift angle near -1 degree.
        let zero_lift = -100.0 * w.camber.value;
        let aileron_moment = (0..100)
            .map(|i| {
                let step = (AILERON_SPAN.1 - AILERON_SPAN.0) / 100.0;
                let eta = (f64::from(i) + 0.5).mul_add(step, AILERON_SPAN.0);
                w.chord(eta) * eta * step
            })
            .sum::<f64>()
            * w.semi_span.value.powi(2);

        Self {
            wing_area: wing.area,
            span,
            chord: wing.mean_chord,
            length,
            center_x: cg,
            htail_arm: htail.center_x - cg,
            fin_arm: fin.center_x - cg,
            fin_height: spec.vtail.semi_span.value * buried.mul_add(0.6, 0.4),
            wing_incidence: (mean_incidence - zero_lift).to_radians(),
            dihedral: w.dihedral_deg.value.to_radians(),
            body_pitch: 0.02 * width * width * length / (wing.mean_chord * wing.area)
                * 1.0_f64.to_degrees(),
            body_yaw: 1.3 * volume / (wing.area * span),
            aileron_moment,
            wing,
            htail,
            fin,
        }
    }

    /// Derivatives at the given Mach number. Transonic drag rise and buffet are not modelled.
    pub fn derivatives(&self, mach: f64) -> Derivatives {
        let (s, b, c) = (self.wing_area, self.span, self.chord);
        let wing = self.wing.lift_slope(mach, self.wing.aspect);
        let tail =
            TAIL_EFFICIENCY * self.htail.lift_slope(mach, self.htail.aspect) * self.htail.area / s;

        // The fuselage and tailplane act as end plates for the fin.
        let fin =
            TAIL_EFFICIENCY * self.fin.lift_slope(mach, 1.55 * self.fin.aspect) * self.fin.area / s;

        let downwash = 2.0 * wing / (PI * self.wing.aspect);
        let arm = self.htail_arm / c;
        let (fin_x, fin_z) = (self.fin_arm / b, self.fin_height / b);
        let lift_0 = wing * self.wing_incidence;
        let taper = self.wing.taper;
        let beta_shape = 2.0_f64.mul_add(taper, 1.0) / (6.0 * (1.0 + taper));
        let rate_shape = 3.0_f64.mul_add(taper, 1.0) / (1.0 + taper);
        let roll_aileron = 2.0 * wing * AILERON_EFFECT * self.aileron_moment / (s * b);

        Derivatives {
            lift_0,
            lift_alpha: tail.mul_add(1.0 - downwash, wing),
            lift_q: 2.0 * tail * arm,
            lift_elevator: tail * ELEVATOR_EFFECT,
            drag_0: ZERO_LIFT_DRAG,
            drag_lift2: 1.0 / (PI * self.wing.aspect * OSWALD),
            pitch_0: (tail * arm).mul_add(downwash * self.wing_incidence, WING_MOMENT),
            pitch_alpha: (tail * arm).mul_add(-(1.0 - downwash), self.body_pitch),
            pitch_q: -2.0 * tail * arm * arm * (1.1 + downwash),
            pitch_elevator: -tail * arm * ELEVATOR_EFFECT,
            side_beta: -fin - 0.2,
            side_r: 2.0 * fin * fin_x,
            side_rudder: fin * RUDDER_EFFECT,
            roll_beta: fin.mul_add(-fin_z, -beta_shape * wing * self.dihedral),
            roll_beta_lift: -beta_shape * self.wing.tan_quarter_sweep,
            roll_p: -wing * rate_shape / 12.0,
            roll_r_lift: rate_shape / 6.0,
            roll_aileron,
            roll_rudder: fin * RUDDER_EFFECT * fin_z,
            yaw_beta: fin.mul_add(fin_x, -self.body_yaw),
            yaw_p_lift: -rate_shape / 16.0,
            yaw_r: (-2.0 * fin * fin_x).mul_add(fin_x, -0.02),
            yaw_aileron_lift: -0.1 * roll_aileron,
            yaw_rudder: -fin * RUDDER_EFFECT * fin_x,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn every_aircraft_is_statically_stable_with_correct_control_signs() {
        for spec in Catalog::load(None).aircraft {
            let d = AeroModel::new(&spec).derivatives(0.78);
            println!("{} {d:?}", spec.id);
            assert!((4.0..8.0).contains(&d.lift_alpha), "{}", spec.id);
            assert!(d.pitch_alpha < 0.0 && d.pitch_q < 0.0 && d.pitch_elevator < 0.0);
            assert!(d.yaw_beta > 0.0 && d.yaw_r < 0.0 && d.yaw_rudder < 0.0);
            assert!(d.roll_beta < 0.0 && d.roll_p < 0.0 && d.roll_aileron > 0.0);
        }
    }
}
