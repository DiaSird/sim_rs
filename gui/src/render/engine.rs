//! Cutaway of a turbofan, built from the ducts of the engine cycle.

use super::mesh::{Mesh, Rgba, style};
use glam::{Vec3, vec3};
use sim_core::detail::{Component, Engine, Section};
use std::f32::consts::TAU;

const AROUND: usize = 56;

/// Blade rows and blades per row.
const fn rows(component: Component) -> (usize, usize) {
    match component {
        Component::Fan => (1, 24),
        Component::Booster => (3, 60),
        Component::Compressor => (9, 60),
        Component::HighTurbine => (1, 64),
        Component::LowTurbine => (4, 72),
        Component::Bypass | Component::Combustor | Component::CoreNozzle => (0, 0),
    }
}

pub const fn metal(component: Component) -> Rgba {
    match component {
        Component::Fan => [150, 162, 178, 255],
        Component::Bypass => [196, 203, 212, 255],
        Component::Booster => [120, 150, 190, 255],
        Component::Compressor => [96, 132, 182, 255],
        Component::Combustor => [205, 120, 60, 255],
        Component::HighTurbine => [190, 82, 60, 255],
        Component::LowTurbine => [176, 128, 92, 255],
        Component::CoreNozzle => [120, 112, 108, 255],
    }
}

/// Surface of revolution between two circles around the x axis through `axis`.
fn tube(
    mesh: &mut Mesh,
    axis: Vec3,
    (x0, r0): (f32, f32),
    (x1, r1): (f32, f32),
    colors: [Rgba; 2],
    style: u32,
) {
    let slope = (r0 - r1) / (x1 - x0).max(1e-4);
    for j in 0..AROUND {
        let ring = [j, j + 1].map(|j| {
            let (s, c) = (TAU * j as f32 / AROUND as f32).sin_cos();
            vec3(0.0, s, c)
        });
        let point = |x: f32, r: f32, d: Vec3| axis.with_x(x) + d * r;
        let [a, b] = [point(x0, r0, ring[0]), point(x0, r0, ring[1])];
        let [d, c] = [point(x1, r1, ring[0]), point(x1, r1, ring[1])];
        let n = ring.map(|d| d.with_x(slope).normalize());
        mesh.triangle(
            [a, b, c],
            [n[0], n[1], n[1]],
            [colors[0], colors[0], colors[1]],
            style,
        );
        mesh.triangle(
            [a, c, d],
            [n[0], n[1], n[0]],
            [colors[0], colors[1], colors[1]],
            style,
        );
    }
}

fn blades(
    mesh: &mut Mesh,
    axis: Vec3,
    s: &Section,
    (x0, x1): (f32, f32),
    color: impl Fn(f32) -> Rgba,
) {
    let (rows, count) = rows(s.component);
    for row in 0..rows {
        let step = (x1 - x0) / rows as f32;
        let t = (row as f32 + 0.2) / rows as f32;
        let (front, back) = (
            step.mul_add(row as f32 + 0.2, x0),
            step.mul_add(row as f32 + 0.75, x0),
        );
        let inner = lerp(s.inlet.inner, s.exit.inner, t);
        let outer = 0.985 * lerp(s.inlet.outer, s.exit.outer, t);
        let shade = color(t);
        for b in 0..count {
            let base = TAU * b as f32 / count as f32;
            // Blades twist from root to tip.
            let corner = |x: f32, r: f32, turn: f32| {
                let (s, c) = (base + turn).sin_cos();
                axis.with_x(x) + vec3(0.0, s, c) * r
            };
            let gap = TAU / count as f32;
            mesh.quad(
                [
                    corner(front, inner, 0.0),
                    corner(front, outer, 0.35 * gap),
                    corner(back, outer, 1.15 * gap),
                    corner(back, inner, 0.45 * gap),
                ],
                [shade; 4],
                style::LIT,
            );
        }
    }
}

fn lerp(a: f64, b: f64, t: f32) -> f32 {
    f64::from(t).mul_add(b - a, a) as f32
}

/// `front` is the intake center, `length` that of the nacelle. `color` gets the section and the
/// fraction of the way through it.
pub fn cutaway(
    engine: &Engine,
    front: Vec3,
    length: f32,
    color: impl Fn(&Section, f32) -> Rgba,
) -> Mesh {
    let mut mesh = Mesh::default();
    let cut = style::LIT | style::CLIPPED;
    for s in &engine.sections {
        let x = |f: f64| (f as f32).mul_add(length, front.x);
        let (x0, x1) = (x(s.from), x(s.to));
        let shade = |t: f32| color(s, t);
        const STEPS: usize = 6;
        for i in 0..STEPS {
            let t = [i, i + 1].map(|i| i as f32 / STEPS as f32);
            let at = t.map(|t| f32::mul_add(x1 - x0, t, x0));
            let hub = t.map(|t| lerp(s.inlet.inner, s.exit.inner, t));
            let case = t.map(|t| lerp(s.inlet.outer, s.exit.outer, t));
            let colors = t.map(shade);
            // The hub of the bypass duct is the case of the core and would hide it.
            let hub_style = if s.component == Component::Bypass {
                cut
            } else {
                style::LIT
            };
            tube(
                &mut mesh,
                front,
                (at[0], hub[0]),
                (at[1], hub[1]),
                colors,
                hub_style,
            );
            tube(
                &mut mesh,
                front,
                (at[0], case[0]),
                (at[1], case[1]),
                colors,
                cut,
            );
        }
        blades(&mut mesh, front, s, (x0, x1), shade);
        if s.component == Component::Fan {
            let hub = s.inlet.inner as f32;
            for i in 0..5 {
                let t = [i, i + 1].map(|i| i as f32 / 5.0);
                let r = t.map(|t| hub * t.sqrt());
                let at = t.map(|t| hub.mul_add(1.3 * (t - 1.0), x0));
                tube(
                    &mut mesh,
                    front,
                    (at[0], r[0]),
                    (at[1], r[1]),
                    [shade(0.0); 2],
                    style::LIT,
                );
            }
        }
        if s.component == Component::CoreNozzle {
            let r = s.exit.inner as f32;
            tube(
                &mut mesh,
                front,
                (x1, r),
                (r.mul_add(1.6, x1), 0.02),
                [shade(1.0); 2],
                style::LIT,
            );
        }
    }
    mesh
}
