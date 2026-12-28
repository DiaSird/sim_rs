use super::*;
use crate::aircraft::Catalog;
use std::time::{Duration, Instant};

const CELLS: usize = 50_000;

fn config(aircraft: usize) -> SimConfig {
    SimConfig {
        aircraft: Catalog::load(None).aircraft.swap_remove(aircraft),
        method: Method::Fdm,
        domain: Domain::Full,
        cells: CELLS,
        extent: Extent::FAR,
        flow: Freestream {
            mach: 0.5,
            alpha_deg: 2.0,
            beta_deg: 0.0,
        },
    }
}

fn configure(id: u64, config: SimConfig) -> Command {
    Command::Configure {
        id,
        config: Box::new(config),
    }
}

fn wait(sim: &SimHandle, what: &str, ok: impl Fn(&Snapshot) -> bool) -> Arc<Snapshot> {
    let start = Instant::now();
    loop {
        if let Some(s) = sim.latest().filter(|s| ok(s)) {
            return s;
        }
        assert!(
            start.elapsed() < Duration::from_secs(60),
            "timed out waiting for {what}"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn runs_and_publishes_snapshots() {
    let sim = SimHandle::spawn(|| {});
    sim.send(configure(1, config(0)));
    sim.send(Command::Run(true));
    let s = wait(&sim, "progress", |s| s.step > 5);
    let parts = s.model.as_ref().unwrap().parts.len();
    for field in [&s.surface.cp, &s.surface.speed, &s.surface.temperature] {
        assert_eq!(field.len(), parts);
    }
    assert_eq!(s.status, Status::Running);
    sim.send(Command::Run(false));
    wait(&sim, "pause", |s| s.status == Status::Paused);
}

#[test]
fn latest_configuration_wins() {
    let sim = SimHandle::spawn(|| {});
    sim.send(Command::Run(true));
    for (id, aircraft) in [(1, 0), (2, 1), (3, 2)] {
        sim.send(configure(id, config(aircraft)));
    }
    wait(&sim, "the third aircraft", |s| {
        s.config_id == 3 && s.model.is_some()
    });
    for _ in 0..100 {
        let s = sim.latest().unwrap();
        assert_eq!(s.config_id, 3);
        assert!((s.model.as_ref().unwrap().length - 37.57).abs() < 0.05);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn divergence_is_reported_and_reset_recovers() {
    let sim = SimHandle::spawn(|| {});
    sim.send(configure(1, config(0)));
    sim.send(Command::Run(true));
    wait(&sim, "progress", |s| s.step > 2);
    sim.send(Command::Corrupt);
    wait(&sim, "failure", |s| {
        matches!(s.status, Status::Failed(SimError::Diverged { .. }))
    });
    sim.send(Command::Reset);
    sim.send(Command::Run(true));
    wait(&sim, "recovery", |s| {
        s.status == Status::Running && s.step > 2
    });
}

#[test]
fn extreme_conditions_do_not_kill_worker() {
    for method in [Method::Fdm, Method::Fvm] {
        let sim = SimHandle::spawn(|| {});
        let flow = Freestream {
            mach: 0.95,
            alpha_deg: 15.0,
            beta_deg: 10.0,
        };
        sim.send(configure(
            1,
            SimConfig {
                method,
                flow,
                ..config(0)
            },
        ));
        sim.send(Command::Run(true));
        let s = wait(&sim, "300 steps or failure", |s| {
            s.step >= 300 || matches!(s.status, Status::Failed(_))
        });
        println!("{method:?} {:?} at step {}", s.status, s.step);
        sim.send(configure(2, config(2)));
        wait(&sim, "the next case", |s| {
            s.config_id == 2 && s.model.is_some()
        });
    }
}

#[test]
fn oversized_grid_is_refused() {
    let sim = SimHandle::spawn(|| {});
    sim.send(configure(
        1,
        SimConfig {
            cells: 2_000_000_000,
            ..config(0)
        },
    ));
    wait(&sim, "refusal", |s| {
        matches!(s.status, Status::Failed(SimError::TooLarge { .. }))
    });
    sim.send(configure(2, config(0)));
    wait(&sim, "the next case", |s| {
        s.status == Status::Paused && s.config_id == 2
    });
}

#[test]
fn slice_marks_solid_as_nan() {
    let sim = SimHandle::spawn(|| {});
    sim.send(configure(
        1,
        SimConfig {
            cells: 300_000,
            ..config(0)
        },
    ));
    for quantity in [Quantity::Pressure, Quantity::Speed, Quantity::Temperature] {
        sim.send(Command::SetSlice(SliceRequest {
            axis: 1,
            position: 0.0,
            quantity,
        }));
        let s = wait(&sim, "slice", |s| {
            s.slice.as_ref().is_some_and(|c| c.quantity == quantity)
        });
        let slice = s.slice.as_ref().unwrap();
        let nearest = |axis: &[f32], x: f32| {
            (0..axis.len())
                .min_by(|&a, &b| (axis[a] - x).abs().total_cmp(&(axis[b] - x).abs()))
                .unwrap()
        };
        let at = |x, z| slice.values[nearest(&slice.v, z) * slice.u.len() + nearest(&slice.u, x)];
        assert!(at(18.0, 0.0).is_nan());
        assert!(at(18.0, 10.0).is_finite());
        if quantity == Quantity::Temperature {
            assert!((at(18.0, 10.0) - 1.0).abs() < 1e-3);
        }
    }
}

#[test]
fn drop_joins_thread() {
    let marker = Arc::new(());
    let held = Arc::clone(&marker);
    let sim = SimHandle::spawn(move || drop(Arc::clone(&held)));
    sim.send(configure(1, config(0)));
    sim.send(Command::Run(true));
    drop(sim);
    assert_eq!(Arc::strong_count(&marker), 1);
}

#[test]
fn half_domain_matches_the_whole_aircraft() {
    let run = |domain| {
        let sim = SimHandle::spawn(|| {});
        let mut c = config(0);
        c.domain = domain;
        c.cells = 200_000;
        // Sideslip cannot be represented by half the aircraft and must be dropped.
        c.flow.beta_deg = if domain == Domain::Half { 5.0 } else { 0.0 };
        sim.send(configure(1, c));
        sim.send(Command::Run(true));
        wait(&sim, "400 steps", |s| s.step >= 400)
    };
    let (full, half) = (run(Domain::Full), run(Domain::Half));
    assert!(half.cells * 2 <= full.cells + full.cells / 20);
    let (a, b) = (full.forces.cl, half.forces.cl);
    println!("cl full {a} half {b}");
    assert!((a - b).abs() < 0.03 * a.abs().max(0.1), "{a} {b}");
    // The left wing shows the values of the right wing.
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    let (right, left) = (mean(&half.surface.cp[1]), mean(&half.surface.cp[2]));
    assert!((right - left).abs() < 0.01, "{right} {left}");
    let slice = half.slice.as_ref().unwrap();
    assert_eq!(slice.values.len(), slice.u.len() * slice.v.len());
    assert_eq!(half.walls.len() % 2, 0);
}

#[test]
fn slice_describes_its_cells() {
    for domain in [Domain::Full, Domain::Half] {
        let sim = SimHandle::spawn(|| {});
        sim.send(Command::SetSlice(SliceRequest {
            axis: 0,
            position: 15.0,
            quantity: Quantity::Pressure,
        }));
        let config = SimConfig {
            cells: 300_000,
            domain,
            ..config(0)
        };
        sim.send(configure(1, config));
        let s = wait(&sim, "the slice", |s| s.slice.is_some());
        let slice = s.slice.as_ref().unwrap();
        for (centers, faces) in [(&slice.u, &slice.u_faces), (&slice.v, &slice.v_faces)] {
            assert_eq!(faces.len(), centers.len() + 1);
            for (c, f) in centers.iter().zip(faces.windows(2)) {
                assert!(f[0] < *c && *c < f[1], "{f:?} {c}");
            }
        }
        assert_eq!(slice.cells.len(), slice.values.len());
        let solid = |i: usize| slice.cells[i] & mark::SOLID != 0;
        let mut walls = 0;
        for (i, value) in slice.values.iter().enumerate() {
            assert_eq!(solid(i), value.is_nan());
            if (i + 1) % slice.u.len() != 0 && solid(i) != solid(i + 1) {
                walls += 1;
                assert!(slice.cells[i] & mark::WALL_U != 0, "{domain:?}");
            }
        }
        assert!(walls > 0);
        assert!(s.walls.len() > 200 && s.spacing > 0.1);
        assert_eq!(s.dims.iter().product::<usize>(), s.cells);
    }
}

/// Moments about the centre of gravity from the pressure, along the geometry axes.
fn moments(s: &Snapshot, center: Vec3) -> Vec3 {
    let model = s.model.as_ref().unwrap();
    let mut sum = Vec3::ZERO;
    for (p, mesh) in model.parts.iter().enumerate() {
        for t in (0..mesh.triangles.len()).filter(|&t| s.exposed[p][t]) {
            let force = -s.surface.cp[p][t] * mesh.area_vector(t);
            sum += (mesh.centroid(t) - center).cross(force);
        }
    }
    sum
}

#[test]
fn flow_answers_controls_like_the_flight_model() {
    use crate::flight::{AeroModel, Controls, FlightSim, State};
    let c = SimConfig {
        method: Method::Fvm,
        cells: 120_000,
        extent: Extent::NEAR,
        ..config(0)
    };
    let center = Vec3::X * AeroModel::new(&c.aircraft).center_x as f32;
    let start = FlightSim::new(&c.aircraft, 6000.0, 0.6).unwrap().sample();
    let respond = |change: &dyn Fn(&mut State, &mut Controls)| {
        let sim = SimHandle::spawn(|| {});
        sim.send(configure(1, c.clone()));
        sim.send(Command::Run(true));
        sim.send(Command::Steer(Maneuver::new(&start.state, &start.controls)));
        wait(&sim, "a settled flow", |s| s.step >= 250);
        let (mut state, mut controls) = (start.state, start.controls);
        change(&mut state, &mut controls);
        sim.send(Command::Steer(Maneuver::new(&state, &controls)));
        let s = wait(&sim, "the answer", |s| s.step >= 400);
        assert_eq!(s.status, Status::Running);
        (moments(&s, center), s.forces.cl)
    };
    let (level, lift) = respond(&|_, _| {});
    // Geometry axes: a roll to the right is negative about x, nose up is positive about y
    // and a yaw to the right is negative about z.
    let (m, _) = respond(&|_, c| c.aileron += 0.15);
    println!("aileron {}", m - level);
    assert!(m.x < level.x - 1.0);
    let (m, _) = respond(&|_, c| c.elevator += 0.15);
    println!("elevator {}", m - level);
    assert!(m.y < level.y - 1.0);
    let (m, _) = respond(&|_, c| c.rudder += 0.15);
    println!("rudder {}", m - level);
    assert!(m.z > level.z + 1.0);
    // Slipping to the right turns the nose to the right. Rolling to the right is damped.
    let (m, _) = respond(&|x, _| x.0[1] += 15.0);
    println!("sideslip {}", m - level);
    assert!(m.z < level.z - 1.0);
    let (m, _) = respond(&|x, _| x.0[3] += 0.3);
    println!("roll rate {}", m - level);
    assert!(m.x > level.x + 1.0);
    let (_, more) = respond(&|x, _| x.0[2] += 8.0);
    println!("lift {lift} {more}");
    assert!(more > lift + 0.1);
}
