use glam::Vec3;
use sim_core::aircraft::Catalog;
use sim_core::geometry::{Deflection, TriMesh, build_controlled, build_surface};

#[test]
fn every_part_is_closed_and_outward() {
    for a in Catalog::load(None).aircraft {
        for p in build_surface(&a).parts {
            assert!(p.is_closed(), "{} {:?}", a.id, p.part);
            assert!(p.volume() > 0.0, "{} {:?}", a.id, p.part);
        }
    }
}

#[test]
fn bounds_match_published_dimensions() {
    for a in Catalog::load(None).aircraft {
        let (min, max) = build_surface(&a).bounds();
        assert!(
            (max.x - min.x - a.fuselage.length.value as f32).abs() < 0.05,
            "{} {min} {max}",
            a.id
        );
        assert!(
            (max.y - a.wing.semi_span.value as f32).abs() < 0.05,
            "{} {max}",
            a.id
        );
        assert_eq!(min.y, -max.y);
    }
}

#[test]
fn sphere_volume() {
    let v = TriMesh::sphere(Vec3::ZERO, 1.0, 64).volume();
    assert!((v - 4.18879).abs() < 0.02, "{v}");
}

#[test]
fn no_triangle_straddles_symmetry_plane() {
    for a in Catalog::load(None).aircraft {
        for p in build_surface(&a).parts {
            for t in 0..p.triangles.len() {
                let y = p.corners(t).map(|v| v.y);
                assert!(
                    !(y.iter().any(|&y| y > 1e-5) && y.iter().any(|&y| y < -1e-5)),
                    "{} {:?} {y:?}",
                    a.id,
                    p.part
                );
            }
        }
    }
}

#[test]
fn ray_finds_the_near_side() {
    let sphere = TriMesh::sphere(Vec3::ZERO, 1.0, 32);
    let hit = sphere.hit(Vec3::new(-5.0, 0.1, 0.1), Vec3::X);
    assert!((hit.unwrap() - 4.0).abs() < 0.03, "{hit:?}");
    assert_eq!(sphere.hit(Vec3::new(-5.0, 0.1, 0.1), Vec3::NEG_X), None);
    assert_eq!(sphere.hit(Vec3::new(-5.0, 1.5, 0.0), Vec3::X), None);
}

#[test]
fn control_surfaces_move_the_right_way() {
    for spec in Catalog::load(None).aircraft {
        let still = build_controlled(&spec, &Deflection::default());
        let model = build_surface(&spec);
        for ((mesh, moved), plain) in still.iter().zip(&model.parts[1..6]) {
            assert_eq!(mesh.vertices.len(), plain.vertices.len());
            assert!(moved.iter().any(|m| *m));
            for (a, b) in mesh.vertices.iter().zip(&plain.vertices) {
                assert!(a.distance(*b) < 1e-4);
            }
        }
        let turned = build_controlled(
            &spec,
            &Deflection {
                elevator: 0.1,
                aileron: 0.1,
                rudder: 0.1,
                flaps: 0.0,
            },
        );
        let shift = |part: usize| {
            let (a, b) = (&turned[part], &still[part]);
            let mut sum = Vec3::ZERO;
            for ((p, q), moved) in a.0.vertices.iter().zip(&b.0.vertices).zip(&a.1) {
                if *moved {
                    sum += *p - *q;
                } else {
                    assert_eq!(p, q);
                }
            }
            sum
        };
        assert!(shift(0).z > 0.0 && shift(1).z < 0.0, "aileron");
        assert!(shift(2).z < 0.0 && shift(3).z < 0.0, "elevator");
        assert!(shift(4).y < 0.0, "rudder");
        let lowered = Deflection {
            flaps: 0.5,
            ..Deflection::default()
        };
        let lowered = build_controlled(&spec, &lowered);
        for part in 0..2 {
            let pairs = lowered[part].0.vertices.iter().zip(&still[part].0.vertices);
            assert!(pairs.map(|(a, b)| a.z - b.z).sum::<f32>() < 0.0, "flaps");
        }
    }
}
