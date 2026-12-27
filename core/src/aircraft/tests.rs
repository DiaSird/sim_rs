use super::*;

#[test]
fn builtin_catalog_has_three_aircraft() {
    let c = Catalog::load(None);
    assert!(c.errors.is_empty(), "{:?}", c.errors);
    let ids: Vec<_> = c.aircraft.iter().map(|a| a.id.as_str()).collect();
    assert_eq!(ids, ["b737_800", "b787_8", "a320_200"]);
}

#[test]
fn planform_area_matches_reference_within_10_percent() {
    for a in Catalog::load(None).aircraft {
        let ratio = a.wing.planform_area() * 2.0 / a.reference_area.value;
        assert!((0.9..1.1).contains(&ratio), "{} {ratio}", a.id);
    }
}

#[test]
fn broken_file_is_reported_and_others_survive() {
    let dir = std::env::temp_dir().join(format!("sim_core_catalog_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("broken.toml"), "not toml [").unwrap();
    let c = Catalog::load(Some(&dir));
    std::fs::remove_dir_all(&dir).unwrap();
    assert_eq!(c.aircraft.len(), 3);
    assert_eq!(c.errors.len(), 1);
    assert!(c.errors[0].origin.contains("broken.toml"));
    assert!(matches!(c.errors[0].error, DataError::Syntax(_)));
}

#[test]
fn negative_length_is_rejected() {
    let text = BUILTIN[0].replace("length = { value = 39.47", "length = { value = -1.0");
    assert_eq!(
        AircraftSpec::from_toml(&text),
        Err(DataError::NotPositive {
            field: "fuselage.length".into(),
            value: -1.0
        })
    );
}

#[test]
fn unknown_material_is_rejected() {
    let text = BUILTIN[0].replace("al_2024_t3", "unobtainium");
    assert_eq!(
        AircraftSpec::from_toml(&text),
        Err(DataError::UnknownMaterial {
            field: "materials.fuselage".into(),
            id: "unobtainium".into()
        })
    );
}
