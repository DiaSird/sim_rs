//! Data for the structure, the cabin, the engines and the paint.

use super::{AircraftSpec, DataError, Dim};
use serde::Deserialize;

/// Thicknesses in metres. Skins include the area of their stringers.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StructureData {
    pub fuselage_skin: Dim,
    pub wing_skin_root: Dim,
    pub wing_skin_tip: Dim,
    /// Spar webs and ribs of the wing.
    pub wing_web: Dim,
    pub tail_skin: Dim,
    pub cowl_skin: Dim,
    /// m²
    pub frame_area: Dim,
    /// m⁴
    pub frame_inertia: Dim,
    /// Altitude in metres with the same pressure as the cabin.
    pub cabin_altitude: Dim,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CabinData {
    pub first_row_x: Dim,
    pub last_row_x: Dim,
    pub row_pitch: Dim,
    pub floor_z: Dim,
    pub window_pitch: Dim,
    pub window_width: Dim,
    pub window_height: Dim,
    /// Height of the window centers.
    pub window_z: Dim,
    pub door_width: Dim,
    pub door_height: Dim,
    /// Temperature in K of the air blown into the cabin.
    pub supply_temperature: Dim,
    /// Seats in each block from left to right, with an aisle between blocks.
    pub seats: Vec<u32>,
}

/// Take-off rating of one engine.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EngineData {
    pub name: String,
    pub fan_diameter: Dim,
    pub bypass_ratio: Dim,
    pub fan_pressure_ratio: Dim,
    pub overall_pressure_ratio: Dim,
    /// K
    pub turbine_inlet_temperature: Dim,
    /// rev/min
    pub fan_rpm: Dim,
    /// rev/min
    pub core_rpm: Dim,
    /// kg
    pub mass: Dim,
}

/// Colors as `#rrggbb`.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Paint {
    pub fuselage: String,
    pub belly: String,
    pub tail: String,
    pub wing: String,
    pub nacelle: String,
    pub stripe: String,
}

impl Paint {
    /// Red, green and blue in 0..=1, or `None` for malformed text.
    pub fn rgb(text: &str) -> Option<[f32; 3]> {
        let digits = text
            .strip_prefix('#')
            .filter(|d| d.len() == 6 && d.is_ascii())?;
        let value = u32::from_str_radix(digits, 16).ok()?;
        Some([16, 8, 0].map(|shift| (value >> shift & 0xff) as f32 / 255.0))
    }

    const fn all(&self) -> [(&'static str, &String); 6] {
        [
            ("paint.fuselage", &self.fuselage),
            ("paint.belly", &self.belly),
            ("paint.tail", &self.tail),
            ("paint.wing", &self.wing),
            ("paint.nacelle", &self.nacelle),
            ("paint.stripe", &self.stripe),
        ]
    }
}

pub(super) const fn positive_fields(a: &AircraftSpec) -> [(&'static str, &Dim); 28] {
    let (s, c, e) = (&a.structure, &a.cabin, &a.engine);
    [
        ("structure.fuselage_skin", &s.fuselage_skin),
        ("structure.wing_skin_root", &s.wing_skin_root),
        ("structure.wing_skin_tip", &s.wing_skin_tip),
        ("structure.wing_web", &s.wing_web),
        ("structure.tail_skin", &s.tail_skin),
        ("structure.cowl_skin", &s.cowl_skin),
        ("structure.frame_area", &s.frame_area),
        ("structure.frame_inertia", &s.frame_inertia),
        ("structure.cabin_altitude", &s.cabin_altitude),
        ("cabin.first_row_x", &c.first_row_x),
        ("cabin.last_row_x", &c.last_row_x),
        ("cabin.row_pitch", &c.row_pitch),
        ("cabin.window_pitch", &c.window_pitch),
        ("cabin.window_width", &c.window_width),
        ("cabin.window_height", &c.window_height),
        ("cabin.door_width", &c.door_width),
        ("cabin.door_height", &c.door_height),
        ("cabin.supply_temperature", &c.supply_temperature),
        ("engine.fan_diameter", &e.fan_diameter),
        ("engine.bypass_ratio", &e.bypass_ratio),
        ("engine.fan_pressure_ratio", &e.fan_pressure_ratio),
        ("engine.overall_pressure_ratio", &e.overall_pressure_ratio),
        (
            "engine.turbine_inlet_temperature",
            &e.turbine_inlet_temperature,
        ),
        ("engine.fan_rpm", &e.fan_rpm),
        ("engine.core_rpm", &e.core_rpm),
        ("engine.mass", &e.mass),
        ("nacelle.length", &a.nacelle.length),
        ("nacelle.diameter", &a.nacelle.diameter),
    ]
}

/// Checks that openings and the cabin fit into the fuselage and that the engine fits its cowl.
pub(super) fn check(a: &AircraftSpec) -> Result<(), DataError> {
    let within = |field: &str, d: &Dim, min: f64, max: f64| {
        if (min..=max).contains(&d.value) {
            return Ok(());
        }
        Err(DataError::OutOfRange {
            field: field.to_owned(),
            min,
            max,
            value: d.value,
        })
    };
    let (f, c, e) = (&a.fuselage, &a.cabin, &a.engine);
    let half = f.height.value / 2.0;
    let (front, aft) = (
        f.nose_length.value,
        f.length.value - f.tail_length.value / 2.0,
    );
    within("cabin.first_row_x", &c.first_row_x, front, aft)?;
    within(
        "cabin.last_row_x",
        &c.last_row_x,
        c.first_row_x.value + 2.0,
        aft,
    )?;
    within("cabin.row_pitch", &c.row_pitch, 0.5, 3.0)?;
    within("cabin.floor_z", &c.floor_z, -0.6 * half, 0.0)?;
    within(
        "cabin.window_z",
        &c.window_z,
        c.floor_z.value + 0.4,
        0.6 * half,
    )?;
    within("cabin.window_pitch", &c.window_pitch, 0.3, 2.0)?;
    within(
        "cabin.window_width",
        &c.window_width,
        0.1,
        0.8 * c.window_pitch.value,
    )?;
    within("cabin.window_height", &c.window_height, 0.1, 0.4 * half)?;
    within("cabin.door_width", &c.door_width, 0.4, 2.0)?;
    within(
        "cabin.door_height",
        &c.door_height,
        1.0,
        0.95 * (half - c.floor_z.value),
    )?;
    within(
        "cabin.supply_temperature",
        &c.supply_temperature,
        270.0,
        310.0,
    )?;
    let cowl = a.nacelle.diameter.value;
    within(
        "engine.fan_diameter",
        &e.fan_diameter,
        0.3 * cowl,
        0.95 * cowl,
    )?;
    within("engine.bypass_ratio", &e.bypass_ratio, 0.1, 20.0)?;
    within(
        "engine.fan_pressure_ratio",
        &e.fan_pressure_ratio,
        1.05,
        3.0,
    )?;
    within(
        "engine.overall_pressure_ratio",
        &e.overall_pressure_ratio,
        5.0,
        80.0,
    )?;
    within(
        "engine.turbine_inlet_temperature",
        &e.turbine_inlet_temperature,
        1000.0,
        2300.0,
    )?;
    let across: u32 = c.seats.iter().sum();
    if c.seats.is_empty() || c.seats.contains(&0) || f64::from(across) * 0.42 > f.width.value - 0.9
    {
        return Err(DataError::Seats(across));
    }
    for (field, text) in a.paint.all() {
        if Paint::rgb(text).is_none() {
            return Err(DataError::Color {
                field: field.to_owned(),
                value: text.clone(),
            });
        }
    }
    Ok(())
}
