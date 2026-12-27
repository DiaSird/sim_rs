//! Aircraft descriptions loaded from TOML.

mod systems;
#[cfg(test)]
mod tests;

pub use systems::{CabinData, EngineData, Paint, StructureData};

use crate::geometry::Part;
use crate::material::{Material, material};
use serde::Deserialize;
use std::path::Path;

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dim {
    pub value: f64,
    pub source: String,
    #[serde(default)]
    pub estimated: bool,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fuselage {
    pub length: Dim,
    pub width: Dim,
    pub height: Dim,
    pub nose_length: Dim,
    pub tail_length: Dim,
    pub tail_rise: Dim,
}

/// Change of taper part-way along the span. `eta` is the span fraction.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Kink {
    pub eta: Dim,
    pub chord: Dim,
}

/// One side of a wing or tail. Span is measured from the fuselage centreline and
/// sweep refers to the quarter-chord line.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiftingSurface {
    pub root_x: Dim,
    pub root_z: Dim,
    pub semi_span: Dim,
    pub root_chord: Dim,
    pub tip_chord: Dim,
    pub kink: Option<Kink>,
    pub sweep_deg: Dim,
    pub dihedral_deg: Dim,
    pub root_tc: Dim,
    pub tip_tc: Dim,
    pub camber: Dim,
    pub root_incidence_deg: Dim,
    pub tip_incidence_deg: Dim,
}

impl LiftingSurface {
    /// Span fraction and chord at each break in the planform.
    pub fn stations(&self) -> Vec<(f64, f64)> {
        let mut s = vec![(0.0, self.root_chord.value)];
        s.extend(self.kink.iter().map(|k| (k.eta.value, k.chord.value)));
        s.push((1.0, self.tip_chord.value));
        s
    }

    pub fn chord(&self, eta: f64) -> f64 {
        let s = self.stations();
        let i = s
            .windows(2)
            .position(|w| eta <= w[1].0)
            .unwrap_or(s.len() - 2);
        let ((e0, c0), (e1, c1)) = (s[i], s[i + 1]);
        c0 + (c1 - c0) * (eta - e0) / (e1 - e0)
    }

    /// Thickness over chord at `eta`.
    pub fn thickness_ratio(&self, eta: f64) -> f64 {
        (self.tip_tc.value - self.root_tc.value).mul_add(eta, self.root_tc.value)
    }

    /// Area of this side only.
    pub fn planform_area(&self) -> f64 {
        let area: f64 = self
            .stations()
            .windows(2)
            .map(|w| (w[1].0 - w[0].0) * (w[0].1 + w[1].1) / 2.0)
            .sum();
        area * self.semi_span.value
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Nacelle {
    pub x: Dim,
    pub y: Dim,
    pub z: Dim,
    pub length: Dim,
    pub diameter: Dim,
}

/// Mass in kg and total sea-level static thrust in kN.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlightData {
    pub mass: Dim,
    pub max_thrust: Dim,
}

/// Reference to an entry of the material database.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaterialRef {
    pub id: String,
    pub source: String,
    #[serde(default)]
    pub estimated: bool,
}

/// Main skin material of each part.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartMaterials {
    pub fuselage: MaterialRef,
    pub wing: MaterialRef,
    pub htail: MaterialRef,
    pub vtail: MaterialRef,
    pub nacelle: MaterialRef,
}

/// Reason an aircraft file was rejected.
#[derive(Clone, Debug, PartialEq)]
pub enum DataError {
    Io(String),
    Syntax(String),
    NotPositive {
        field: String,
        value: f64,
    },
    OutOfRange {
        field: String,
        min: f64,
        max: f64,
        value: f64,
    },
    /// Nose and tail together are longer than the fuselage.
    NoseTailTooLong,
    DuplicateId(String),
    UnknownMaterial {
        field: String,
        id: String,
    },
    /// This many seats side by side do not fit, or a block is empty.
    Seats(u32),
    Color {
        field: String,
        value: String,
    },
}

impl std::fmt::Display for DataError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) | Self::Syntax(e) => f.write_str(e),
            Self::NotPositive { field, value } => write!(f, "{field} must be positive: {value}"),
            Self::OutOfRange {
                field,
                min,
                max,
                value,
            } => {
                write!(f, "{field} must be between {min} and {max}: {value}")
            }
            Self::NoseTailTooLong => f.write_str("nose and tail are longer than the fuselage"),
            Self::DuplicateId(id) => write!(f, "duplicate id \"{id}\""),
            Self::UnknownMaterial { field, id } => write!(f, "{field}: unknown material \"{id}\""),
            Self::Seats(n) => write!(f, "{n} seats side by side do not fit the cabin"),
            Self::Color { field, value } => write!(f, "{field}: not a #rrggbb color: \"{value}\""),
        }
    }
}

impl std::error::Error for DataError {}

/// A rejected aircraft file.
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogError {
    pub origin: String,
    pub error: DataError,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AircraftSpec {
    pub id: String,
    pub name: String,
    pub reference_area: Dim,
    pub fuselage: Fuselage,
    pub wing: LiftingSurface,
    pub htail: LiftingSurface,
    pub vtail: LiftingSurface,
    pub nacelle: Nacelle,
    pub materials: PartMaterials,
    pub flight: FlightData,
    pub structure: StructureData,
    pub cabin: CabinData,
    pub engine: EngineData,
    pub paint: Paint,
}

impl AircraftSpec {
    pub fn from_toml(text: &str) -> Result<Self, DataError> {
        let spec: Self = toml::from_str(text).map_err(|e| DataError::Syntax(e.to_string()))?;
        spec.validate()?;
        Ok(spec)
    }

    fn validate(&self) -> Result<(), DataError> {
        let positive = |name: &str, d: &Dim| {
            if d.value.is_finite() && d.value > 0.0 {
                Ok(())
            } else {
                Err(DataError::NotPositive {
                    field: name.to_owned(),
                    value: d.value,
                })
            }
        };
        let within = |name: &str, d: &Dim, lo: f64, hi: f64| {
            if (lo..=hi).contains(&d.value) {
                Ok(())
            } else {
                Err(DataError::OutOfRange {
                    field: name.to_owned(),
                    min: lo,
                    max: hi,
                    value: d.value,
                })
            }
        };
        let f = &self.fuselage;
        positive("reference_area", &self.reference_area)?;
        positive("flight.mass", &self.flight.mass)?;
        positive("flight.max_thrust", &self.flight.max_thrust)?;
        positive("fuselage.length", &f.length)?;
        positive("fuselage.width", &f.width)?;
        positive("fuselage.height", &f.height)?;
        positive("fuselage.nose_length", &f.nose_length)?;
        positive("fuselage.tail_length", &f.tail_length)?;
        within(
            "fuselage.tail_rise",
            &f.tail_rise,
            -f.height.value,
            f.height.value,
        )?;
        if f.nose_length.value + f.tail_length.value >= f.length.value {
            return Err(DataError::NoseTailTooLong);
        }
        for (part, s) in [
            ("wing", &self.wing),
            ("htail", &self.htail),
            ("vtail", &self.vtail),
        ] {
            let n = |field: &str| format!("{part}.{field}");
            let length = f.length.value;
            within(&n("root_x"), &s.root_x, 0.0, length)?;
            within(&n("root_z"), &s.root_z, -length, length)?;
            positive(&n("semi_span"), &s.semi_span)?;
            positive(&n("root_chord"), &s.root_chord)?;
            positive(&n("tip_chord"), &s.tip_chord)?;
            within(&n("root_tc"), &s.root_tc, 0.01, 0.4)?;
            within(&n("tip_tc"), &s.tip_tc, 0.01, 0.4)?;
            within(&n("camber"), &s.camber, -0.1, 0.1)?;
            within(&n("sweep_deg"), &s.sweep_deg, -60.0, 70.0)?;
            within(&n("dihedral_deg"), &s.dihedral_deg, -90.0, 90.0)?;
            within(&n("root_incidence_deg"), &s.root_incidence_deg, -20.0, 20.0)?;
            within(&n("tip_incidence_deg"), &s.tip_incidence_deg, -20.0, 20.0)?;
            if let Some(k) = &s.kink {
                within(&n("kink.eta"), &k.eta, 0.01, 0.99)?;
                positive(&n("kink.chord"), &k.chord)?;
            }
        }
        let e = &self.nacelle;
        positive("nacelle.length", &e.length)?;
        positive("nacelle.diameter", &e.diameter)?;
        within("nacelle.x", &e.x, 0.0, f.length.value)?;
        within(
            "nacelle.y",
            &e.y,
            e.diameter.value / 2.0,
            self.wing.semi_span.value,
        )?;
        within("nacelle.z", &e.z, -f.length.value, f.length.value)?;
        for (field, d) in systems::positive_fields(self) {
            positive(field, d)?;
        }
        systems::check(self)?;
        for part in Part::ALL {
            let m = self.material_ref(part);
            if material(&m.id).is_none() {
                return Err(DataError::UnknownMaterial {
                    field: format!("materials.{part:?}").to_lowercase(),
                    id: m.id.clone(),
                });
            }
        }
        Ok(())
    }

    pub const fn material_ref(&self, part: Part) -> &MaterialRef {
        let m = &self.materials;
        match part {
            Part::Fuselage => &m.fuselage,
            Part::Wing => &m.wing,
            Part::HTail => &m.htail,
            Part::VTail => &m.vtail,
            Part::Nacelle => &m.nacelle,
        }
    }

    pub fn material(&self, part: Part) -> Option<&'static Material> {
        material(&self.material_ref(part).id)
    }
}

const BUILTIN: [&str; 3] = [
    include_str!("../aircraft/b737_800.toml"),
    include_str!("../aircraft/b787_8.toml"),
    include_str!("../aircraft/a320_200.toml"),
];

#[derive(Clone, Debug, Default)]
pub struct Catalog {
    pub aircraft: Vec<AircraftSpec>,
    pub errors: Vec<CatalogError>,
}

impl Catalog {
    /// Built-in aircraft, followed by every `*.toml` in `extra_dir` in name order.
    /// A bad file becomes an entry in `errors` and does not affect the others.
    pub fn load(extra_dir: Option<&Path>) -> Self {
        let mut catalog = Self::default();
        for text in BUILTIN {
            catalog.add("built-in", Ok(text.to_owned()));
        }
        let Some(dir) = extra_dir else { return catalog };
        let entries = match std::fs::read_dir(dir) {
            Ok(entries) => entries,
            Err(e) => {
                catalog.errors.push(CatalogError {
                    origin: dir.display().to_string(),
                    error: DataError::Io(e.to_string()),
                });
                return catalog;
            }
        };
        let mut paths: Vec<_> = entries
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "toml"))
            .collect();
        paths.sort();
        for path in paths {
            let text = std::fs::read_to_string(&path).map_err(|e| DataError::Io(e.to_string()));
            catalog.add(&path.display().to_string(), text);
        }
        catalog
    }

    fn add(&mut self, origin: &str, text: Result<String, DataError>) {
        let error = match text.and_then(|t| AircraftSpec::from_toml(&t)) {
            Ok(a) if self.aircraft.iter().any(|b| b.id == a.id) => DataError::DuplicateId(a.id),
            Ok(a) => {
                self.aircraft.push(a);
                return;
            }
            Err(e) => e,
        };
        self.errors.push(CatalogError {
            origin: origin.to_owned(),
            error,
        });
    }
}
