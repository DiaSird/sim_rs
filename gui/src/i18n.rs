//! Interface text, read from `translation/en.json` and `translation/jp.json`.

use sim_core::aircraft::DataError;
use sim_core::fluid::SimError;
use sim_core::structure::StructureError;
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Language {
    #[default]
    English,
    Japanese,
}

impl Language {
    pub const ALL: [Self; 2] = [Self::English, Self::Japanese];

    /// Name of the language in that language.
    pub const fn label(self) -> &'static str {
        match self {
            Self::English => "English",
            Self::Japanese => "日本語",
        }
    }

    const fn source(self) -> &'static str {
        match self {
            Self::English => include_str!("../translation/en.json"),
            Self::Japanese => include_str!("../translation/jp.json"),
        }
    }
}

pub struct Translator {
    language: Language,
    texts: HashMap<String, String>,
}

impl Translator {
    pub fn new(language: Language) -> Self {
        let texts = serde_json::from_str(language.source()).unwrap_or_default();
        Self { language, texts }
    }

    pub const fn language(&self) -> Language {
        self.language
    }

    /// Text for `key`, or the key itself when it is missing.
    pub fn t<'a>(&'a self, key: &'a str) -> &'a str {
        self.texts.get(key).map_or(key, String::as_str)
    }

    /// Text for `key` with every `{name}` replaced by its value.
    pub fn fill(&self, key: &str, values: &[(&str, String)]) -> String {
        values
            .iter()
            .fold(self.t(key).to_owned(), |text, (name, value)| {
                text.replace(&format!("{{{name}}}"), value)
            })
    }

    pub fn sim_error(&self, error: &SimError) -> String {
        let gb = |bytes: usize| format!("{:.1}", bytes as f64 / 1e9);
        match error {
            SimError::OutOfMemory { needed_bytes } => {
                self.fill("error.out_of_memory", &[("needed", gb(*needed_bytes))])
            }
            SimError::TooLarge {
                needed_bytes,
                limit_bytes,
            } => self.fill(
                "error.too_large",
                &[("needed", gb(*needed_bytes)), ("limit", gb(*limit_bytes))],
            ),
            SimError::Diverged { step, position } => self.fill(
                "error.diverged",
                &[
                    ("step", step.to_string()),
                    ("x", format!("{:.1}", position.x)),
                    ("y", format!("{:.1}", position.y)),
                    ("z", format!("{:.1}", position.z)),
                ],
            ),
        }
    }

    pub fn structure_error(&self, error: StructureError) -> &str {
        self.t(match error {
            StructureError::Singular => "error.structure",
            StructureError::OutOfMemory => "error.structure_memory",
        })
    }

    pub fn data_error(&self, error: &DataError) -> String {
        match error {
            // These come from the operating system or the TOML parser.
            DataError::Io(text) | DataError::Syntax(text) => text.clone(),
            DataError::NotPositive { field, value } => self.fill(
                "data.not_positive",
                &[("field", field.clone()), ("value", value.to_string())],
            ),
            DataError::OutOfRange {
                field,
                min,
                max,
                value,
            } => self.fill(
                "data.out_of_range",
                &[
                    ("field", field.clone()),
                    ("min", min.to_string()),
                    ("max", max.to_string()),
                    ("value", value.to_string()),
                ],
            ),
            DataError::NoseTailTooLong => self.t("data.nose_tail").to_owned(),
            DataError::DuplicateId(id) => self.fill("data.duplicate", &[("id", id.clone())]),
            DataError::UnknownMaterial { field, id } => self.fill(
                "data.material",
                &[("field", field.clone()), ("id", id.clone())],
            ),
            DataError::Seats(n) => self.fill("data.seats", &[("value", n.to_string())]),
            DataError::Color { field, value } => self.fill(
                "data.color",
                &[("field", field.clone()), ("value", value.clone())],
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn placeholders(text: &str) -> Vec<&str> {
        let mut names: Vec<_> = text
            .split('{')
            .skip(1)
            .filter_map(|s| s.split_once('}'))
            .map(|p| p.0)
            .collect();
        names.sort_unstable();
        names
    }

    #[test]
    fn both_languages_have_the_same_keys_and_placeholders() {
        let (en, jp) = (
            Translator::new(Language::English),
            Translator::new(Language::Japanese),
        );
        assert!(!en.texts.is_empty());
        assert_eq!(en.texts.len(), jp.texts.len());
        for (key, text) in &en.texts {
            let other = jp
                .texts
                .get(key)
                .unwrap_or_else(|| panic!("jp.json lacks {key}"));
            assert_eq!(placeholders(text), placeholders(other), "{key}");
        }
    }

    #[test]
    fn every_key_in_the_source_exists() {
        let en = Translator::new(Language::English);
        let sources = [
            include_str!("app/mod.rs"),
            include_str!("app/panels.rs"),
            include_str!("app/view.rs"),
            include_str!("app/layers.rs"),
            include_str!("app/inspect.rs"),
            include_str!("theory.rs"),
            include_str!("style.rs"),
            include_str!("app/state.rs"),
            include_str!("flight.rs"),
            include_str!("flight/analysis.rs"),
            include_str!("flight_view.rs"),
            include_str!("pilot.rs"),
            include_str!("pilot/live.rs"),
            include_str!("pilot/input.rs"),
            include_str!("pilot/picture.rs"),
            include_str!("pilot/controller.rs"),
            include_str!("pilot/panels.rs"),
            include_str!("chase.rs"),
            include_str!("world.rs"),
            include_str!("flight/history.rs"),
            include_str!("render/grid.rs"),
            include_str!("theory_view.rs"),
            include_str!("i18n.rs"),
            include_str!("main.rs"),
        ];
        let prefixes: Vec<_> = en
            .texts
            .keys()
            .filter_map(|k| k.split_once('.'))
            .map(|p| p.0)
            .collect();
        let mut seen = 0;
        for literal in sources.iter().flat_map(|s| s.split('"').skip(1).step_by(2)) {
            let is_key = literal
                .split_once('.')
                .is_some_and(|(p, rest)| prefixes.contains(&p) && !rest.is_empty())
                && !literal.ends_with(".rs")
                && literal
                    .chars()
                    .all(|c| c.is_ascii_lowercase() || c == '.' || c == '_');
            if is_key {
                seen += 1;
                assert!(en.texts.contains_key(literal), "missing text for {literal}");
            }
        }
        assert!(seen > 30, "{seen}");
    }

    #[test]
    fn english_is_the_default_and_errors_are_translated() {
        assert_eq!(Language::default(), Language::English);
        let error = SimError::TooLarge {
            needed_bytes: 5_000_000_000,
            limit_bytes: 4_000_000_000,
        };
        for language in Language::ALL {
            let text = Translator::new(language).sim_error(&error);
            assert!(text.contains("5.0 GB") && text.contains("4.0 GB"), "{text}");
            assert!(!text.contains('{'));
        }
    }
}
