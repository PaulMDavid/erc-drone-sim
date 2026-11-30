//! A physical parameter that is either known (value + where it came from) or an open TODO.
//!
//! In TOML:
//! ```toml
//! mass_kg = { value = 0.95, source = "kitchen scale, 2026-12-02" }
//! mass_kg = { todo = "weigh ready-to-fly incl. battery" }
//! ```

use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged, deny_unknown_fields)]
pub enum Param<T> {
    Known { value: T, source: String },
    Todo { todo: String },
}

/// One line of the parameter report: dotted path, and either the value + source or the TODO.
#[derive(Debug, Clone)]
pub struct Entry {
    pub path: String,
    pub status: Status,
}

#[derive(Debug, Clone)]
pub enum Status {
    Known { value: String, source: String },
    Todo { how: String },
}

/// Collects every parameter that is read, so that all missing values are reported at once
/// instead of failing on the first one.
#[derive(Debug, Default)]
pub struct Resolver {
    entries: Vec<Entry>,
}

impl Resolver {
    pub fn new() -> Self {
        Self::default()
    }

    /// Read a parameter. Returns `T::default()` for a TODO so resolution can continue;
    /// [`Resolver::finish`] then fails with the full list of TODOs.
    pub fn get<T>(&mut self, path: impl Into<String>, param: &Param<T>) -> T
    where
        T: Clone + Default + std::fmt::Debug,
    {
        let path = path.into();
        match param {
            Param::Known { value, source } => {
                self.entries.push(Entry {
                    path,
                    status: Status::Known { value: format!("{value:?}"), source: source.clone() },
                });
                value.clone()
            }
            Param::Todo { todo } => {
                self.entries.push(Entry { path, status: Status::Todo { how: todo.clone() } });
                T::default()
            }
        }
    }

    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// `Ok` only if every parameter read so far is known.
    pub fn finish(self) -> Result<Vec<Entry>, MissingParams> {
        let missing: Vec<Entry> =
            self.entries.iter().filter(|e| matches!(e.status, Status::Todo { .. })).cloned().collect();
        if missing.is_empty() { Ok(self.entries) } else { Err(MissingParams(missing)) }
    }
}

#[derive(Debug, thiserror::Error)]
pub struct MissingParams(pub Vec<Entry>);

impl std::fmt::Display for MissingParams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        writeln!(f, "{} physical parameter(s) are not known yet (no guessing):", self.0.len())?;
        for e in &self.0 {
            if let Status::Todo { how } = &e.status {
                writeln!(f, "  - {}: {how}", e.path)?;
            }
        }
        write!(f, "Fill them in the vehicle TOML (see MEASUREMENTS.md).")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Deserialize)]
    struct Doc {
        a: Param<f64>,
        b: Param<[f64; 3]>,
    }

    #[test]
    fn known_and_todo_parse_and_report() {
        let doc: Doc = toml::from_str(
            r#"
            a = { value = 1.5, source = "test" }
            b = { todo = "measure it" }
            "#,
        )
        .unwrap();
        let mut r = Resolver::new();
        assert!((r.get("a", &doc.a) - 1.5).abs() < f64::EPSILON);
        assert_eq!(r.get("b", &doc.b), [0.0; 3]);
        let err = r.finish().unwrap_err();
        assert_eq!(err.0.len(), 1);
        assert_eq!(err.0[0].path, "b");
    }

    #[test]
    fn value_without_source_is_rejected() {
        let res: Result<Doc, _> = toml::from_str(
            r#"
            a = { value = 1.5 }
            b = { todo = "x" }
            "#,
        );
        assert!(res.is_err());
    }
}
