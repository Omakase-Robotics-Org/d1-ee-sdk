//! The end-effector model id.
//!
//! A model id names one end-effector model: it is what a provider's
//! descriptor announces as `model` (`end_effector.shm/1`), and every other
//! name for the model is derived from it. Its grammar is
//!
//! ```text
//! <maker>/<model>      each segment ^[a-z0-9][a-z0-9-]*$, at most 64 bytes in all
//! ```
//!
//! `maker` is the maker's short name and `model` the model number in
//! lowercase with spaces as `-`: `robotera/xhand1-lite`, `wuji/wujihand2`,
//! `leadshine/dh116s`. No `_`, no upper case, exactly one `/`. 64 bytes is
//! the descriptor's `model` field.
//!
//! Ids published before the grammar that fall outside it are in [`ALIASES`],
//! each mapped to the id that replaces it. [`parse`] accepts an alias and
//! returns the id it maps to; [`validate`] does not. The aliases are accepted
//! for one major release of the SDK and then removed.
//!
//! The one derivation is [`module_name`]: the Python module path of the model
//! under a package that holds one module per maker and model, such as
//! manipulation-kit's `end_effectors`. A provider id is not derived: it
//! names a provider release, which may drive several models, and the
//! manifest's `models[]` holds that mapping. A recording's robot type is not
//! derived here either; the recorder and the dataset tooling decide it from
//! the model id.
//!
//! The accept and refuse cases are files under `tests/fixtures/`, which the
//! Python module `python/d1_ee_model_id.py` is held to as well.

use std::fmt;

/// The longest model id, in bytes: the descriptor's `model` field.
pub const MAX_LEN: usize = 64;

/// Ids outside the grammar that are still accepted by [`parse`], each with
/// the id that replaces it: `(alias, canonical)`.
pub const ALIASES: &[(&str, &str)] = &[
    // The stock gripper's two hardware revisions, published by the provider
    // d1-firmware.end-effector.damiao.custom before the grammar.
    ("damiao-v1.1", "damiao/v1-1"),
    ("damiao-v1.2", "damiao/v1-2"),
    // ROBOTERA XHAND1 Lite as manipulation-kit and dexhand-driver spelled it
    // before the grammar; the provider has announced robotera/xhand1-lite.
    ("robotera/xhand1_lite", "robotera/xhand1-lite"),
];

/// Why a string is not a model id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelIdError {
    id: String,
    why: &'static str,
}

impl ModelIdError {
    fn new(id: &str, why: &'static str) -> Self {
        Self {
            id: id.to_owned(),
            why,
        }
    }
}

impl fmt::Display for ModelIdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "end-effector model id {:?} {}; the form is <maker>/<model>, each segment [a-z0-9][a-z0-9-]*",
            self.id, self.why
        )
    }
}

impl std::error::Error for ModelIdError {}

/// A model id in the grammar.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ModelId {
    id: String,
    slash: usize,
    alias: Option<&'static str>,
}

impl ModelId {
    /// The id, `<maker>/<model>`.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.id
    }

    /// The maker segment.
    #[must_use]
    pub fn maker(&self) -> &str {
        &self.id[..self.slash]
    }

    /// The model segment.
    #[must_use]
    pub fn model(&self) -> &str {
        &self.id[self.slash + 1..]
    }

    /// The alias this id was parsed from, when it was one.
    #[must_use]
    pub fn alias(&self) -> Option<&'static str> {
        self.alias
    }

    /// The module path of the model: the two segments joined by `.`, each
    /// `-` replaced by `_` (`robotera/xhand1-lite` → `robotera.xhand1_lite`).
    #[must_use]
    pub fn module_name(&self) -> String {
        format!("{}.{}", self.maker(), self.model()).replace('-', "_")
    }
}

impl fmt::Display for ModelId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.id)
    }
}

fn segment_ok(segment: &str) -> bool {
    let mut bytes = segment.bytes();
    matches!(bytes.next(), Some(b'a'..=b'z' | b'0'..=b'9'))
        && bytes.all(|b| matches!(b, b'a'..=b'z' | b'0'..=b'9' | b'-'))
}

/// Check `id` against the grammar. An alias is refused.
///
/// # Errors
///
/// [`ModelIdError`] when `id` is empty, longer than [`MAX_LEN`], has other
/// than exactly one `/`, or a segment that is empty, starts with `-`, or
/// holds a character outside `a-z`, `0-9` and `-`.
pub fn validate(id: &str) -> Result<(), ModelIdError> {
    strict(id).map(|_| ())
}

fn strict(id: &str) -> Result<usize, ModelIdError> {
    if id.is_empty() || id.len() > MAX_LEN {
        return Err(ModelIdError::new(id, "must be 1 to 64 bytes"));
    }
    let Some(slash) = id.find('/') else {
        return Err(ModelIdError::new(id, "has no '/'"));
    };
    let (maker, model) = (&id[..slash], &id[slash + 1..]);
    if model.contains('/') {
        return Err(ModelIdError::new(id, "has more than one '/'"));
    }
    if !segment_ok(maker) || !segment_ok(model) {
        return Err(ModelIdError::new(
            id,
            "has a segment that is empty, starts with '-', or holds a character outside a-z 0-9 -",
        ));
    }
    Ok(slash)
}

/// Parse `id`: an id in the grammar, or an alias of [`ALIASES`], which
/// yields the id it maps to.
///
/// # Errors
///
/// [`ModelIdError`] when `id` is neither.
pub fn parse(id: &str) -> Result<ModelId, ModelIdError> {
    let (canonical, alias) = match ALIASES.iter().find(|(old, _)| *old == id) {
        Some((old, new)) => (*new, Some(*old)),
        None => (id, None),
    };
    let slash = strict(canonical)?;
    Ok(ModelId {
        id: canonical.to_owned(),
        slash,
        alias,
    })
}

/// The module path of the model `id` names (an alias is resolved first):
/// `robotera/xhand1-lite` → `robotera.xhand1_lite`.
///
/// # Errors
///
/// [`ModelIdError`] when `id` is neither an id in the grammar nor an alias.
pub fn module_name(id: &str) -> Result<String, ModelIdError> {
    parse(id).map(|id| id.module_name())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_parts_of_an_id() {
        let id = parse("robotera/xhand1-lite").unwrap();
        assert_eq!(id.maker(), "robotera");
        assert_eq!(id.model(), "xhand1-lite");
        assert_eq!(id.alias(), None);
        assert_eq!(id.to_string(), "robotera/xhand1-lite");
    }

    #[test]
    fn an_alias_resolves_and_remembers_its_spelling() {
        let id = parse("damiao-v1.1").unwrap();
        assert_eq!(id.as_str(), "damiao/v1-1");
        assert_eq!(id.alias(), Some("damiao-v1.1"));
        assert!(validate("damiao-v1.1").is_err());
    }

    #[test]
    fn every_alias_maps_to_an_id_in_the_grammar_and_is_not_one() {
        for (old, new) in ALIASES {
            assert!(validate(old).is_err(), "{old} is in the grammar");
            assert!(validate(new).is_ok(), "{new} is not in the grammar");
        }
    }

    #[test]
    fn the_error_names_the_id() {
        let error = validate("Robotera/X").unwrap_err();
        assert!(error.to_string().contains("\"Robotera/X\""), "{error}");
    }
}
