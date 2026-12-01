//! The end-effector profile `omakase.ee_profile.v1`: what one end-effector
//! model is beyond what its provider's descriptor announces. A provider
//! package ships one per model it drives, at
//! `share/omakase/ee-profiles/<maker>/<model>.json` ([`install_path`]), and
//! d1-firmwared serves the profile of the model a side's provider announced
//! as `profile` in `GET /v1/end_effectors/{side}`.
//!
//! A profile is checked in two passes, both by [`EeProfile::parse`]:
//!
//! 1. the JSON Schema committed as `schema/omakase.ee_profile.v1.schema.json`
//!    ([`PROFILE_SCHEMA_JSON`]);
//! 2. the rules a JSON Schema cannot state: the model id is in the grammar
//!    (`d1fw-ee-model-id`, an alias refused), joint names are distinct, a
//!    `range` retarget has one row per joint in joint order and names no
//!    channel twice in a row, and a description maps joints of the profile
//!    onto distinct URDF joints.
//!
//! [`EeProfile::check_descriptor`] holds a profile to what the provider
//! announced: the same model (the descriptor's alias resolves to it), the
//! same joints in the same order, a tool equal to the descriptor's when the
//! descriptor declares one, and every retarget output inside the joint's
//! limits. [`EeProfile::check_manifest`] holds it to the provider's manifest:
//! the model is listed, and each joint's closing direction agrees with the
//! `open` and `closed` postures.

use std::collections::{BTreeMap, HashSet};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::{DescriptorView, Invalid, Problem, ProviderManifest};

/// The document type a profile carries in `schema`.
pub const PROFILE_SCHEMA_ID: &str = "omakase.ee_profile.v1";

/// The JSON Schema of [`PROFILE_SCHEMA_ID`], as committed in this
/// repository's `schema/`.
pub const PROFILE_SCHEMA_JSON: &str =
    include_str!("../../../schema/omakase.ee_profile.v1.schema.json");

/// The directory, under an installation prefix, that holds profiles: one
/// file per model at `<maker>/<model>.json`.
pub const PROFILE_DIR: &str = "share/omakase/ee-profiles";

/// How far apart two tool values may be and still be the same value: the
/// descriptor carries `f64`s that went through a fixed-layout message.
const TOOL_TOLERANCE: f64 = 1e-9;

/// The path of `model`'s profile under an installation prefix
/// (`share/omakase/ee-profiles/robotera/xhand1-lite.json`); `None` for a
/// string outside the model id grammar.
#[must_use]
pub fn install_path(model: &str) -> Option<String> {
    d1fw_ee_model_id::validate(model).ok()?;
    Some(format!("{PROFILE_DIR}/{model}.json"))
}

/// One profile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EeProfile {
    /// [`PROFILE_SCHEMA_ID`].
    pub schema: String,
    /// The model id, `<maker>/<model>`.
    pub model: String,
    /// The model as a person knows it, by language tag; `en` is present.
    pub display_name: BTreeMap<String, String>,
    /// One line of what the model is for, by language tag.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub purpose: Option<BTreeMap<String, String>>,
    /// The tool as registered on the arm: required, as every model a profile
    /// describes is mounted on the arm, which carries its weight; a value not
    /// yet measured is a placeholder named in `unmeasured`.
    pub tool: ProfileTool,
    /// The tip connector's mode the model asks for on the flange bus.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_connector: Option<String>,
    /// One entry per descriptor joint, in descriptor order.
    pub joints: Vec<ProfileJoint>,
    /// How a glove pose drives the joints.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retarget: Option<Retarget>,
    /// What draws the model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<Description>,
}

/// `tool`, in the descriptor's field names and units.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileTool {
    /// Kilograms.
    pub mass_kg: f64,
    /// Millimetres, XYZ.
    pub com_mm: [f64; 3],
    /// Millimetres, XYZ.
    pub tcp_xyz_mm: [f64; 3],
    /// Degrees, roll/pitch/yaw; absent is zeros.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tcp_rpy_deg: Option<[f64; 3]>,
    /// kg·m², `Ixx, Ixy, Ixz, Iyy, Iyz, Izz`; absent is zeros.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<[f64; 6]>,
    /// The fields whose values are placeholders.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unmeasured: Vec<String>,
}

/// One entry of `joints`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileJoint {
    /// The descriptor joint's name.
    pub name: String,
    /// `jaw`, `<finger>.<motion>` or `other`.
    pub role: String,
    /// `min` or `max`; `None` for a joint closing does not move.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub closes_toward: Option<Limit>,
    /// Descriptor unit per second.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_speed_per_s: Option<f64>,
}

/// A limit of a joint's descriptor range.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Limit {
    /// `min`.
    Min,
    /// `max`.
    Max,
}

impl Limit {
    /// `min` or `max`, as the document spells it.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Min => "min",
            Self::Max => "max",
        }
    }
}

/// `retarget`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase", deny_unknown_fields)]
pub enum Retarget {
    /// One row per joint: a weighted mean of glove channels scaled from
    /// `open` to `closed`, or a held value.
    Range {
        /// The rows, in joint order.
        joints: Vec<RetargetRow>,
    },
    /// manipulation-kit holds code for the model, found by its id.
    Kit,
}

/// One row of a `range` retarget.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum RetargetRow {
    /// A joint that follows its sources.
    Follow {
        /// The joint.
        joint: String,
        /// The channels and their weights.
        sources: Vec<Source>,
        /// The output at flexion 0, in the joint's unit.
        open: f64,
        /// The output at flexion 1, in the joint's unit.
        closed: f64,
    },
    /// A joint held at one value.
    Hold {
        /// The joint.
        joint: String,
        /// The value, in the joint's unit.
        hold: f64,
    },
}

impl RetargetRow {
    /// The joint the row drives.
    #[must_use]
    pub fn joint(&self) -> &str {
        match self {
            Self::Follow { joint, .. } | Self::Hold { joint, .. } => joint,
        }
    }

    /// The outputs the row can command: `open` and `closed`, or the held
    /// value.
    fn outputs(&self) -> Vec<(&'static str, f64)> {
        match self {
            Self::Follow { open, closed, .. } => vec![("open", *open), ("closed", *closed)],
            Self::Hold { hold, .. } => vec![("hold", *hold)],
        }
    }
}

/// One source of a retarget row.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    /// The glove channel (a flexion, 0 open to 1 closed).
    pub channel: String,
    /// Its weight, positive.
    pub weight: f64,
}

/// `description`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Description {
    /// The manipulation-kit description module id.
    pub module: String,
    /// Descriptor joint → URDF joint taking its value unchanged.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub joints: BTreeMap<String, String>,
}

/// The committed profile schema, parsed.
///
/// # Panics
///
/// Never for the committed file: a test holds it to be JSON and a usable
/// draft 2020-12 schema.
#[must_use]
pub fn profile_schema() -> Value {
    serde_json::from_str(PROFILE_SCHEMA_JSON).expect("the committed profile schema is JSON")
}

fn schema_problems(value: &Value) -> Vec<Problem> {
    let validator = jsonschema::draft202012::new(&profile_schema())
        .expect("the committed profile schema compiles");
    validator
        .iter_errors(value)
        .map(|error| Problem::new(error.instance_path().to_string(), error.to_string()))
        .collect()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= TOOL_TOLERANCE
}

fn all_close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| close(*x, *y))
}

impl EeProfile {
    /// Read and check a profile's JSON text.
    ///
    /// # Errors
    ///
    /// [`Invalid`] with every problem found: the JSON, the schema, then the
    /// rules (the rules run only on a document the schema accepts).
    pub fn parse(text: &str) -> Result<Self, Invalid> {
        let value: Value = serde_json::from_str(text)
            .map_err(|error| Invalid::one("", format!("not JSON: {error}")))?;
        Self::from_value(&value)
    }

    /// Check a profile already read as JSON.
    ///
    /// # Errors
    ///
    /// As [`Self::parse`].
    pub fn from_value(value: &Value) -> Result<Self, Invalid> {
        let problems = schema_problems(value);
        if !problems.is_empty() {
            return Err(Invalid(problems));
        }
        let profile: Self = serde_json::from_value(value.clone())
            .map_err(|error| Invalid::one("", format!("does not deserialize: {error}")))?;
        let problems = profile.rule_problems();
        if problems.is_empty() {
            Ok(profile)
        } else {
            Err(Invalid(problems))
        }
    }

    /// The profile as pretty-printed JSON.
    ///
    /// # Panics
    ///
    /// Never: every field serializes.
    #[must_use]
    pub fn to_json_pretty(&self) -> String {
        serde_json::to_string_pretty(self).expect("a profile serializes")
    }

    /// The rules the JSON Schema cannot state.
    fn rule_problems(&self) -> Vec<Problem> {
        let mut problems = Vec::new();
        if let Err(error) = d1fw_ee_model_id::validate(&self.model) {
            problems.push(Problem::new("/model", error.to_string()));
        }
        let mut names = HashSet::new();
        for (index, joint) in self.joints.iter().enumerate() {
            if !names.insert(joint.name.as_str()) {
                problems.push(Problem::new(
                    format!("/joints/{index}/name"),
                    format!("joint {:?} is listed twice", joint.name),
                ));
            }
        }
        if let Some(Retarget::Range { joints: rows }) = &self.retarget {
            let order: Vec<&str> = self
                .joints
                .iter()
                .map(|joint| joint.name.as_str())
                .collect();
            let named: Vec<&str> = rows.iter().map(RetargetRow::joint).collect();
            if named != order {
                problems.push(Problem::new(
                    "/retarget/joints",
                    format!(
                        "the rows name {named:?}; a range retarget has one row per joint, in \
                         joint order: {order:?}"
                    ),
                ));
            }
            for (index, row) in rows.iter().enumerate() {
                if let RetargetRow::Follow { sources, .. } = row {
                    let mut seen = HashSet::new();
                    for source in sources {
                        if !seen.insert(source.channel.as_str()) {
                            problems.push(Problem::new(
                                format!("/retarget/joints/{index}/sources"),
                                format!("the channel {:?} is a source twice", source.channel),
                            ));
                        }
                    }
                }
            }
        }
        if let Some(description) = &self.description {
            let mut targets = HashSet::new();
            for (joint, urdf) in &description.joints {
                if !names.contains(joint.as_str()) {
                    problems.push(Problem::new(
                        format!("/description/joints/{joint}"),
                        format!("{joint:?} is not a joint of the profile"),
                    ));
                }
                if !targets.insert(urdf.as_str()) {
                    problems.push(Problem::new(
                        format!("/description/joints/{joint}"),
                        format!("the URDF joint {urdf:?} takes two joints' values"),
                    ));
                }
            }
        }
        problems
    }

    /// Hold the profile to a provider's announced descriptor.
    ///
    /// The descriptor is the one the provider announces with its built-in
    /// configuration, as a conformance run accepts it: a robot's fit may
    /// configure a measured tool in place of the model's.
    ///
    /// # Errors
    ///
    /// [`Invalid`] naming each disagreement.
    pub fn check_descriptor(&self, descriptor: &DescriptorView) -> Result<(), Invalid> {
        let mut problems = Vec::new();
        match d1fw_ee_model_id::parse(&descriptor.model) {
            Ok(id) if id.as_str() == self.model => {}
            Ok(id) => problems.push(Problem::new(
                "/model",
                format!(
                    "{:?}, the descriptor's model is {:?}{}",
                    self.model,
                    descriptor.model,
                    id.alias()
                        .map_or_else(String::new, |_| format!(" (an alias of {:?})", id.as_str()))
                ),
            )),
            Err(error) => problems.push(Problem::new("descriptor", error.to_string())),
        }
        let profile: Vec<&str> = self
            .joints
            .iter()
            .map(|joint| joint.name.as_str())
            .collect();
        let announced: Vec<&str> = descriptor
            .joints
            .iter()
            .map(|joint| joint.name.as_str())
            .collect();
        if profile != announced {
            problems.push(Problem::new(
                "/joints",
                format!(
                    "{} joints {profile:?}; the descriptor declares {} joints {announced:?} \
                     (the same names in the same order)",
                    profile.len(),
                    announced.len()
                ),
            ));
        }
        if let Some(declared) = &descriptor.tool {
            let tool = &self.tool;
            let rpy = tool.tcp_rpy_deg.unwrap_or_default();
            let inertia = tool.inertia.unwrap_or_default();
            for (field, ours, theirs) in [
                (
                    "mass_kg",
                    std::slice::from_ref(&tool.mass_kg),
                    std::slice::from_ref(&declared.mass_kg),
                ),
                ("com_mm", &tool.com_mm[..], &declared.com_mm[..]),
                ("tcp_xyz_mm", &tool.tcp_xyz_mm[..], &declared.tcp_xyz_mm[..]),
                ("tcp_rpy_deg", &rpy[..], &declared.tcp_rpy_deg[..]),
                ("inertia", &inertia[..], &declared.inertia[..]),
            ] {
                if !all_close(ours, theirs) {
                    problems.push(Problem::new(
                        format!("/tool/{field}"),
                        format!("{ours:?}, the descriptor's tool declares {theirs:?}"),
                    ));
                }
            }
        }
        if let Some(Retarget::Range { joints: rows }) = &self.retarget {
            for (index, row) in rows.iter().enumerate() {
                let Some(joint) = descriptor
                    .joints
                    .iter()
                    .find(|joint| joint.name == row.joint())
                else {
                    continue;
                };
                for (name, value) in row.outputs() {
                    if !(joint.min..=joint.max).contains(&value) {
                        problems.push(Problem::new(
                            format!("/retarget/joints/{index}/{name}"),
                            format!(
                                "{value} is outside the joint {}'s limits [{}, {}]",
                                joint.name, joint.min, joint.max
                            ),
                        ));
                    }
                }
            }
        }
        if problems.is_empty() {
            Ok(())
        } else {
            Err(Invalid(problems))
        }
    }

    /// Hold the profile to its provider's manifest: the model is listed, and
    /// each joint's closing direction agrees with the `open` and `closed`
    /// postures where the two differ for that joint.
    ///
    /// # Errors
    ///
    /// [`Invalid`] naming each disagreement.
    pub fn check_manifest(&self, manifest: &ProviderManifest) -> Result<(), Invalid> {
        let Some((index, model)) = manifest.models.iter().enumerate().find(|(_, entry)| {
            d1fw_ee_model_id::parse(&entry.model).is_ok_and(|id| id.as_str() == self.model)
        }) else {
            let listed: Vec<&str> = manifest
                .models
                .iter()
                .map(|entry| entry.model.as_str())
                .collect();
            return Err(Invalid::one(
                "/model",
                format!(
                    "{:?} is not a model of the manifest (listed: {listed:?})",
                    self.model
                ),
            ));
        };
        let mut problems = Vec::new();
        if model.joints != self.joints.len() {
            problems.push(Problem::new(
                "/joints",
                format!(
                    "{} joints; the manifest's models/{index} declares {}",
                    self.joints.len(),
                    model.joints
                ),
            ));
        }
        if let (Some(open), Some(closed)) =
            (model.postures.get("open"), model.postures.get("closed"))
        {
            for (at, ((joint, open), closed)) in
                self.joints.iter().zip(open).zip(closed).enumerate()
            {
                let toward = if closed > open {
                    Some(Limit::Max)
                } else if closed < open {
                    Some(Limit::Min)
                } else {
                    None
                };
                if let (Some(declared), Some(toward)) = (joint.closes_toward, toward)
                    && declared != toward
                {
                    problems.push(Problem::new(
                        format!("/joints/{at}/closes_toward"),
                        format!(
                            "{:?}, but the manifest's closed posture ({closed}) lies toward the \
                             {} of its open posture ({open})",
                            declared.as_str(),
                            toward.as_str()
                        ),
                    ));
                }
            }
        }
        if problems.is_empty() {
            Ok(())
        } else {
            Err(Invalid(problems))
        }
    }
}
