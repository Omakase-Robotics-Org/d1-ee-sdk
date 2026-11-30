//! The profile `omakase.ee_profile.v1`: the committed schema, the accepted
//! and refused documents under `fixtures/profile/` (shared with readers in
//! other languages: a `schema-*` case is refused by the JSON Schema alone, a
//! `rule-*` case only by the rules), and the checks against a descriptor
//! and a manifest.

use std::path::Path;

use d1fw_ee_manifest::{
    DescriptorView, EeProfile, PROFILE_SCHEMA_JSON, ProviderManifest, install_path, profile_schema,
};
use serde_json::{Value, json};

const AG_PROFILE: &str = include_str!("fixtures/profile/accepted/ag-100-100.json");
const AG_DESCRIPTOR: &str = include_str!("fixtures/d1-ee-dh-ag100100.descriptor.json");
const AG_MANIFEST: &str = include_str!("fixtures/d1-ee-dh-ag100100.manifest.json");
const XHAND_PROFILE: &str = include_str!("fixtures/profile/accepted/xhand1-lite.json");
const XHAND_DESCRIPTOR: &str = include_str!("fixtures/published/xhand1-lite.descriptor.json");
const XHAND_MANIFEST: &str =
    include_str!("fixtures/published/d1-firmware.end-effector.robotera.xhandlite-0.2.0.json");
const DAMIAO_DESCRIPTOR: &str = include_str!("fixtures/published/damiao-v1.1.descriptor.json");
const DAMIAO_MANIFEST: &str =
    include_str!("fixtures/published/d1-firmware.end-effector.damiao.custom-0.2.0.json");
const TEMPLATE_PROFILE: &str = include_str!("../../../template/ee-profile.json");
const TEMPLATE_MANIFEST: &str = include_str!("../../../template/manifest.json");

fn json(text: &str) -> Value {
    serde_json::from_str(text).expect("JSON")
}

fn descriptor(text: &str) -> DescriptorView {
    DescriptorView::from_json(&json(text)).expect("a descriptor")
}

fn manifest(text: &str) -> ProviderManifest {
    ProviderManifest::parse(text).expect("a valid manifest")
}

fn profile(value: &Value) -> EeProfile {
    EeProfile::from_value(value).expect("a valid profile")
}

/// The documents of one fixture directory, by file name.
fn cases(dir: &str) -> Vec<(String, Value)> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/profile")
        .join(dir);
    let mut cases: Vec<(String, Value)> = std::fs::read_dir(&dir)
        .expect("the fixture directory")
        .map(|entry| {
            let path = entry.expect("an entry").path();
            let text = std::fs::read_to_string(&path).expect("read");
            (
                path.file_name()
                    .expect("a name")
                    .to_string_lossy()
                    .into_owned(),
                json(&text),
            )
        })
        .collect();
    cases.sort_by(|a, b| a.0.cmp(&b.0));
    assert!(!cases.is_empty(), "no case under {}", dir.display());
    cases
}

/// The problems of a profile, as `at: message` lines.
fn problems_of(value: &Value) -> Vec<String> {
    match EeProfile::from_value(value) {
        Ok(_) => panic!("accepted: {value}"),
        Err(invalid) => invalid.0.iter().map(ToString::to_string).collect(),
    }
}

#[test]
fn the_committed_schema_is_a_draft_2020_12_schema() {
    let schema = profile_schema();
    jsonschema::draft202012::meta::validate(&schema).expect("a draft 2020-12 schema");
    assert_eq!(
        schema["properties"]["schema"]["const"],
        "omakase.ee_profile.v1"
    );
    assert!(PROFILE_SCHEMA_JSON.ends_with('\n'));
}

#[test]
fn every_accepted_case_is_valid() {
    for (name, value) in cases("accepted") {
        if let Err(invalid) = EeProfile::from_value(&value) {
            panic!("{name}: {invalid}");
        }
    }
}

#[test]
fn every_refused_case_is_refused_by_the_schema_or_by_the_rules_as_its_name_says() {
    let validator = jsonschema::draft202012::new(&profile_schema()).expect("the schema compiles");
    for (name, value) in cases("refused") {
        let problems = problems_of(&value);
        assert!(!problems.is_empty(), "{name}");
        let by_schema = !validator.is_valid(&value);
        match name.split('-').next() {
            Some("schema") => assert!(by_schema, "{name} passes the schema"),
            Some("rule") => assert!(!by_schema, "{name} fails the schema: {problems:#?}"),
            _ => panic!("{name} is neither a schema- nor a rule- case"),
        }
    }
}

#[test]
fn the_ag_profile_agrees_with_its_descriptor_and_manifest() {
    let ag = profile(&json(AG_PROFILE));
    ag.check_descriptor(&descriptor(AG_DESCRIPTOR))
        .expect("the descriptor agrees");
    ag.check_manifest(&manifest(AG_MANIFEST))
        .expect("the manifest agrees");
}

#[test]
fn the_xhand1_lite_profile_agrees_with_its_published_descriptor_and_manifest() {
    let xhand = profile(&json(XHAND_PROFILE));
    let announced = descriptor(XHAND_DESCRIPTOR);
    assert!(announced.tool.is_some(), "the fixture declares a tool");
    xhand
        .check_descriptor(&announced)
        .expect("the descriptor agrees");
    xhand
        .check_manifest(&manifest(XHAND_MANIFEST))
        .expect("the manifest agrees");
}

#[test]
fn the_templates_profile_agrees_with_the_templates_manifest() {
    let template = profile(&json(TEMPLATE_PROFILE));
    template
        .check_manifest(&manifest(TEMPLATE_MANIFEST))
        .expect("the manifest agrees");
}

#[test]
fn a_descriptor_alias_resolves_to_the_profiles_model() {
    let mut value = json(AG_PROFILE);
    value["model"] = json!("damiao/v1-1");
    value["display_name"] = json!({"en": "Stock gripper V1.1"});
    value["tool"] = json!({"mass_kg": 1.5, "com_mm": [0, 0, 68], "tcp_xyz_mm": [0, 0, 129]});
    value["joints"][0]["closes_toward"] = json!("min");
    value
        .as_object_mut()
        .expect("an object")
        .remove("tip_connector");
    value
        .as_object_mut()
        .expect("an object")
        .remove("description");
    let stock = profile(&value);
    stock
        .check_descriptor(&descriptor(DAMIAO_DESCRIPTOR))
        .expect("damiao-v1.1 is an alias of damiao/v1-1");
    stock
        .check_manifest(&manifest(DAMIAO_MANIFEST))
        .expect("the manifest lists damiao-v1.1");

    value["model"] = json!("damiao/v1-2");
    let other = profile(&value);
    let problems = other
        .check_descriptor(&descriptor(DAMIAO_DESCRIPTOR))
        .expect_err("damiao-v1.1 is not damiao/v1-2");
    assert!(
        problems.to_string().contains("an alias of \"damiao/v1-1\""),
        "{problems}"
    );
}

#[test]
fn the_descriptor_check_names_each_disagreement() {
    let xhand = json(XHAND_PROFILE);
    let announced = descriptor(XHAND_DESCRIPTOR);
    let disagreement = |edit: &dyn Fn(&mut Value)| -> String {
        let mut value = xhand.clone();
        edit(&mut value);
        profile(&value)
            .check_descriptor(&announced)
            .expect_err("a disagreement")
            .to_string()
    };

    let text = disagreement(&|v| v["model"] = json!("robotera/xhand1"));
    assert!(text.starts_with("/model:"), "{text}");

    let text = disagreement(&|v| {
        v["joints"][2]["name"] = json!("index_j2");
        v["retarget"]["joints"][2]["joint"] = json!("index_j2");
    });
    assert!(text.contains("the same names in the same order"), "{text}");

    let text = disagreement(&|v| v["tool"]["mass_kg"] = json!(0.9));
    assert!(text.starts_with("/tool/mass_kg:"), "{text}");

    let text = disagreement(&|v| v["tool"]["tcp_rpy_deg"] = json!([0, 0, 90]));
    assert!(text.starts_with("/tool/tcp_rpy_deg:"), "{text}");

    let text = disagreement(&|v| v["retarget"]["joints"][2]["closed"] = json!(1.6));
    assert!(
        text.starts_with("/retarget/joints/2/closed: 1.6 is outside the joint index_j1's limits"),
        "{text}"
    );

    // A descriptor with no tool takes any profile tool; a profile with no
    // tool takes any descriptor's.
    let mut value = xhand.clone();
    value.as_object_mut().expect("an object").remove("tool");
    profile(&value)
        .check_descriptor(&announced)
        .expect("no tool to compare");
}

#[test]
fn a_held_joint_is_inside_its_limits() {
    let mut value = json(XHAND_PROFILE);
    value["retarget"]["joints"][1] = json!({"joint": "thumb_rota1", "hold": 0.2});
    profile(&value)
        .check_descriptor(&descriptor(XHAND_DESCRIPTOR))
        .expect("a hold inside the limits");
    value["retarget"]["joints"][1] = json!({"joint": "thumb_rota1", "hold": 2.0});
    let text = profile(&value)
        .check_descriptor(&descriptor(XHAND_DESCRIPTOR))
        .expect_err("a hold outside the limits")
        .to_string();
    assert!(text.starts_with("/retarget/joints/1/hold:"), "{text}");
}

#[test]
fn the_manifest_check_holds_the_model_the_joint_count_and_the_closing_direction() {
    let ag = json(AG_PROFILE);
    let listed = manifest(AG_MANIFEST);

    let mut value = ag.clone();
    value["joints"][0]["closes_toward"] = json!("max");
    let text = profile(&value)
        .check_manifest(&listed)
        .expect_err("the closed posture lies toward min")
        .to_string();
    assert!(
        text.starts_with("/joints/0/closes_toward: \"max\", but the manifest's closed posture"),
        "{text}"
    );

    let mut value = ag.clone();
    value["model"] = json!("acme/g1");
    let text = profile(&value)
        .check_manifest(&listed)
        .expect_err("not listed")
        .to_string();
    assert!(text.contains("is not a model of the manifest"), "{text}");

    let mut value = ag;
    value["joints"][0]
        .as_object_mut()
        .expect("an object")
        .remove("closes_toward");
    profile(&value)
        .check_manifest(&listed)
        .expect("a joint closing does not move takes no direction");
}

#[test]
fn a_profile_installs_by_its_model_id() {
    assert_eq!(
        install_path("robotera/xhand1-lite").as_deref(),
        Some("share/omakase/ee-profiles/robotera/xhand1-lite.json")
    );
    assert_eq!(install_path("damiao-v1.1"), None);
    assert_eq!(install_path("../etc/passwd"), None);
}

#[test]
fn a_profile_round_trips() {
    for text in [AG_PROFILE, XHAND_PROFILE, TEMPLATE_PROFILE] {
        let parsed = profile(&json(text));
        let again = EeProfile::parse(&parsed.to_json_pretty()).expect("valid again");
        assert_eq!(again, parsed);
    }
}
