//! The shared fixtures under `tests/fixtures/`: the Python module
//! `python/d1_ee_model_id.py` is held to the same files.

use d1fw_ee_model_id::{ALIASES, module_name, parse, validate};

fn cases(name: &str) -> Vec<(String, String)> {
    let path = format!("{}/tests/fixtures/{name}", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    text.lines()
        .filter(|line| !line.starts_with('#'))
        .map(|line| {
            // The first word, then everything after the first space (a bare
            // word is a case with an empty value).
            let (head, rest) = line.split_once(' ').unwrap_or((line, ""));
            (head.to_owned(), rest.to_owned())
        })
        .collect()
}

#[test]
fn validate_gives_every_verdict_of_model_id_txt() {
    let cases = cases("model-id.txt");
    assert!(cases.len() > 40, "{} cases", cases.len());
    for (verdict, id) in cases {
        match verdict.as_str() {
            "accept" => assert!(validate(&id).is_ok(), "{id:?} refused"),
            "refuse" => assert!(validate(&id).is_err(), "{id:?} accepted"),
            other => panic!("unknown verdict {other:?}"),
        }
    }
}

#[test]
fn parse_accepts_every_accepted_id_unchanged() {
    for (verdict, id) in cases("model-id.txt") {
        if verdict == "accept" {
            let parsed = parse(&id).unwrap();
            assert_eq!(parsed.as_str(), id);
            assert_eq!(parsed.alias(), None);
        } else if !ALIASES.iter().any(|(old, _)| *old == id) {
            assert!(parse(&id).is_err(), "{id:?} parsed");
        }
    }
}

#[test]
fn the_alias_table_equals_aliases_txt_and_each_alias_parses_to_its_id() {
    let fixture = cases("aliases.txt");
    let table: Vec<(String, String)> = ALIASES
        .iter()
        .map(|(old, new)| ((*old).to_owned(), (*new).to_owned()))
        .collect();
    assert_eq!(table, fixture);
    for (old, new) in fixture {
        let parsed = parse(&old).unwrap();
        assert_eq!(parsed.as_str(), new);
        assert_eq!(parsed.alias(), Some(old.as_str()));
    }
}

#[test]
fn module_name_gives_every_case_of_module_name_txt() {
    let cases = cases("module-name.txt");
    assert!(cases.len() > 10, "{} cases", cases.len());
    for (left, right) in cases {
        if left == "refuse" {
            assert!(module_name(&right).is_err(), "{right:?} accepted");
        } else {
            assert_eq!(module_name(&left).unwrap(), right, "{left}");
        }
    }
}
