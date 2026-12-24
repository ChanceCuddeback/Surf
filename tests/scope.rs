//! Keeps control and estimation out of this library. Skeg has these, and Surf moves the data.

use std::{fs, path::Path};

/// All that may be used of skeg: how to talk to its controllers, and two small types.
const INTERFACES: [&str; 7] = [
    "Anytime",
    "Constant",
    "Controller",
    "Either",
    "Elapsed",
    "Policy",
    "Uncertain",
];

/// What the code in a folder uses of skeg, as pairs of a file and a name.
fn used(folder: &Path) -> Vec<(String, String)> {
    let mut found = vec![];
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            found.extend(used(&path));
            continue;
        }
        let text = fs::read_to_string(&path).unwrap();
        let lines = text.lines().map(str::trim);
        let code: String = lines.filter(|line| !line.starts_with("//")).collect();
        for rest in code.split("skeg::").skip(1) {
            // Either a list in braces, or one name.
            let list = rest
                .strip_prefix('{')
                .map(|list| list.split_once('}').unwrap().0);
            for name in list.unwrap_or(rest).split(',') {
                let name = name.trim();
                let end = name.find(|c: char| !c.is_alphanumeric() && c != '_');
                let name = &name[..end.unwrap_or(name.len())];
                if !name.is_empty() {
                    found.push((path.display().to_string(), name.to_owned()));
                }
                if list.is_none() {
                    break;
                }
            }
        }
    }
    found
}

#[test]
fn only_the_interfaces_of_skeg_are_used() {
    let found = used(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src"));
    // If the search breaks, it must not find that all is well.
    for name in INTERFACES {
        assert!(found.iter().any(|(_, used)| used == name), "no {name}?");
    }
    for (file, name) in found {
        assert!(
            INTERFACES.contains(&name.as_str()),
            "{file} uses skeg::{name}. Control and estimation belong into skeg, see AGENTS.md"
        );
    }
}
