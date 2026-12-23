//! Keeps `docs/RIDERS.md` complete.

use std::{fs, path::Path};

/// All library code in a folder, without what is only for tests and docs.
fn code(folder: &Path) -> String {
    let mut code = String::new();
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            code += &self::code(&path);
        } else {
            let text = fs::read_to_string(&path).unwrap();
            let text = text.split("#[cfg(test)]").next().unwrap();
            let text = text.split("#[cfg(all(test").next().unwrap();
            let lines = text.lines().map(str::trim);
            for line in lines.filter(|line| !line.starts_with("//")) {
                code += line;
                code += " ";
            }
        }
    }
    code
}

/// The types that have `part` of a rider, such as `Source`.
fn types_with<'a>(code: &'a str, part: &str) -> Vec<&'a str> {
    let headers = code.split("impl").skip(1);
    let headers = headers.map(|header| header.split('{').next().unwrap());
    let mut found: Vec<_> = headers
        .filter_map(|header| {
            let (left, right) = header.rsplit_once(" for ")?;
            let name = left.rsplit_once(part)?;
            // Not a bound such as `S: Source`.
            let whole = name.0.ends_with(' ') && (name.1.is_empty() || name.1.starts_with('<'));
            let right = right.trim_start_matches(['&', ' ']);
            let right = right.trim_start_matches("'static ");
            let end = right.find(|c: char| !c.is_alphanumeric());
            whole.then_some(&right[..end.unwrap_or(right.len())])
        })
        .filter(|name| !name.is_empty())
        .collect();
    found.sort_unstable();
    found.dedup();
    found
}

#[test]
fn every_part_of_a_rider_is_in_the_guide() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let guide = fs::read_to_string(root.join("docs/RIDERS.md")).unwrap();
    let code = code(&root.join("src"));
    // These have another name in the guide, because nobody writes theirs.
    let known = |name: &str| match name {
        "BroadcastRx" | "BroadcastTx" => "`Broadcast`".into(),
        "LatestRx" | "LatestTx" => "`Latest`".into(),
        "QueueRx" | "QueueTx" => "`Queue`".into(),
        "RideFn" => "`ride_fn(f)`".into(),
        "Map" => "`map(f)`".into(),
        "Then" => "`a.then(b)`".into(),
        "SureThreshold" => "`when_sure`".into(),
        "Watching" => "`.watched(".into(),
        name => name.to_owned(),
    };
    for (part, least) in [("Source", 13), ("Ride", 18), ("Sink", 8)] {
        let types = types_with(&code, part);
        // If the search breaks, it must not find that all is well.
        assert!(types.len() >= least, "{part}: only {types:?}");
        for name in types {
            let known: String = known(name);
            assert!(
                guide.contains(&known),
                "docs/RIDERS.md does not explain {name}, a {part}"
            );
        }
    }
}
