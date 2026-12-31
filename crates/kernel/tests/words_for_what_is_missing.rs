//! What the kernel doesn't do is "not supported yet" (decision 303): no message, log, reply or
//! error type of ours calls it by the word the port to scx once had for it.

use std::path::{Path, PathBuf};

fn sources(dir: &Path, into: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n != "target") {
                sources(&path, into);
            }
        } else if path.extension().is_some_and(|e| e == "rs" || e == "toml" || e == "json") {
            into.push(path);
        }
    }
}

#[test]
fn nothing_of_ours_calls_a_missing_feature_a_matter_of_the_port() {
    // In pieces, so that this file doesn't hold the words itself.
    let words = [["un", "ported"].concat(), ["not ", "ported"].concat()];
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut files = Vec::new();
    for dir in ["crates", "apps", "assets/locales"] {
        sources(&root.join(dir), &mut files);
    }
    assert!(files.len() > 500, "only {} files read", files.len());
    let mut found = Vec::new();
    for file in &files {
        let text = std::fs::read_to_string(file).unwrap();
        for (n, line) in text.lines().enumerate() {
            let low = line.to_lowercase();
            if words.iter().any(|w| low.contains(w)) {
                found.push(format!("{}:{}: {}", file.strip_prefix(&root).unwrap().display(), n + 1, line.trim()));
            }
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}
