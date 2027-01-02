//! scx's crates as this workspace builds them: from crates.io, or from a checkout under
//! `[patch.crates-io]` while an scx change is tried before it is published.
//!
//! - [`folders`]: where each one's source is, for the checks that read scx's source.
//! - [`lock_check`], part of `cargo xtask layers`: one copy of each crate in `Cargo.lock`, all from
//!   one place, and no patch that cargo left out (it does so with only a warning when the versions
//!   don't fit, and the build is then on the published scx).
//! - [`patch`], `cargo xtask scx-patch <checkout>` and `--off`: writes that block and takes it out.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

/// The first line of the block [`patch`] writes, up to the version the requirements had before it.
const BLOCK_START: &str = "# scx from a checkout (`cargo xtask scx-patch --off` takes this out; never merge it). Before: =";
/// Its last line.
const BLOCK_END: &str = "# scx-patch ends.";

/// The folder each scx crate this workspace builds is read from, as cargo resolves `Cargo.lock`.
pub fn folders(root: &Path) -> Result<BTreeMap<String, PathBuf>, String> {
    let mut c = crate::cargo();
    c.current_dir(root).args(["metadata", "--format-version", "1", "--locked"]);
    let out = c.output().map_err(|e| format!("cargo metadata: {e}"))?;
    if !out.status.success() {
        return Err(format!("cargo metadata failed:\n{}", String::from_utf8_lossy(&out.stderr)));
    }
    let meta: serde_json::Value = serde_json::from_slice(&out.stdout).map_err(|e| format!("cargo metadata: bad JSON: {e}"))?;
    let packages = meta["packages"].as_array().ok_or("cargo metadata: no packages")?;
    Ok(packages
        .iter()
        .filter_map(|p| Some((p["name"].as_str()?, Path::new(p["manifest_path"].as_str()?).parent()?)))
        .filter(|(name, _)| name.starts_with("scx-"))
        .map(|(name, dir)| (name.to_string(), dir.to_path_buf()))
        .collect())
}

/// The scx commit the crates were made from: what a published package names itself
/// (`.cargo_vcs_info.json`), or the checkout's `HEAD`. Empty where neither says.
pub fn commit(folder: &Path) -> String {
    let named = std::fs::read_to_string(folder.join(".cargo_vcs_info.json"))
        .ok()
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok()?["git"]["sha1"].as_str().map(str::to_string));
    let commit = named.unwrap_or_else(|| {
        let out = std::process::Command::new("git").arg("-C").arg(folder).args(["rev-parse", "HEAD"]).output();
        out.ok().filter(|o| o.status.success()).map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).unwrap_or_default()
    });
    if commit.len() == 40 && commit.bytes().all(|b| b.is_ascii_hexdigit()) { commit } else { String::new() }
}

fn table(text: &str, file: &str) -> Result<toml::Table, String> {
    text.parse().map_err(|e| format!("{file}: {e}"))
}

fn scx_names(value: Option<&toml::Value>) -> BTreeSet<&str> {
    value.and_then(toml::Value::as_table).into_iter().flat_map(|t| t.keys()).map(String::as_str).filter(|n| n.starts_with("scx-")).collect()
}

/// What is wrong with the scx crates in `Cargo.lock` (`lock`), given the root `Cargo.toml` (`manifest`).
pub fn lock_check(lock: &str, manifest: &str) -> Result<Vec<String>, String> {
    let (lock, manifest) = (table(lock, "Cargo.lock")?, table(manifest, "Cargo.toml")?);
    let list = |v: Option<&toml::Value>| -> Vec<(String, String, Option<String>)> {
        let text = |p: &toml::Value, key: &str| p.get(key).and_then(toml::Value::as_str).map(str::to_string);
        v.and_then(toml::Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|p| Some((text(p, "name")?, text(p, "version")?, text(p, "source"))))
            .filter(|(name, _, _)| name.starts_with("scx-"))
            .collect()
    };
    let packages = list(lock.get("package"));
    let patched = scx_names(manifest.get("patch").and_then(|p| p.get("crates-io")));
    let mut errors = Vec::new();
    if packages.is_empty() {
        errors.push("Cargo.lock names no scx crate: which scx this builds on can't be checked".to_string());
    }
    let mut copies: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    for (name, version, source) in &packages {
        copies.entry(name).or_default().push(format!("{version} from {}", source.as_deref().unwrap_or("a folder")));
    }
    for (name, of) in copies.iter().filter(|(_, of)| of.len() > 1) {
        errors.push(format!(
            "Cargo.lock has {} copies of {name} ({}): their types don't fit each other, and there must be one",
            of.len(),
            of.join("; ")
        ));
    }
    let mut unused: BTreeSet<String> = list(lock.get("patch").and_then(|p| p.get("unused"))).into_iter().map(|(name, _, _)| name).collect();
    unused.extend(
        patched.iter().filter(|p| !packages.iter().any(|(name, _, source)| name == *p && !from_registry(source.as_deref()))).map(|p| p.to_string()),
    );
    for name in &unused {
        errors.push(format!(
            "[patch.crates-io] gives {name}, and cargo doesn't use it: the build is on the published one. The checkout's version must fit the \
             requirement in Cargo.toml (`cargo xtask scx-patch <checkout>` sets both)"
        ));
    }
    if !patched.is_empty() {
        for (name, version, _) in packages.iter().filter(|(name, _, source)| from_registry(source.as_deref()) && !unused.contains(name)) {
            errors.push(format!(
                "{name} {version} is the published one while other scx crates are patched: patch every one (`cargo xtask scx-patch <checkout>`)"
            ));
        }
    }
    Ok(errors)
}

fn from_registry(source: Option<&str>) -> bool {
    source.is_some_and(|s| s.starts_with("registry+") || s.starts_with("sparse+"))
}

/// [`lock_check`] of the workspace at `root`.
pub fn check(root: &Path) -> Result<Vec<String>, String> {
    let read = |file: &str| std::fs::read_to_string(root.join(file)).map_err(|e| format!("{file}: {e}"));
    lock_check(&read("Cargo.lock")?, &read("Cargo.toml")?)
}

/// The crates of the checkout's `crates` folder that `names` and what they build with need, each with
/// its version.
fn closure(crates: &Path, names: &BTreeSet<&str>) -> Result<BTreeMap<String, String>, String> {
    let read = |path: PathBuf| -> Result<toml::Table, String> {
        let file = path.display().to_string();
        table(&std::fs::read_to_string(&path).map_err(|e| format!("{file}: {e}"))?, &file)
    };
    let workspace = read(crates.join("../Cargo.toml"))?;
    let shared = workspace.get("workspace").and_then(|w| w.get("package")).and_then(|p| p.get("version")).and_then(toml::Value::as_str);
    let mut todo: Vec<String> = names.iter().map(|n| n.to_string()).collect();
    let mut out = BTreeMap::new();
    while let Some(name) = todo.pop() {
        if out.contains_key(&name) {
            continue;
        }
        let manifest = read(crates.join(&name).join("Cargo.toml"))?;
        let version = manifest.get("package").and_then(|p| p.get("version")).and_then(|v| v.as_str().or(shared));
        let version = version.ok_or_else(|| format!("{name}: its manifest gives no version"))?.to_string();
        for kind in ["dependencies", "build-dependencies"] {
            let deps = manifest.get(kind).and_then(toml::Value::as_table);
            let needed = |d: &toml::Value| d.get("optional").and_then(toml::Value::as_bool) != Some(true);
            todo.extend(deps.into_iter().flatten().filter(|(n, d)| n.starts_with("scx-") && needed(d)).map(|(n, _)| n.clone()));
        }
        out.insert(name, version);
    }
    Ok(out)
}

/// `manifest` without the block [`patched`] wrote, its scx requirements as they were before.
fn unpatched(manifest: &str) -> Result<String, String> {
    let Some(start) = manifest.find(BLOCK_START) else { return Ok(manifest.to_string()) };
    let end = manifest[start..].find(BLOCK_END).ok_or("Cargo.toml: the scx-patch block has no last line")? + start + BLOCK_END.len();
    let before = manifest[start + BLOCK_START.len()..].lines().next().unwrap_or_default().to_string();
    let rest = format!("{}{}", &manifest[..start], manifest[end..].strip_prefix('\n').unwrap_or(&manifest[end..]));
    Ok(required(&rest, |_| Some(before.clone())))
}

/// `manifest` with each `scx-... = "=<version>"` line's version as `version` gives it.
fn required(manifest: &str, version: impl Fn(&str) -> Option<String>) -> String {
    let line = |l: &str| {
        let (name, _) = l.split_once(" = \"=").filter(|(n, v)| n.starts_with("scx-") && v.ends_with('"'))?;
        Some(format!("{name} = \"={}\"", version(name)?))
    };
    let mut out: String = manifest.lines().map(|l| line(l).unwrap_or_else(|| l.to_string()) + "\n").collect();
    if !manifest.ends_with('\n') {
        out.pop();
    }
    out
}

/// `manifest` on the crates in `crates` (each with its version), read from `folder`.
fn patched(manifest: &str, folder: &str, crates: &BTreeMap<String, String>) -> Result<String, String> {
    let manifest = unpatched(manifest)?;
    let parsed = table(&manifest, "Cargo.toml")?;
    let deps = parsed.get("workspace").and_then(|w| w.get("dependencies")).and_then(toml::Value::as_table);
    let before: BTreeSet<&str> =
        deps.into_iter().flatten().filter(|(n, _)| n.starts_with("scx-")).filter_map(|(_, v)| v.as_str()?.strip_prefix('=')).collect();
    let [before] = before.into_iter().collect::<Vec<_>>()[..] else {
        return Err("Cargo.toml: the scx crates are not all required at one exact version (\"=x.y.z\")".into());
    };
    let header = "[patch.crates-io]\n";
    let at = manifest.find(header).ok_or("Cargo.toml: no [patch.crates-io]")? + header.len();
    let entries: String = crates.keys().map(|name| format!("{name} = {{ path = \"{folder}/{name}\" }}\n")).collect();
    let text = format!("{}{BLOCK_START}{before}\n{entries}{BLOCK_END}\n{}", &manifest[..at], &manifest[at..]);
    Ok(required(&text, |name| crates.get(name).cloned()))
}

/// `cargo xtask scx-patch <checkout>` or `--off`: `Cargo.toml` on that checkout, or on the published
/// scx again, and `Cargo.lock` resolved for it. Both files are put back when cargo doesn't take it.
pub fn patch(root: &Path, args: &[&str]) -> Result<(), String> {
    let [arg] = args else { return Err("usage: cargo xtask scx-patch <scx checkout> | --off".into()) };
    let read = |file: &str| std::fs::read_to_string(root.join(file)).map_err(|e| format!("{file}: {e}"));
    let write = |file: &str, text: &str| std::fs::write(root.join(file), text).map_err(|e| format!("{file}: {e}"));
    let (manifest, lock) = (read("Cargo.toml")?, read("Cargo.lock")?);
    let text = if *arg == "--off" {
        if !manifest.contains(BLOCK_START) {
            return Err("Cargo.toml has no scx-patch block".into());
        }
        unpatched(&manifest)?
    } else {
        let parsed = table(&manifest, "Cargo.toml")?;
        let names = scx_names(parsed.get("workspace").and_then(|w| w.get("dependencies")));
        let folder = format!("{}/crates", arg.replace('\\', "/").trim_end_matches('/'));
        patched(&manifest, &folder, &closure(&root.join(&folder), &names)?)?
    };
    write("Cargo.toml", &text)?;
    let resolve = || -> Result<(), String> {
        let mut c = crate::cargo();
        c.current_dir(root).args(["metadata", "--format-version", "1"]);
        let out = c.output().map_err(|e| format!("cargo metadata: {e}"))?;
        if !out.status.success() {
            return Err(format!("cargo can't resolve it:\n{}", String::from_utf8_lossy(&out.stderr)));
        }
        let errors = check(root)?;
        if errors.is_empty() { Ok(()) } else { Err(errors.join("\n")) }
    };
    if let Err(why) = resolve() {
        write("Cargo.toml", &manifest)?;
        write("Cargo.lock", &lock)?;
        return Err(format!("{why}\nCargo.toml and Cargo.lock are as they were."));
    }
    println!("scx-patch: {}", if *arg == "--off" { "on the published scx again".to_string() } else { format!("every scx crate is from {arg}") });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const REGISTRY: &str = "registry+https://github.com/rust-lang/crates.io-index";
    const MANIFEST: &str = "[workspace.dependencies]\nserde = \"1\"\nscx-num = \"=0.1.0\"\nscx-brep = \"=0.1.0\"\n\n[patch.crates-io]\negui = { path = \"vendor/egui\" }\n";

    fn lock(packages: &[(&str, &str, bool)], unused: &[&str]) -> String {
        let source = |on: bool| if on { format!("source = \"{REGISTRY}\"\nchecksum = \"00\"\n") } else { String::new() };
        let package = |(n, v, on): &(&str, &str, bool)| format!("[[package]]\nname = \"{n}\"\nversion = \"{v}\"\n{}\n", source(*on));
        let mut out: String = packages.iter().map(package).collect();
        unused.iter().for_each(|n| out.push_str(&format!("[[patch.unused]]\nname = \"{n}\"\nversion = \"0.3.0\"\n\n")));
        out
    }

    fn crates(version: &str) -> BTreeMap<String, String> {
        ["scx-base", "scx-brep", "scx-num"].map(|n| (n.to_string(), version.to_string())).into()
    }

    #[test]
    fn one_published_copy_of_each_crate_passes() {
        let ok = lock(&[("scx-num", "0.1.0", true), ("scx-brep", "0.1.0", true), ("serde", "1.0.0", true), ("serde", "2.0.0", true)], &["egui"]);
        assert_eq!(lock_check(&ok, MANIFEST).unwrap(), Vec::<String>::new(), "only scx's crates are this check's");
        assert!(lock_check("", MANIFEST).unwrap()[0].contains("no scx crate"), "nothing to check is not a pass");
    }

    #[test]
    fn two_copies_of_an_scx_crate_are_refused() {
        for second in [("scx-num", "0.3.0", true), ("scx-num", "0.1.0", false)] {
            let errors = lock_check(&lock(&[("scx-num", "0.1.0", true), second, ("scx-brep", "0.1.0", true)], &[]), MANIFEST).unwrap();
            assert!(errors.len() == 1 && errors[0].contains("2 copies of scx-num"), "{errors:?}");
        }
    }

    /// cargo leaves a patch out with only a warning when its version doesn't fit; here that fails,
    /// whether the lock file says so itself or still names the published crate.
    #[test]
    fn a_patch_cargo_does_not_use_is_refused() {
        let on = patched(MANIFEST, "../scx/crates", &crates("0.1.0")).unwrap();
        let all = |registry: bool| [("scx-num", "0.1.0", registry), ("scx-brep", "0.1.0", registry), ("scx-base", "0.1.0", registry)];
        assert_eq!(lock_check(&lock(&all(false), &[]), &on).unwrap(), Vec::<String>::new());
        assert_eq!(lock_check(&lock(&all(true), &["scx-num", "scx-brep", "scx-base"]), &on).unwrap().len(), 3);
        assert_eq!(lock_check(&lock(&all(true), &[]), &on).unwrap().len(), 3);
        // A few patched, the others published: two copies of the same types.
        let mut some = all(false);
        some[1].2 = true;
        let few = on.replace("scx-brep = { path = \"../scx/crates/scx-brep\" }\n", "");
        let errors = lock_check(&lock(&some, &[]), &few).unwrap();
        assert!(errors.len() == 1 && errors[0].contains("scx-brep 0.1.0 is the published one"), "{errors:?}");
    }

    #[test]
    fn the_block_goes_in_once_and_comes_out_whole() {
        let on = patched(MANIFEST, "../scx/crates", &crates("0.4.0")).unwrap();
        assert!(on.contains("scx-num = \"=0.4.0\"") && on.contains("scx-base = { path = \"../scx/crates/scx-base\" }"), "{on}");
        assert!(on.contains("serde = \"1\"") && on.parse::<toml::Table>().is_ok(), "{on}");
        assert_eq!(patched(&on, "../scx/crates", &crates("0.4.0")).unwrap(), on, "again changes nothing");
        assert_eq!(unpatched(&on).unwrap(), MANIFEST);
        assert!(patched(&MANIFEST.replace("scx-num = \"=0.1.0\"", "scx-num = \"=0.2.0\""), "x", &crates("0.4.0")).is_err(), "one version for all");
    }
}
