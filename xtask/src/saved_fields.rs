//! `cargo xtask saved-fields [--print]`: every field of a saved design has the change that brought it.
//!
//! A program that reads a design drops a field it doesn't know, and the next save loses it. What keeps
//! the field is the name of its format change in the design (`format_pending`): a program that doesn't
//! know the name says that the design is newer and keeps what it doesn't read. A field added without a
//! change file has no such guard, and is lost in silence.
//!
//! [`LIST`] holds the saved fields, one a line, `<Type>.<field> <change>` (`<Type>.<Variant>` and
//! `<Type>.<Variant>.<field>` in an enum). The change is a file's name in `format/pending` or
//! `format/v<N>` of the design or the drawing, or [`BEFORE`] for a field older than this list. The
//! check fails on a field that isn't listed, on a listed one that is gone, and on a change with no
//! file. `--print` writes the list as it is now, with `?` for the change of a new field.
//!
//! The saved types are those the [`ROOTS`] name, in their fields, in the fields of the types they
//! name, and in a `Serialize` or `Deserialize` written by hand. They are found by their name alone: of
//! several types of one name all those serde reads or writes are listed, under the one name. Only the
//! crate of the design and those it is built on are looked at: a type of any other can't be in it.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use syn::visit::{self, Visit};

use crate::app_geometry::app_crates_in;
use crate::mesh_decisions::{module_files, test_only};

/// The saved fields and their changes.
const LIST: &str = "xtask/saved-fields.txt";

/// What a design file is made of: the design, its drawings and the bodies an import keeps.
const ROOTS: [&str; 3] = ["Document", "Drawing", "ImportRecords"];

/// The package that holds the design.
const DESIGN: &str = "solidcraft-doc";

/// The change of a field that is older than the list.
const BEFORE: &str = "before";

/// Where the changes are.
const FORMATS: [&str; 2] = ["crates/doc/src/format", "crates/doc/src/drawing/format"];

/// The types of one name in one file.
#[derive(Default)]
struct Saved {
    fields: BTreeSet<String>,
    names: BTreeSet<String>,
    /// Whether serde reads or writes it.
    serde: bool,
    /// Whether the file defines it, and doesn't only hold its `Serialize` or `Deserialize`.
    defined: bool,
}

/// The types by name and file.
#[derive(Default)]
struct Types {
    of: BTreeMap<String, BTreeMap<String, Saved>>,
    /// The file being read.
    file: String,
}

/// The crate of `file`: its path up to `src`.
fn crate_of(file: &str) -> &str {
    file.split_once("/src/").map_or(file, |(krate, _)| krate)
}

/// Whether a field or variant is never saved.
fn skipped(attrs: &[syn::Attribute]) -> bool {
    let mut skip = false;
    for a in attrs.iter().filter(|a| a.path().is_ident("serde")) {
        // What follows an argument with a value is not read: the error only ends this attribute.
        let _ = a.parse_nested_meta(|m| {
            skip |= m.path.is_ident("skip") || m.path.is_ident("skip_serializing");
            if m.input.peek(syn::Token![=]) {
                m.value()?.parse::<syn::Expr>()?;
            } else if m.input.peek(syn::token::Paren) {
                m.parse_nested_meta(|inner| {
                    if inner.input.peek(syn::Token![=]) {
                        inner.value()?.parse::<syn::Expr>()?;
                    }
                    Ok(())
                })?;
            }
            Ok(())
        });
    }
    skip
}

/// Whether `attrs` derive `Serialize` or `Deserialize`.
fn derived(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().filter(|a| a.path().is_ident("derive")).any(|a| {
        a.parse_args_with(syn::punctuated::Punctuated::<syn::Path, syn::Token![,]>::parse_terminated).is_ok_and(|paths| paths.iter().any(serde_trait))
    })
}

fn serde_trait(path: &syn::Path) -> bool {
    path.segments.last().is_some_and(|s| s.ident == "Serialize" || s.ident == "Deserialize")
}

/// The names in the paths of what is visited.
#[derive(Default)]
struct Names(BTreeSet<String>);

impl<'ast> Visit<'ast> for Names {
    fn visit_path(&mut self, p: &'ast syn::Path) {
        self.0.extend(p.segments.iter().map(|s| s.ident.to_string()));
        visit::visit_path(self, p);
    }
}

impl Types {
    /// The type `name` of the file being read.
    fn here(&mut self, name: &str) -> &mut Saved {
        self.of.entry(name.to_string()).or_default().entry(self.file.clone()).or_default()
    }

    /// Reads the file `name`.
    fn read(&mut self, name: &str, ast: &syn::File) {
        self.file = name.to_string();
        self.visit_file(ast);
    }

    /// A `Serialize` written in another file than its type is the one of the crate's types of that name.
    fn joined(&mut self) {
        for files in self.of.values_mut() {
            let apart: Vec<(String, BTreeSet<String>)> =
                files.iter().filter(|(_, s)| s.serde && !s.defined).map(|(file, s)| (crate_of(file).to_string(), s.names.clone())).collect();
            for (krate, names) in apart {
                for (_, saved) in files.iter_mut().filter(|(file, s)| s.defined && crate_of(file) == krate) {
                    saved.serde = true;
                    saved.names.extend(names.iter().cloned());
                }
            }
        }
    }

    fn fields(&mut self, owner: &str, prefix: &str, fields: &syn::Fields) {
        let saved = self.here(owner);
        saved.defined = true;
        for f in fields.iter().filter(|f| !skipped(&f.attrs) && !test_only(&f.attrs)) {
            let mut names = Names::default();
            names.visit_type(&f.ty);
            saved.names.append(&mut names.0);
            if let Some(name) = &f.ident {
                saved.fields.insert(format!("{prefix}{name}"));
            }
        }
    }

    /// The saved fields: those of the types the roots reach.
    fn reached(&self) -> BTreeSet<String> {
        let mut seen: BTreeSet<&str> = BTreeSet::new();
        let mut next: Vec<&str> = ROOTS.to_vec();
        let mut out = BTreeSet::new();
        while let Some(name) = next.pop() {
            if !seen.insert(name) {
                continue;
            }
            for saved in self.of.get(name).into_iter().flat_map(BTreeMap::values).filter(|s| s.serde) {
                out.extend(saved.fields.iter().map(|f| format!("{name}.{f}")));
                next.extend(saved.names.iter().map(String::as_str));
            }
        }
        out
    }
}

impl<'ast> Visit<'ast> for Types {
    fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
        if !test_only(&i.attrs) {
            visit::visit_item_mod(self, i);
        }
    }

    fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
        if !test_only(&i.attrs) {
            visit::visit_item_fn(self, i);
        }
    }

    fn visit_item_struct(&mut self, i: &'ast syn::ItemStruct) {
        if test_only(&i.attrs) {
            return;
        }
        let name = i.ident.to_string();
        self.fields(&name, "", &i.fields);
        self.here(&name).serde |= derived(&i.attrs);
    }

    fn visit_item_enum(&mut self, i: &'ast syn::ItemEnum) {
        if test_only(&i.attrs) {
            return;
        }
        let name = i.ident.to_string();
        for v in i.variants.iter().filter(|v| !skipped(&v.attrs)) {
            self.fields(&name, &format!("{}.", v.ident), &v.fields);
            self.here(&name).fields.insert(v.ident.to_string());
        }
        self.here(&name).serde |= derived(&i.attrs);
    }

    fn visit_item_type(&mut self, i: &'ast syn::ItemType) {
        let mut names = Names::default();
        names.visit_type(&i.ty);
        let saved = self.here(&i.ident.to_string());
        saved.names.append(&mut names.0);
        saved.serde = true;
        saved.defined = true;
    }

    fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
        if test_only(&i.attrs) {
            return;
        }
        // Written by hand: what it names (the struct it goes through) is saved with the type.
        if let (Some((_, of, _)), syn::Type::Path(ty)) = (&i.trait_, &*i.self_ty)
            && serde_trait(of)
            && let Some(name) = ty.path.segments.last()
        {
            let mut names = Names::default();
            i.items.iter().for_each(|item| names.visit_impl_item(item));
            let saved = self.here(&name.ident.to_string());
            saved.names.append(&mut names.0);
            saved.serde = true;
        }
        visit::visit_item_impl(self, i);
    }
}

/// The folders of the package `name` and of those it is built on, from `cargo metadata --no-deps`.
fn built_on(meta: &serde_json::Value, name: &str) -> BTreeSet<std::path::PathBuf> {
    let packages = || meta["packages"].as_array().into_iter().flatten();
    let folder = |p: &serde_json::Value| p["manifest_path"].as_str().and_then(|m| Path::new(m).parent()).map(Path::to_path_buf);
    let mut next: Vec<std::path::PathBuf> = packages().filter(|p| p["name"] == name).filter_map(folder).collect();
    let mut out = BTreeSet::new();
    while let Some(dir) = next.pop() {
        if let Some(p) = packages().find(|p| folder(p).as_ref() == Some(&dir)) {
            let used = p["dependencies"].as_array().into_iter().flatten().filter(|d| d["kind"].is_null());
            next.extend(used.filter_map(|d| d["path"].as_str()).map(std::path::PathBuf::from).filter(|d| !out.contains(d) && *d != dir));
        }
        out.insert(dir);
    }
    out
}

/// The saved fields of the tree at `root`.
fn saved(root: &Path) -> Result<BTreeSet<String>, String> {
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    let out = std::process::Command::new(cargo)
        .args(["metadata", "--format-version", "1", "--no-deps"])
        .current_dir(root)
        .output()
        .map_err(|e| format!("cargo metadata: {e}"))?;
    if !out.status.success() {
        return Err(format!("cargo metadata failed:\n{}", String::from_utf8_lossy(&out.stderr)));
    }
    let meta: serde_json::Value = serde_json::from_slice(&out.stdout).map_err(|e| format!("cargo metadata: bad JSON: {e}"))?;
    let real = std::fs::canonicalize(root).unwrap_or_else(|_| root.to_path_buf());
    let used = built_on(&meta, DESIGN);
    if used.is_empty() {
        return Err(format!("cargo metadata: no package {DESIGN}"));
    }
    let mut files = Vec::new();
    for krate in
        app_crates_in(&meta, &real)?.into_iter().filter(|k| used.iter().any(|d| std::fs::canonicalize(d).is_ok_and(|d| d == real.join(&k.dir))))
    {
        for r in &krate.roots {
            module_files(&root.join(r), true, &mut files)?;
        }
    }
    let mut types = Types::default();
    for file in files {
        let source = std::fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
        let ast = syn::parse_file(&source).map_err(|e| format!("{}: cannot parse Rust source: {e}", file.display()))?;
        types.read(&file.strip_prefix(root).unwrap_or(&file).to_string_lossy(), &ast);
    }
    types.joined();
    Ok(types.reached())
}

/// The names of the format changes of the tree at `root`.
fn changes(root: &Path) -> Result<BTreeSet<String>, String> {
    let list = |dir: &Path| -> Result<Vec<std::path::PathBuf>, String> {
        let entries = std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        entries.map(|e| e.map(|e| e.path()).map_err(|e| format!("{}: {e}", dir.display()))).collect()
    };
    let mut out = BTreeSet::new();
    for format in FORMATS {
        for dir in list(&root.join(format))?.into_iter().filter(|p| p.is_dir()) {
            for file in list(&dir)?.iter().filter(|p| p.extension().is_some_and(|x| x == "rs")) {
                out.extend(file.file_stem().map(|n| n.to_string_lossy().into_owned()));
            }
        }
    }
    Ok(out)
}

/// The list's fields, each with its change.
fn listed(text: &str) -> Result<BTreeMap<String, String>, String> {
    let mut out = BTreeMap::new();
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        let (field, change) = line.split_once(' ').ok_or_else(|| format!("{LIST}: `{line}` has no change"))?;
        if out.insert(field.to_string(), change.trim().to_string()).is_some() {
            return Err(format!("{LIST}: {field} is listed twice"));
        }
    }
    Ok(out)
}

/// The report, or what is wrong with the list.
fn grade(saved: &BTreeSet<String>, listed: &BTreeMap<String, String>, changes: &BTreeSet<String>) -> Result<String, String> {
    let mut wrong = Vec::new();
    for field in saved.iter().filter(|f| !listed.contains_key(*f)) {
        wrong.push(format!("NOT LISTED: {field} is saved, and no format change is named for it"));
    }
    for (field, change) in listed {
        if !saved.contains(field) {
            wrong.push(format!("GONE: {field} is no longer saved: remove its line"));
        } else if change != BEFORE && !changes.contains(change) {
            wrong.push(format!("NO CHANGE: {field} names `{change}`, and there is no such file in format/pending or format/v<N>"));
        }
    }
    if wrong.is_empty() {
        let named = listed.values().filter(|c| *c != BEFORE).count();
        return Ok(format!("saved-fields: {} saved fields, {named} with the format change that brought them", saved.len()));
    }
    Err(format!(
        "{}\n\nAn older program drops a field it doesn't know, in silence, unless the design names a change it doesn't know either.\n\
         Describe the field in a file in {}/pending (its README says how) and add `<field> <the file's name without .rs>` to {LIST}.",
        wrong.join("\n"),
        FORMATS[0]
    ))
}

pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    let print = match args {
        [] => false,
        ["--print"] => true,
        _ => return Err("usage: cargo xtask saved-fields [--print]".into()),
    };
    let saved = saved(root)?;
    let text = match std::fs::read_to_string(root.join(LIST)) {
        Ok(text) => text,
        Err(e) if print && e.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(e) => return Err(format!("{LIST}: {e}")),
    };
    let listed = listed(&text)?;
    if print {
        for field in &saved {
            println!("{field} {}", listed.get(field).map_or("?", String::as_str));
        }
        return Ok(());
    }
    println!("{}", grade(&saved, &listed, &changes(root)?)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fields_of_files(files: &[(&str, &str)]) -> Vec<String> {
        let mut types = Types::default();
        for (name, source) in files {
            types.read(name, &syn::parse_file(source).unwrap());
        }
        types.joined();
        types.reached().into_iter().collect()
    }

    fn fields_of(source: &str) -> Vec<String> {
        fields_of_files(&[("crates/doc/src/lib.rs", source)])
    }

    /// A working type that only has the name of a saved one is not saved; a `Serialize` in another file
    /// counts for its own crate's type.
    #[test]
    fn types_of_one_name_are_told_apart() {
        let fields = fields_of_files(&[
            ("crates/doc/src/lib.rs", "#[derive(Serialize)] struct Document { band: Band, held: Held }"),
            ("crates/doc/src/band.rs", "#[derive(Serialize)] struct Band { width: f64 }"),
            ("crates/doc/src/eval.rs", "struct Band { worked_out: f64 } struct Held { kept: f64 }"),
            ("crates/doc/src/held_serde.rs", "impl Serialize for Held { fn serialize(&self) {} }"),
            ("crates/kernel/src/held.rs", "struct Held { elsewhere: f64 }"),
        ]);
        assert_eq!(fields, ["Band.width", "Document.band", "Document.held", "Held.kept"]);
    }

    /// The types the design names are saved, through lists, aliases and a hand-written `Serialize`;
    /// a skipped field, a type nobody names, one serde doesn't read and a test's are not.
    #[test]
    fn what_the_design_reaches_is_saved() {
        let source = r#"
            pub struct Document { pub parts: Vec<Part>, #[serde(skip)] pub open: bool, count: Count, plain: Plain }
            impl Serialize for Document { fn serialize(&self) { DocumentWire { name: 1 } } }
            #[derive(Serialize)] struct DocumentWire { name: u32 }
            type Count = Option<Counted>;
            #[derive(serde::Deserialize)] struct Counted { #[serde(default, skip_serializing_if = "Option::is_none", rename = "n")] many: u32 }
            #[derive(Clone, Serialize, Deserialize)] enum Part { Box { width: f64 }, Ball(Ball), #[serde(skip)] Never { x: f64 } }
            #[derive(Serialize)] struct Ball { radius: f64, #[serde(default = "one", skip_serializing)] old: f64 }
            #[derive(Serialize)] struct Nobody { asks: f64 }
            struct Plain { inner: f64 }
            #[cfg(test)] mod tests { #[derive(Serialize)] struct Ball { in_a_test: f64 } }
        "#;
        assert_eq!(
            fields_of(source),
            [
                "Ball.radius",
                "Counted.many",
                "Document.count",
                "Document.parts",
                "Document.plain",
                "DocumentWire.name",
                "Part.Ball",
                "Part.Box",
                "Part.Box.width"
            ]
        );
    }

    #[test]
    fn only_what_the_design_is_built_on_is_read() {
        let package = |name: &str, deps: &[(&str, Option<&str>)]| {
            let deps: Vec<_> = deps.iter().map(|(d, kind)| serde_json::json!({ "path": format!("/w/{d}"), "kind": kind })).collect();
            serde_json::json!({ "name": name, "manifest_path": format!("/w/{name}/Cargo.toml"), "dependencies": deps })
        };
        let meta = serde_json::json!({ "packages": [
            package("design", &[("kernel", None), ("tests", Some("dev"))]),
            package("kernel", &[("maths", None)]),
            package("maths", &[]),
            package("tests", &[]),
            package("app", &[("design", None)]),
        ] });
        let dirs: Vec<String> = built_on(&meta, "design").iter().map(|d| d.display().to_string()).collect();
        assert_eq!(dirs, ["/w/design", "/w/kernel", "/w/maths"]);
    }

    #[test]
    fn a_new_field_needs_the_file_of_its_change() {
        let saved: BTreeSet<String> = ["A.old".to_string(), "A.new".to_string()].into();
        let changes: BTreeSet<String> = ["the-change".to_string()].into();
        let graded = |text: &str| grade(&saved, &listed(text).unwrap(), &changes);
        assert!(graded("# words\nA.old before\nA.new the-change\n").unwrap().contains("2 saved fields, 1 with"));
        assert!(graded("A.old before").unwrap_err().contains("NOT LISTED: A.new"));
        assert!(graded("A.old before\nA.new ?").unwrap_err().contains("NO CHANGE: A.new"));
        assert!(graded("A.old before\nA.new the-change\nA.gone before").unwrap_err().contains("GONE: A.gone"));
        assert!(listed("A.old").is_err());
        assert!(listed("A.old before\nA.old before").is_err());
    }
}
