//! `cargo xtask math-api [--print]`: the public API of `crates/math` and `crates/geom` is frozen
//! (architecture audit c13, 7.6 and 7.3c). Those two crates are where copies of the kernel's maths
//! land (a catch-up added 17 modules, +9.5k lines, to `crates/math` in one merge), and the
//! per-crate app-geometry count moves with its baseline, so it cannot hold them.
//!
//! [`LIST`] names every public item of the two crates, one a line: `<path>:<scope> <reason>`, the
//! scope being the inline modules, the impl type and the item joined by `::` (a `pub fn`,
//! `struct`, `enum`, `trait`, `type`, `const`, `static` or inline `mod`, or a `pub` method of an
//! inherent impl; test code is left out). The check fails
//! - on a public item [`LIST`] does not name: a new module or item needs a line saying why scx
//!   cannot serve it, `scx has no equivalent: PF<row>`, with the scx row that will add it;
//! - an item scx's coordinator ruled app-only (no scx row will add it) may instead say
//!   `app-only, no scx row: <ruling>` ([`APP_ONLY`]), the ruling naming main's PR (`#<digits>`)
//!   and who ruled;
//! - an item scx has already, by a path of its own, may say `scx has it: <scx path>; the port moves
//!   to it, APP-<row>` ([`SCX_HAS_IT`]) until the port calls scx there, followed by `: <how scx's
//!   acts differently>` where it does. Those lines are counted
//!   apart and there are exactly [`SCX_HAS`] of them: a new item never gets this reason (call scx),
//!   and whoever moves one lowers the number in the same change;
//! - on a line whose reason is none of those nor the seed's ([`SEED_REASON`]), or on more seed lines
//!   than the seed had ([`SEEDED`]): today's items were listed once, and the seed only shrinks;
//! - on a listed item that is gone: remove its line in the same change.

use std::collections::BTreeMap;
use std::path::Path;

use syn::visit::{self, Visit};

use crate::mesh_decisions::{module_files, relative, test_only, type_name};

pub const LIST: &str = "xtask/math-api.txt";
/// The crates whose public API is frozen.
pub const CRATES: &[&str] = &["crates/math/src/lib.rs", "crates/geom/src/lib.rs"];
/// The reason of the lines seeded from the tree at catch-up c13.
pub const SEED_REASON: &str = "seeded 2026-12-18 (c13)";
/// The reason of an item scx's coordinator ruled app-only: no scx row will add it. The rest of the
/// reason cites the ruling and main's PR (`#<digits>`).
pub const APP_ONLY: &str = "app-only, no scx row: ";
/// The start of the reason of an item scx has already: its path there and the port's row for the
/// move follow.
pub const SCX_HAS_IT: &str = "scx has it: ";
/// How many lines say [`SCX_HAS_IT`]. It only goes down, with each item the port moves to scx.
pub const SCX_HAS: usize = 90;
/// How many lines the seed had: seed lines can only go.
pub const SEEDED: usize = 1174;

/// The public items of `source`, `<scope>` with its line.
pub fn public_items(source: &str) -> Result<Vec<(String, usize)>, String> {
    struct Items {
        scope: Vec<String>,
        out: Vec<(String, usize)>,
    }
    impl Items {
        fn add(&mut self, vis: &syn::Visibility, attrs: &[syn::Attribute], ident: &syn::Ident) {
            if matches!(vis, syn::Visibility::Public(_)) && !test_only(attrs) {
                let mut s = self.scope.clone();
                s.push(ident.to_string());
                self.out.push((s.join("::"), ident.span().start().line));
            }
        }
    }
    impl<'ast> Visit<'ast> for Items {
        fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
            if test_only(&i.attrs) {
                return;
            }
            if i.content.is_some() {
                self.add(&i.vis, &i.attrs, &i.ident);
                self.scope.push(i.ident.to_string());
                visit::visit_item_mod(self, i);
                self.scope.pop();
            }
        }
        fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
            self.add(&i.vis, &i.attrs, &i.sig.ident);
        }
        fn visit_item_struct(&mut self, i: &'ast syn::ItemStruct) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_enum(&mut self, i: &'ast syn::ItemEnum) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_trait(&mut self, i: &'ast syn::ItemTrait) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_type(&mut self, i: &'ast syn::ItemType) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_const(&mut self, i: &'ast syn::ItemConst) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_static(&mut self, i: &'ast syn::ItemStatic) {
            self.add(&i.vis, &i.attrs, &i.ident);
        }
        fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
            // A trait impl's methods are the trait's API, not the crate's.
            if i.trait_.is_some() || test_only(&i.attrs) {
                return;
            }
            self.scope.push(type_name(&i.self_ty));
            for item in &i.items {
                match item {
                    syn::ImplItem::Fn(f) => self.add(&f.vis, &f.attrs, &f.sig.ident),
                    syn::ImplItem::Const(c) => self.add(&c.vis, &c.attrs, &c.ident),
                    _ => {}
                }
            }
            self.scope.pop();
        }
        // Items inside a function body are not public API.
        fn visit_block(&mut self, _: &'ast syn::Block) {}
    }
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let mut v = Items { scope: Vec::new(), out: Vec::new() };
    v.visit_file(&ast);
    Ok(v.out)
}

/// Every public item of [`CRATES`] under `root`: `<path>:<scope>` with its line.
fn scan(root: &Path) -> Result<BTreeMap<String, usize>, String> {
    let mut files = Vec::new();
    for lib in CRATES {
        module_files(&root.join(lib), true, &mut files)?;
    }
    files.sort();
    files.dedup();
    let mut out = BTreeMap::new();
    for path in files {
        let rel = relative(root, &path);
        let source = std::fs::read_to_string(&path).map_err(|e| format!("{rel}: {e}"))?;
        for (scope, line) in public_items(&source).map_err(|e| format!("{rel}: {e}"))? {
            out.entry(format!("{rel}:{scope}")).or_insert(line);
        }
    }
    Ok(out)
}

/// Whether a reason names the scx row that will add the item: `scx has no equivalent: PF<digits>`.
fn names_a_row(reason: &str) -> bool {
    reason.split("scx has no equivalent: PF").skip(1).any(|rest| rest.starts_with(|c: char| c.is_ascii_digit()))
}

/// Whether a reason is an app-only ruling ([`APP_ONLY`]) that names main's PR: `#<digits>`.
fn app_only_ruling(reason: &str) -> bool {
    reason.strip_prefix(APP_ONLY).is_some_and(|rest| rest.split('#').skip(1).any(|pr| pr.starts_with(|c: char| c.is_ascii_digit())))
}

/// Whether a reason names what scx has ([`SCX_HAS_IT`]): an scx path of two names or more
/// (`scx_num::line::nearest_on_run`) and the port's row for the move, `APP-<digits>`, then `: ` and
/// how scx's acts differently, where it does.
fn names_scx_path(reason: &str) -> bool {
    let Some((path, row)) = reason.strip_prefix(SCX_HAS_IT).and_then(|rest| rest.split_once("; the port moves to it, APP-")) else {
        return false;
    };
    let mut names = path.split("::");
    let name = |n: &str| n.starts_with(|c: char| c.is_ascii_alphabetic()) && n.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    let krate = names.next().and_then(|n| n.strip_prefix("scx_")).is_some_and(name);
    let rest: Vec<&str> = names.collect();
    let (row, how) = row.split_once(": ").map_or((row, None), |(row, how)| (row, Some(how)));
    krate
        && !rest.is_empty()
        && rest.into_iter().all(name)
        && !row.is_empty()
        && row.chars().all(|c| c.is_ascii_digit())
        && how.is_none_or(|how| !how.trim().is_empty())
}

fn grade(list: &str, found: &BTreeMap<String, usize>, seeded: usize, scx_has: usize) -> Result<String, String> {
    let listed = crate::kernel_cases::known_failing(list).map_err(|e| format!("{LIST}: {e}"))?;
    let mut errors = Vec::new();
    let seeds = listed.iter().filter(|(_, r)| *r == SEED_REASON).count();
    if seeds > seeded {
        errors.push(format!(
            "{LIST}: {seeds} lines give the seed's reason, more than the seed's {seeded}: a new item needs `scx has no equivalent: PF<row>`"
        ));
    }
    let has = listed.iter().filter(|(_, r)| names_scx_path(r)).count();
    if has > scx_has {
        errors.push(format!("{LIST}: {has} lines say `{SCX_HAS_IT}…`, {scx_has} allowed: a new item never gets this reason, call scx instead"));
    } else if has < scx_has {
        errors.push(format!("{LIST}: {has} lines say `{SCX_HAS_IT}…`, {scx_has} before: lower SCX_HAS in xtask/src/math_api.rs to {has}"));
    }
    for (site, reason) in &listed {
        if *reason != SEED_REASON && !names_a_row(reason) && !app_only_ruling(reason) && !names_scx_path(reason) {
            errors.push(format!(
                "{LIST}: `{site}`: the reason must be `scx has no equivalent: PF<row>` (the scx row that will add it), or `{APP_ONLY}<ruling naming main's #PR>`"
            ));
        }
        if !found.contains_key(*site) {
            errors.push(format!("{LIST}: `{site}` is gone; remove its line"));
        }
    }
    for (site, line) in found {
        if !listed.iter().any(|(s, _)| s == site) {
            let (file, scope) = site.split_once(':').unwrap_or((site, site));
            errors.push(format!(
                "NEW API: {file}:{line} `{scope}` is a new public item of a frozen maths crate: call scx (one maths \
                 library), or list it in {LIST} with `scx has no equivalent: PF<row>`"
            ));
        }
    }
    if errors.is_empty() {
        Ok(format!(
            "math-api: {} public items of crates/math and crates/geom, {seeds} from the seed, {has} that scx has and the port still moves to; no new ones",
            listed.len()
        ))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

/// `cargo xtask math-api [--print]`: `--print` writes today's items with the seed's reason.
pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    let print = match args {
        [] => false,
        ["--print"] => true,
        _ => return Err("usage: cargo xtask math-api [--print]".into()),
    };
    let found = scan(root)?;
    if print {
        for site in found.keys() {
            println!("{site} {SEED_REASON}");
        }
        return Ok(());
    }
    let list = std::fs::read_to_string(root.join(LIST)).map_err(|e| format!("{LIST}: {e}"))?;
    println!("{}", grade(&list, &found, SEEDED, SCX_HAS)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(src: &str) -> BTreeMap<String, usize> {
        public_items(src).unwrap().into_iter().map(|(s, l)| (format!("crates/math/src/symmetry.rs:{s}"), l)).collect()
    }

    #[test]
    fn public_items_are_found() {
        let items: Vec<String> = public_items(
            "pub struct MirrorPlane; struct Hidden; pub fn a() { pub fn inner() {} }\n\
             impl MirrorPlane { pub fn reflect(&self) {} fn private(&self) {} }\n\
             impl Clone for MirrorPlane { fn clone(&self) -> Self { Self } }\n\
             pub mod m { pub const K: f64 = 1.0; }\n\
             #[cfg(test)] mod tests { pub fn t() {} }",
        )
        .unwrap()
        .into_iter()
        .map(|(s, _)| s)
        .collect();
        assert_eq!(items, ["MirrorPlane", "a", "MirrorPlane::reflect", "m", "m::K"]);
    }

    /// c13 added `crates/math/src/symmetry.rs` (`MirrorPlane`) to crates/math: against the list
    /// before it, every item is new API and fails; with a row reason it passes.
    #[test]
    fn a_new_module_in_crates_math_fails() {
        let c13 = found("pub struct MirrorPlane;\nimpl MirrorPlane { pub fn reflect(&self, p: Vec3) -> Vec3 { p } }");
        let e = grade("", &c13, 0, 0).unwrap_err();
        assert!(e.contains("NEW API: crates/math/src/symmetry.rs:2 `MirrorPlane::reflect`"), "{e}");
        assert!(e.contains("`MirrorPlane` is a new public item"), "{e}");
        let ok = "crates/math/src/symmetry.rs:MirrorPlane scx has no equivalent: PF5433\n\
                  crates/math/src/symmetry.rs:MirrorPlane::reflect scx has no equivalent: PF5433\n";
        assert!(grade(ok, &c13, 0, 0).is_ok());
    }

    #[test]
    fn reasons_and_the_seed_are_checked() {
        let one = found("pub fn a() {}");
        let e = grade("crates/math/src/symmetry.rs:a copied from cad-geom\n", &one, 0, 0).unwrap_err();
        assert!(e.contains("the reason must be `scx has no equivalent: PF<row>`"), "{e}");
        assert!(!names_a_row("scx has no equivalent: PFxxxx"));
        assert!(app_only_ruling("app-only, no scx row: #33071 is app-only (scx ruling)"));
        assert!(!app_only_ruling("app-only, no scx row: the coordinator said so"));
        assert!(!app_only_ruling("app-only #33071"));
        let ruled = "crates/math/src/symmetry.rs:a app-only, no scx row: #33071 is app-only (scx ruling)\n";
        assert!(grade(ruled, &one, 0, 0).is_ok());
        let seed = format!("crates/math/src/symmetry.rs:a {SEED_REASON}\n");
        assert!(grade(&seed, &one, 1, 0).is_ok());
        let e = grade(&seed, &one, 0, 0).unwrap_err();
        assert!(e.contains("more than the seed's 0"), "{e}");
        let e = grade(&seed, &found(""), 1, 0).unwrap_err();
        assert!(e.contains("`crates/math/src/symmetry.rs:a` is gone"), "{e}");
    }

    /// A line that says scx has the item names a path in scx and the port's row, and there are as many
    /// as the number says: one more is a new item that should call scx, one fewer lowers the number.
    #[test]
    fn what_scx_has_is_named_by_its_path_and_counted_apart() {
        let has = "scx has it: scx_num::line::nearest_on_run; the port moves to it, APP-291";
        assert!(names_scx_path(has));
        assert!(names_scx_path("scx has it: scx_surface::Sphere::closest; the port moves to it, APP-1"));
        assert!(names_scx_path("scx has it: scx_num::line::nearest_on_run; the port moves to it, APP-291: None for a line of no length"));
        for wrong in [
            "scx has it: scx_num::line::nearest_on_run; the port moves to it, APP-291: ",
            "scx has it: scx_num::line::nearest_on_run; the port moves to it, APP-291 soon",
            "scx has it: the line module; the port moves to it, APP-291",
            "scx has it: scx_num; the port moves to it, APP-291",
            "scx has it: scx_num::; the port moves to it, APP-291",
            "scx has it: crate::line::nearest; the port moves to it, APP-291",
            "scx has it: scx_num::line::nearest_on_run; the port moves to it, APP-",
            "scx has it: scx_num::line::nearest_on_run",
        ] {
            assert!(!names_scx_path(wrong), "{wrong}");
        }
        let two = found("pub fn a() {} pub fn b() {}");
        let line = |n: &str| format!("crates/math/src/symmetry.rs:{n} {has}\n");
        let both = line("a") + &line("b");
        let ok = grade(&both, &two, 0, 2).unwrap();
        assert!(ok.contains("2 that scx has"), "{ok}");
        let e = grade(&both, &two, 0, 1).unwrap_err();
        assert!(e.contains("2 lines say `scx has it: …`, 1 allowed"), "{e}");
        let e = grade(&both, &two, 0, 3).unwrap_err();
        assert!(e.contains("lower SCX_HAS in xtask/src/math_api.rs to 2"), "{e}");
    }

    /// Today's crates/math and crates/geom add no public item beyond the list.
    #[test]
    fn the_workspace_adds_no_maths_api() {
        run(Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap(), &[]).unwrap();
    }
}
