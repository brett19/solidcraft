//! Repro files for scx: a test writes the bodies it hands an operation as scx record text, so
//! scx's team can rerun the call on their side. Nothing happens unless `SC_REPRO_DIR` is set.

use crate::Body;

/// Writes each body as `$SC_REPRO_DIR/<name>/<label>.scx.txt`, and `readme` as `README.txt`
/// when given. Each record is read back and written again, and must come out the same.
pub(crate) fn dump(name: &str, bodies: &[(&str, &Body)]) {
    dump_with(name, bodies, None);
}

/// [`dump`] with a README.
pub(crate) fn dump_with(name: &str, bodies: &[(&str, &Body)], readme: Option<&str>) {
    let Some(root) = std::env::var_os("SC_REPRO_DIR") else { return };
    let dir = std::path::Path::new(&root).join(name);
    std::fs::create_dir_all(&dir).unwrap();
    for (label, body) in bodies {
        let text = crate::scx_record_text(body).unwrap();
        // Lossless: the record read back writes the same text.
        let doc = scx_brep::Document::default();
        let back = scx_record::read_text(&text, &doc, scx_record::Limits::DEFAULT).unwrap();
        let again = scx_record::write_text(&back).unwrap();
        assert_eq!(text, again, "{name}/{label}: the record does not read back the same");
        std::fs::write(dir.join(format!("{label}.scx.txt")), text).unwrap();
    }
    if let Some(readme) = readme {
        std::fs::write(dir.join("README.txt"), readme).unwrap();
    }
}

/// Writes text (a STEP file a case builds in memory) into the case's folder.
pub(crate) fn write_file(name: &str, file: &str, text: &str) {
    let Some(root) = std::env::var_os("SC_REPRO_DIR") else { return };
    let dir = std::path::Path::new(&root).join(name);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join(file), text).unwrap();
}

/// Appends `line` to the case's `timings.txt` (what the run gave, as well as times).
pub(crate) fn note(name: &str, line: &str) {
    note_time(name, line);
}

/// Appends `line` to the case's `timings.txt`.
fn note_time(name: &str, line: &str) {
    let Some(root) = std::env::var_os("SC_REPRO_DIR") else { return };
    let dir = std::path::Path::new(&root).join(name);
    std::fs::create_dir_all(&dir).unwrap();
    use std::io::Write;
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(dir.join("timings.txt")).unwrap();
    writeln!(f, "{line}").unwrap();
}

/// Runs `f`, noting how long it took in the case's `timings.txt` (only with `SC_REPRO_DIR`).
/// The start is noted first, so a run killed part way shows which step it was in.
pub(crate) fn timed<T>(name: &str, label: &str, f: impl FnOnce() -> T) -> T {
    if std::env::var_os("SC_REPRO_DIR").is_none() {
        return f();
    }
    note_time(name, &format!("{label}: started"));
    let t = std::time::Instant::now();
    let out = f();
    note_time(name, &format!("{label}: {:.3} s", t.elapsed().as_secs_f64()));
    out
}

/// Times scx_mass::mass (relative accuracy 1e-9, as `measure` asks) and
/// scx_bodyq::tight_body_box (as `Body::exact_bounds` asks) on `body`, apart, uncached, on a
/// thread of their own: a box that takes minutes does not hold up the steps after it, and its
/// start is noted, so a run killed part way shows it had not finished.
pub(crate) fn time_queries(name: &str, label: &str, body: &Body) {
    if std::env::var_os("SC_REPRO_DIR").is_none() {
        return;
    }
    let (name, label, body) = (name.to_owned(), label.to_owned(), body.clone());
    let worker = std::thread::spawn(move || {
        let brep = body.scx().unwrap();
        let mass = timed(&name, &format!("{label} scx_mass::mass"), || {
            let spec = scx_mass::MassSpec::new(scx_mass::RelAccuracy::new(1e-9).unwrap());
            let stop = crate::scx::call_stop();
            let mut budget = scx_num::budget::Budget::new(1 << 32);
            let mut scratch = scx_brep::op::Scratch::new();
            scx_mass::mass(brep, &spec, &mut scratch, &mut budget, &stop).map(|m| m.volume).map_err(|e| e.to_string())
        });
        note_time(&name, &format!("{label} volume: {mass:?}"));
        let bx = timed(&name, &format!("{label} scx_bodyq::tight_body_box"), || {
            crate::scx::with_cx(|cx| scx_bodyq::tight_body_box(brep, cx)).map(|_| ()).map_err(|e| e.to_string())
        });
        note_time(&name, &format!("{label} box: {bx:?}"));
    });
    // Waits a little, so a quick pair is noted before the steps after it run.
    let start = std::time::Instant::now();
    while !worker.is_finished() && start.elapsed() < std::time::Duration::from_secs(20) {
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
}

thread_local! {
    static ACTIVE: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
}

/// Runs `f` with `name` as the case [`dump_active`] writes to, on this thread.
pub(crate) fn active<T>(name: &str, f: impl FnOnce() -> T) -> T {
    ACTIVE.with(|a| *a.borrow_mut() = Some(name.to_owned()));
    let out = f();
    ACTIVE.with(|a| *a.borrow_mut() = None);
    out
}

/// [`dump`] into the case [`active`] names, from inside an operation; nothing outside one.
pub(crate) fn dump_active(bodies: &[(&str, &Body)]) {
    if let Some(name) = ACTIVE.with(|a| a.borrow().clone()) {
        dump(&name, bodies);
    }
}

/// Writes `value` as JSON (curves, planes, laws: an operation's inputs that are not bodies)
/// into the case's folder.
pub(crate) fn write_json(name: &str, file: &str, value: &impl serde::Serialize) {
    if std::env::var_os("SC_REPRO_DIR").is_none() {
        return;
    }
    write_file(name, file, &serde_json::to_string_pretty(value).unwrap());
}

/// The folder for the next scx call a test records: `$SC_REPRO_DIR/$SC_REPRO_CALLS/<n>-<op>`,
/// numbered in call order; `None` unless both are set. For one test run at a time.
fn call_dir(op: &str) -> Option<std::path::PathBuf> {
    static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(1);
    let root = std::env::var_os("SC_REPRO_DIR")?;
    let case = std::env::var_os("SC_REPRO_CALLS")?;
    let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    let dir = std::path::Path::new(&root).join(case).join(format!("{n:02}-{op}"));
    std::fs::create_dir_all(&dir).unwrap();
    Some(dir)
}

/// Records one scx call: each body as `<label>.scx.txt` and `call.txt` (the call, its other
/// inputs and what scx answered). Only with `SC_REPRO_DIR` and `SC_REPRO_CALLS` set.
pub(crate) fn call(op: &str, bodies: &[(&str, &scx_brep::Brep)], text: &str) {
    let Some(dir) = call_dir(op) else { return };
    for (label, brep) in bodies {
        std::fs::write(dir.join(format!("{label}.scx.txt")), scx_record::write_text(brep).unwrap()).unwrap();
    }
    std::fs::write(dir.join("call.txt"), text).unwrap();
}
