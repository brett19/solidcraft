//! Operand capture for scx's people (c23 reds drop, PF6293-6295): with `SC_REPRO_DIR` set, each
//! hooked scx call writes its operands as scx text records (`scx_record::write_text`, as
//! [`crate::test_repro`] does) with its arguments and outcome, under
//! `$SC_REPRO_DIR/<thread name>/<nn>-<op>/`. Off, a hooked call costs one environment read.
//! Writing never changes a result: every failure to write is dropped.

use std::sync::atomic::{AtomicUsize, Ordering};

static SEQ: AtomicUsize = AtomicUsize::new(0);

/// Whether capture is on.
pub(crate) fn on() -> bool {
    std::env::var_os("SC_REPRO_DIR").is_some()
}

/// Writes one call: each operand as `<label>.scx.txt`, and `call.txt` with `args` and `outcome`.
pub(crate) fn call(op: &str, operands: &[(&str, &scx_brep::Brep)], args: &str, outcome: &str) {
    let Some(root) = std::env::var_os("SC_REPRO_DIR") else { return };
    let thread = std::thread::current().name().unwrap_or("unnamed").replace([':', '/'], "_");
    let n = SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::path::Path::new(&root).join(thread).join(format!("{n:03}-{op}"));
    if std::fs::create_dir_all(&dir).is_err() {
        return;
    }
    for (label, brep) in operands {
        if let Ok(text) = scx_record::write_text(brep) {
            let _ = std::fs::write(dir.join(format!("{label}.scx.txt")), text);
        }
    }
    let _ = std::fs::write(dir.join("call.txt"), format!("op: {op}\nargs:\n{args}\noutcome:\n{outcome}\n"));
}
