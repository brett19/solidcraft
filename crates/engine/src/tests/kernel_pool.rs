//! A design builds the same to the last number whatever other work runs beside it, and a copy
//! of a design does not stop the design it came from.

use super::*;
use solidcraft_derive::json;

/// A hole, a round and a chamfer, each building on the last.
fn features() -> Vec<(&'static str, Value)> {
    vec![
        ("solid.box", json!({"length": 40, "width": 30, "height": 20})),
        ("solid.cylinder", json!({"base": [12, 15, -1], "axis": [0, 0, 1], "radius": 3.4, "height": 30, "operation": "cut"})),
        ("solid.fillet", json!({"edges": [[0, 0, 10]], "radius": 2})),
        ("solid.chamfer", json!({"edges": [[20, 0, 20]], "distance": 1})),
    ]
}

/// Everything a design built, exactly: each body's name, whole B-rep record and triangle count.
fn built(s: &Session) -> Vec<String> {
    let st = s.model.state();
    st.bodies
        .iter()
        .map(|b| {
            let record = scx_record::write_text(b.body.scx().unwrap()).unwrap();
            format!("{} {} {record}", b.name, b.mesh().triangles.len())
        })
        .collect()
}

fn design(features: &[(&'static str, Value)]) -> Session {
    let mut s = Session::default();
    for (id, p) in features {
        run(&mut s, id, p.clone());
    }
    s
}

fn assert_same(what: &str, a: &[String], b: &[String]) {
    assert_eq!(a.len(), b.len(), "{what}: how many bodies");
    assert!(a == b, "{what}: the design built differently");
}

/// A design rebuilt while other work keeps kernels of the pool busy on other threads builds what
/// it builds alone, whichever kernels its calls happen to get.
#[test]
fn a_design_rebuilt_beside_other_work_builds_the_same() {
    let f = features();
    let alone = built(&design(&f));
    let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let busy: Vec<_> = (0..3)
        .map(|_| {
            let (done, f) = (done.clone(), f.clone());
            std::thread::spawn(move || {
                while !done.load(std::sync::atomic::Ordering::Relaxed) {
                    design(&f);
                }
            })
        })
        .collect();
    for _ in 0..3 {
        assert_same("beside other work", &alone, &built(&design(&f)));
    }
    done.store(true, std::sync::atomic::Ordering::Relaxed);
    for b in busy {
        b.join().unwrap();
    }
}

/// A copy that replaces its own design leaves the design it was copied from going: the token over
/// that design's work is stopped only when that design itself closes or is replaced.
#[test]
fn a_copy_replacing_its_design_does_not_stop_the_design_it_came_from() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let token = s.stop_token();
    let new = [("file.new".to_string(), json!({}))];
    assert!(s.ahead().replies(&new).iter().all(Result::is_ok));
    assert!(!token.is_stopped(), "a copy evaluating ahead");
    let _ = s.scratch().compute_commands(&new, None);
    assert!(!token.is_stopped(), "a copy computing a dialog's commands");
    assert!(s.preview(&new).is_ok());
    assert!(!token.is_stopped(), "a preview");
    // It still works, and the design's own replacement does stop it.
    run(&mut s, "solid.box", json!({"corner": [20, 0, 0], "length": 10, "width": 10, "height": 10}));
    run(&mut s, "file.new", json!({}));
    assert!(token.is_stopped(), "the design itself replaced");
    assert!(!s.stop_token().is_stopped());
}
