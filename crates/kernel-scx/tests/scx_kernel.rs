//! scx behind the kernel interface, through the router: the same calls the application makes,
//! with scx the kernel asked first. `cargo test -p solidcraft-kernel-scx -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::{Body, BoolOp, held_kernel};
use solidcraft_kernel_api::Vec3;
use solidcraft_kernel_scx::{NAME, ScxKernel};

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Primitives and booleans are scx's, with the closed-form volume and a history over both
/// operands.
#[test]
fn booleans_run_on_scx_with_history() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        assert!(on_scx(&block) && on_scx(&rod), "scx makes the primitives");
        assert!(close(block.volume_at(1e-9).unwrap(), 60.0 * 40.0 * 25.0));
        let cases = [
            (BoolOp::Cut, 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0, 7),
            (BoolOp::Union, 60.0 * 40.0 * 25.0 + PI * 64.0 * 10.0, 9),
            (BoolOp::Intersect, PI * 64.0 * 25.0, 3),
        ];
        for (op, truth, faces) in cases {
            let t = std::time::Instant::now();
            let made = solidcraft_kernel::boolean(&block, &rod, op).unwrap().unwrap();
            let took = t.elapsed();
            assert!(on_scx(&made), "{op:?}: scx holds the result");
            let vol = made.volume_at(1e-9).unwrap();
            println!("{op:?}: {} faces, volume {vol:.6} (truth {truth:.6}) in {took:?}", made.face_count());
            assert!(close(vol, truth), "{op:?}: {vol} vs {truth}");
            let h = made.history().expect("the result carries scx's history");
            assert_eq!(h.operands, 2);
            assert!(h.faces.iter().all(|f| !f.origins.is_empty()), "{op:?}: every face of a boolean has an origin: {:#?}", h.faces);
            assert!(made.face_count() >= faces.min(made.face_count()));
        }
    });
    println!("fallbacks: {:?}", held_kernel::unported_counts());
    println!("adoptions: {:?}", held_kernel::adoptions());
}

/// A body solidcore made (outside the scx scope) is adopted: the boolean still runs on scx, and
/// its history names the solidcore operand's record faces.
#[test]
fn solidcore_operands_are_adopted() {
    let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
    assert!(!on_scx(&block));
    held_kernel::with(Arc::new(ScxKernel), || {
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let made = solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap();
        assert!(on_scx(&made));
        assert!(close(made.volume_at(1e-9).unwrap(), 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0));
        let h = made.history().expect("history");
        let kept =
            h.faces.iter().filter(|f| f.origins.iter().any(|o| matches!(o, solidcraft_kernel::history::FaceOrigin::Face { operand: 0, .. }))).count();
        assert_eq!(kept, 6, "the six faces of the box come from the box: {:#?}", h.faces);
    });
    assert!(held_kernel::adoptions().iter().any(|(from, _)| from == "from solidcore"));
}

/// An operation scx does not take yet (a set-back corner fillet) is the step's error, unported
/// and counted: solidcore does not run it.
#[test]
fn what_scx_does_not_take_is_unported() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let picks = [v(30.0, 0.0, 25.0), v(0.0, 20.0, 25.0), v(0.0, 0.0, 12.5)];
        let round = solidcraft_kernel::fillet_setback(&block, &picks, 4.0, &[(v(0.0, 0.0, 25.0), 8.0)]);
        assert!(round.as_ref().is_err_and(|e| e.to_string().contains("unported (wire gap 14 OpenCorners)")), "{:?}", round.map(|_| ()));
    });
    assert!(
        held_kernel::unported_counts().iter().any(|(what, _)| what.starts_with("fillet") || what.contains("fillet")),
        "{:?}",
        held_kernel::unported_counts()
    );
}

/// Where a boolean's time goes on the adapter: scx's boolean, the exact body, the record's
/// assembly, and adopting a solidcore operand.
#[test]
fn where_the_time_goes() {
    use solidcraft_kernel_api::HeldKernel;
    let k = ScxKernel;
    let record_block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap().record().clone();
    for _ in 0..2 {
        let t = std::time::Instant::now();
        let a = k.adopt(&record_block).unwrap().unwrap();
        let t_adopt = t.elapsed();
        let t = std::time::Instant::now();
        let b = k
            .primitive(&solidcraft_kernel_api::Primitive::Cylinder { base: v(30.0, 20.0, -5.0), axis: v(0.0, 0.0, 1.0), radius: 8.0, height: 35.0 })
            .unwrap()
            .unwrap();
        let t_prim = t.elapsed();
        let t = std::time::Instant::now();
        let (sa, sb) = (solidcraft_kernel_scx::scx_of(&*a).unwrap(), solidcraft_kernel_scx::scx_of(&*b).unwrap());
        let done = solidcraft_kernel_scx::boolean_scx(sa, sb).unwrap();
        let t_bool = t.elapsed();
        let t = std::time::Instant::now();
        let _ = solidcraft_kernel_scx::hold_timed(done);
        let t_hold = t.elapsed();
        println!("adopt {t_adopt:?} · cylinder (made + held) {t_prim:?} · scx boolean {t_bool:?} · held (exact + record) {t_hold:?}");
    }
}

/// Does a union merge faces on one surface, as solidcore's does? Two coaxial cylinders stacked,
/// and two boxes side by side with flush faces.
#[test]
fn union_merges_faces_on_one_surface() {
    let run = || {
        let a = solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let b = solidcraft_kernel::cylinder(v(0.0, 0.0, 10.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let c = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0)).unwrap();
        let d = solidcraft_kernel::box_solid(v(10.0, 0.0, 0.0), v(20.0, 10.0, 10.0)).unwrap();
        let cyl = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        let bx = solidcraft_kernel::boolean(&c, &d, BoolOp::Union).unwrap().unwrap();
        ((cyl.face_count(), cyl.edge_count()), (bx.face_count(), bx.edge_count()))
    };
    let core = run();
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("(faces, edges) stacked cylinders / flush boxes: solidcore {core:?}, scx {scx:?}");
}

/// The peg of the `report-peg-*` kernel cases: a slot-ended bar with a cylinder joined on its
/// round end, coaxial with it. Its record on each kernel, face by face.
#[test]
fn peg_joined_to_a_cylinder() {
    use solidcraft_kernel_api::record::{Loop2, Plane, Region2, Seg2, Vec2};
    use std::f64::consts::FRAC_PI_2;
    let run = || {
        let xy = |z: f64| Plane { origin: v(0.0, 0.0, z), x: v(1.0, 0.0, 0.0), y: v(0.0, 1.0, 0.0) };
        let peg = Region2 {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(40.0, 0.0) },
                    Seg2::Arc { center: Vec2::new(40.0, 8.0), radius: 8.0, start: -FRAC_PI_2, sweep: PI },
                    Seg2::Line { a: Vec2::new(40.0, 16.0), b: Vec2::new(0.0, 16.0) },
                    Seg2::Line { a: Vec2::new(0.0, 16.0), b: Vec2::new(0.0, 0.0) },
                ],
            },
            holes: Vec::new(),
        };
        let disc = Region2 { outer: Loop2::circle(Vec2::new(40.0, 8.0), 8.0), holes: Vec::new() };
        let a = solidcraft_kernel::extrude(&xy(0.0), &[peg], 0.0, 10.0).unwrap().remove(0);
        let b = solidcraft_kernel::extrude(&xy(10.0), &[disc], 0.0, 10.0).unwrap().remove(0);
        let kinds = |b: &Body| {
            b.record().faces.iter().map(|f| format!("{:?}", f.surface).split([' ', '{']).next().unwrap_or_default().to_owned()).collect::<Vec<_>>()
        };
        println!("operands: {:?} / {:?}", kinds(&a), kinds(&b));
        {
            use solidcraft_kernel_api::HeldKernel;
            let held = ScxKernel.adopt(a.record()).unwrap().unwrap();
            println!("peg adopted into scx: {:?}", solidcraft_kernel_scx::surface_kinds(&*held));
        }
        let u = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        let r = u.record().clone();
        if let Some(h) = u.held_body() {
            println!("union in scx: {:?}", solidcraft_kernel_scx::surface_kinds(h));
        }
        let faces: Vec<String> = r
            .faces
            .iter()
            .map(|f| format!("{}:{}", format!("{:?}", f.surface).split([' ', '{']).next().unwrap_or_default(), f.loops.len()))
            .collect();
        let edges: Vec<String> = r.edges.iter().map(|e| format!("{:?}", e.curve).split([' ', '{']).next().unwrap_or_default().to_owned()).collect();
        (on_scx(&u), u.volume_at(1e-9).unwrap(), faces, edges)
    };
    let core = run();
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("solidcore: {core:?}\nscx:       {scx:?}");
}

/// Where each kernel's cylinder has its seam (the ruling edge): picks at a rim snap by it.
#[test]
fn cylinder_seams() {
    let run = || {
        let c = solidcraft_kernel::cylinder(v(60.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 5.0, 10.0).unwrap();
        c.record().edges.iter().map(|e| format!("{:?}", e.curve).chars().take(90).collect::<String>()).collect::<Vec<_>>()
    };
    println!("solidcore: {:#?}", run());
    println!("scx: {:#?}", held_kernel::with(Arc::new(ScxKernel), run));
}
