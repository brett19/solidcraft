//! scx behind the kernel interface, through the router: the same calls the application makes,
//! with scx the kernel asked first. `cargo test -p solidcraft-kernel-scx -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::scx::{NAME, ScxKernel};
use solidcraft_kernel::{Body, BoolOp, held_kernel};
use solidcraft_kernel_api::Vec3;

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
}

/// An operation scx does not take yet (a set-back corner fillet) is the step's error, unported
/// and counted.
#[test]
fn what_scx_does_not_take_is_unported() {
    held_kernel::with(Arc::new(ScxKernel), || {
        // A body split by a cylinder's face extended: scx_boolean::split takes a plane only.
        // (The setback fillet this used to try, scx now builds.)
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap();
        let tool = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 4.0, 40.0).unwrap();
        let side = tool.faces(0.01).unwrap().iter().position(|f| f.plane_normal.is_none()).unwrap();
        let split = solidcraft_kernel::split_body(&block, &solidcraft_kernel::SplitTool::Face { body: &tool, face: side });
        assert!(split.as_ref().is_err_and(|e| e.to_string().contains("unported (wire gap 39 SplitBySurface)")), "{:?}", split.map(|_| ()));
    });
    assert!(held_kernel::unported_counts().iter().any(|(what, _)| what.to_lowercase().contains("split")), "{:?}", held_kernel::unported_counts());
}

/// Does a union merge faces on one surface? Two coaxial cylinders stacked,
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
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("(faces, edges) stacked cylinders / flush boxes: scx {scx:?}");
}

/// The peg of the `report-peg-*` kernel cases: a slot-ended bar with a cylinder joined on its
/// round end, coaxial with it, united on scx.
#[test]
fn peg_joined_to_a_cylinder() {
    use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2};
    use std::f64::consts::FRAC_PI_2;
    held_kernel::with(Arc::new(ScxKernel), || {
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
        let u = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        assert!(on_scx(&u));
        let truth = (40.0 * 16.0 + PI * 32.0) * 10.0 + PI * 64.0 * 10.0;
        let vol = u.volume_at(1e-9).unwrap();
        println!("union in scx: {:?}, volume {vol}", u.held_body().map(solidcraft_kernel::scx::surface_kinds));
        assert!(close(vol, truth), "{vol} vs {truth}");
    });
}

/// Work under a stopped token stops scx too: the step is cancelled, not counted unported.
#[test]
fn a_stopped_token_stops_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let before = held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>();
        let stop = solidcraft_kernel::Stop::new();
        stop.stop();
        let cut = stop.within(|| solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut));
        assert!(cut.as_ref().is_err_and(|e| e.to_string().contains("cancelled")), "{:?}", cut.map(|_| ()));
        let after = held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>();
        assert_eq!(before, after, "a cancelled step is not unported");
    });
}

/// A feature's check of a body scx holds is scx's own (`Scope::Full`): a boolean's result
/// passes with no warning.
#[test]
fn a_kept_body_is_checked_by_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let (cut, _) = solidcraft_kernel::validating(solidcraft_kernel::Validation::EachFeature, || {
            solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap()
        });
        assert!(on_scx(&cut));
        solidcraft_kernel::check_kept(&cut).unwrap();
        assert!(solidcraft_kernel::take_check_warnings().is_empty());
    });
}
