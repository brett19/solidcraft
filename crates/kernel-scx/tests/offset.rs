//! Offsets on scx (shell, thicken, offset faces, transform face, draft) through the router,
//! against solidcore and closed forms. `cargo test -p solidcraft-kernel-scx --test offset -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::history::FaceOrigin;
use solidcraft_kernel::{Body, held_kernel};
use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel_scx::{NAME, ScxKernel};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

fn volume(b: &Body) -> f64 {
    b.volume_at(1e-9).unwrap()
}

fn block() -> Body {
    solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap()
}

/// `op` on solidcore, then on scx: (solidcore's, scx's).
fn both(op: impl Fn() -> solidcraft_kernel::Result<Body>) -> (solidcraft_kernel::Result<Body>, solidcraft_kernel::Result<Body>) {
    let sc = op();
    let x = held_kernel::with(Arc::new(ScxKernel), &op);
    (sc, x)
}

/// Same volume and box on both kernels, the scx result held by scx.
fn agree(what: &str, op: impl Fn() -> solidcraft_kernel::Result<Body>, truth: Option<f64>) -> Body {
    let (sc, x) = both(op);
    let (sc, x) = (sc.unwrap_or_else(|e| panic!("{what}: solidcore: {e}")), x.unwrap_or_else(|e| panic!("{what}: scx: {e}")));
    assert!(on_scx(&x), "{what}: scx holds the result (fallbacks {:?})", held_kernel::unported_counts());
    let (vs, vx) = (volume(&sc), volume(&x));
    println!("{what}: solidcore {vs:.6} ({} faces), scx {vx:.6} ({} faces)", sc.face_count(), x.face_count());
    assert!(close(vx, vs, 1e-6), "{what}: scx volume {vx} vs solidcore {vs}");
    if let Some(t) = truth {
        assert!(close(vx, t, 1e-6), "{what}: scx volume {vx} vs closed form {t}");
    }
    let (bs, bx) = (sc.exact_bounds().unwrap(), x.exact_bounds().unwrap());
    for (a, b) in [(bs.min.x, bx.min.x), (bs.min.y, bx.min.y), (bs.min.z, bx.min.z), (bs.max.x, bx.max.x), (bs.max.y, bx.max.y), (bs.max.z, bx.max.z)]
    {
        assert!((a - b).abs() < 1e-6, "{what}: boxes differ: {bs:?} vs {bx:?}");
    }
    assert_eq!(sc.face_count(), x.face_count(), "{what}: face counts");
    x
}

#[test]
fn shell_open_top_is_scx_with_offset_walls() {
    let made =
        agree("shell open top", || solidcraft_kernel::shell(&block(), &[v(30.0, 20.0, 25.0)], 2.0), Some(60.0 * 40.0 * 25.0 - 56.0 * 36.0 * 23.0));
    let h = made.history().expect("history");
    let offsets = h.faces.iter().filter(|f| f.origins.iter().any(|o| matches!(o, FaceOrigin::Offset { .. }))).count();
    assert_eq!(offsets, 5, "the five inner walls are offsets: {:#?}", h.faces);
}

#[test]
fn shell_closed_and_two_open() {
    agree("shell closed", || solidcraft_kernel::shell(&block(), &[], 3.0), Some(60.0 * 40.0 * 25.0 - 54.0 * 34.0 * 19.0));
    agree(
        "shell open top and front",
        || solidcraft_kernel::shell(&block(), &[v(30.0, 20.0, 25.0), v(30.0, 0.0, 12.0)], 2.0),
        Some(60.0 * 40.0 * 25.0 - 56.0 * 38.0 * 23.0),
    );
}

#[test]
fn shell_cylinder_open_top() {
    let cyl = || solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 10.0, 30.0).unwrap();
    agree("shell cylinder", || solidcraft_kernel::shell(&cyl(), &[v(0.0, 0.0, 30.0)], 1.5), Some(PI * (100.0 * 30.0 - 8.5 * 8.5 * 28.5)));
}

/// A wall too thick is refused on both kernels: scx with its own words (the wall and the room).
#[test]
fn shell_too_thick_is_refused() {
    let (sc, x) = both(|| solidcraft_kernel::shell(&block(), &[v(30.0, 20.0, 25.0)], 30.0));
    let (sc, x) = (sc.expect_err("solidcore refuses"), x.expect_err("scx refuses"));
    println!("solidcore: {sc}\nscx: {x}");
    assert!(x.to_string().contains("does not fit"), "{x}");
}

#[test]
fn offset_faces_moves_the_top() {
    let made = agree("offset top +5", || solidcraft_kernel::offset_faces(&block(), &[v(30.0, 20.0, 25.0)], 5.0), Some(60.0 * 40.0 * 30.0));
    let h = made.history().expect("history");
    assert!(h.faces.iter().all(|f| !f.origins.is_empty()), "{:#?}", h.faces);
    agree("offset top -5", || solidcraft_kernel::offset_faces(&block(), &[v(30.0, 20.0, 25.0)], -5.0), Some(60.0 * 40.0 * 20.0));
    agree(
        "offset two sides",
        || solidcraft_kernel::offset_faces(&block(), &[v(0.0, 20.0, 12.0), v(60.0, 20.0, 12.0)], 2.0),
        Some(64.0 * 40.0 * 25.0),
    );
}

#[test]
fn offset_faces_grows_a_hole() {
    let holed = || {
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        solidcraft_kernel::boolean(&block(), &rod, solidcraft_kernel::BoolOp::Cut).unwrap().unwrap()
    };
    agree("hole wall -2", || solidcraft_kernel::offset_faces(&holed(), &[v(38.0, 20.0, 12.0)], -2.0), Some(60.0 * 40.0 * 25.0 - PI * 100.0 * 25.0));
}

#[test]
fn transform_face_moves_and_turns() {
    agree(
        "move top up 3",
        || solidcraft_kernel::transform_face(&block(), v(30.0, 20.0, 25.0), v(0.0, 0.0, 3.0), v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 0.0),
        Some(60.0 * 40.0 * 28.0),
    );
    // The right side turned 10 degrees about its bottom edge, leaning out at the top.
    let a = 10f64.to_radians();
    agree(
        "turn right side",
        || solidcraft_kernel::transform_face(&block(), v(60.0, 20.0, 12.0), v(0.0, 0.0, 0.0), v(60.0, 0.0, 0.0), v(0.0, -1.0, 0.0), a),
        None,
    );
}

#[test]
fn draft_leans_sides_in_along_the_pull() {
    let a = 5f64.to_radians();
    let made = agree(
        "draft two sides",
        || solidcraft_kernel::draft(&block(), &[v(0.0, 20.0, 12.0), v(60.0, 20.0, 12.0)], &Plane::XY, v(0.0, 0.0, 1.0), a),
        Some(25.0 * 40.0 * (60.0 - 25.0 * a.tan())),
    );
    let b = made.exact_bounds().unwrap();
    assert!((b.max.x - 60.0).abs() < 1e-6 && (b.min.x).abs() < 1e-6, "the neutral plane is the bottom: {b:?}");
}

fn square_sheet() -> Body {
    let l = |a: (f64, f64), b: (f64, f64)| Seg2::Line { a: Vec2::new(a.0, a.1), b: Vec2::new(b.0, b.1) };
    let outer =
        Loop2 { segs: vec![l((0.0, 0.0), (10.0, 0.0)), l((10.0, 0.0), (10.0, 10.0)), l((10.0, 10.0), (0.0, 10.0)), l((0.0, 10.0), (0.0, 0.0))] };
    Body::from_record(solidcraft_kernel::planar_face_record(&Plane::XY, &Region2 { outer, holes: Vec::new() }).unwrap()).unwrap()
}

#[test]
fn thicken_a_sheet_each_way() {
    agree("thicken +2", || solidcraft_kernel::thicken(&square_sheet(), 2.0, false), Some(200.0));
    agree("thicken -2", || solidcraft_kernel::thicken(&square_sheet(), -2.0, false), Some(200.0));
    agree("thicken symmetric 2", || solidcraft_kernel::thicken(&square_sheet(), 2.0, true), Some(200.0));
}
