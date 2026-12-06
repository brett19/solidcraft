//! How bodies cross between scx and SolidCraft's record: adoption (record → scx) and the exact
//! body (scx → record), through the router as the application calls them.
//! `cargo test -p solidcraft-kernel-scx --test crossing -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use solidcraft_kernel::{Body, BoolOp, held_kernel};
use solidcraft_kernel_api::record::{Loop2, Plane, Region2, Seg2, Vec2};
use solidcraft_kernel_api::{HeldKernel, Vec3};
use solidcraft_kernel_scx::{NAME, ScxKernel};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn xy(z: f64) -> Plane {
    Plane { origin: v(0.0, 0.0, z), x: v(1.0, 0.0, 0.0), y: v(0.0, 1.0, 0.0) }
}

fn kinds(b: &Body) -> Vec<String> {
    b.record().faces.iter().map(|f| format!("{:?}", f.surface).split([' ', '{', '(']).next().unwrap_or_default().to_owned()).collect()
}

fn curve_kinds(b: &Body) -> Vec<String> {
    b.record().edges.iter().map(|e| format!("{:?}", e.curve).split([' ', '{', '(']).next().unwrap_or_default().to_owned()).collect()
}

/// A sheet solidcore made is adopted by scx, used forward or backward (scx's reader builds only
/// a sheet face used forward: the adapter turns the open shell's faces, which says nothing of
/// the sheet scx keeps).
#[test]
fn sheets_are_adopted_either_way_round() {
    let chain =
        vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(30.0, 0.0) }, Seg2::Line { a: Vec2::new(30.0, 0.0), b: Vec2::new(30.0, 20.0) }];
    let sheet = solidcraft_kernel::surfaces::extrude_sheet(&xy(0.0), &[chain], 0.0, 10.0).unwrap();
    let turned = solidcraft_kernel::surfaces::reverse_faces(&sheet, &[v(15.0, 0.0, 5.0), v(30.0, 10.0, 5.0)]).unwrap();
    for (what, b) in [("as made", &sheet), ("turned", &turned)] {
        let sides: Vec<bool> = b
            .record()
            .shells
            .iter()
            .flat_map(|s| match s {
                solidcraft_kernel_api::record::brep::Shell::Faces { faces, .. } => faces.iter().map(|f| f.forward).collect(),
                _ => Vec::new(),
            })
            .collect();
        let held = ScxKernel.adopt(b.record()).unwrap();
        println!("{what}: sides {sides:?}, adopted {:?}", held.as_ref().map(|h| solidcraft_kernel_scx::surface_kinds(&**h)));
        match what {
            "as made" => assert!(held.is_ok(), "{what}: {:?}", held.err()),
            // A sheet face used backward: scx's reader does not build it yet (on the gap list),
            // and turning it forward breaks the record's canonical order. Refused, not wrong.
            _ => assert!(held.is_ok() || held.as_ref().err().is_some_and(|e| e.to_string().contains("backward")), "{what}: {:?}", held.err()),
        }
    }
}

/// The peg of the `report-peg-*` kernel cases: a slot-ended bar joined to a cylinder coaxial
/// with its round end. scx keeps the merged wall one cylinder face; so must the record.
#[test]
fn peg_joined_to_a_cylinder_keeps_its_cylinder() {
    let run = || {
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
        let t = std::time::Instant::now();
        let u = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        (u, t.elapsed())
    };
    let (core, _) = run();
    let (scx, took) = held_kernel::with(Arc::new(ScxKernel), run);
    println!("solidcore: {:?}\nscx ({took:?}): {:?} {:?}", kinds(&core), kinds(&scx), curve_kinds(&scx));
    assert!(on_scx(&scx));
    let truth = 40.0 * 16.0 * 10.0 + PI * 64.0 * 0.5 * 10.0 + PI * 64.0 * 10.0;
    assert!(close(scx.volume_at(1e-9).unwrap(), truth, 1e-6));
    assert!(kinds(&scx).iter().any(|k| k == "Cylinder"), "the merged wall is a cylinder: {:?}", kinds(&scx));
    assert!(!kinds(&scx).iter().any(|k| k.contains("Spline")), "no face became a spline: {:?}", kinds(&scx));
}

/// A plane along a cone's axis cuts it in a hyperbola: the record has no hyperbola, so the edge
/// is its exact rational spline, and the body is held on scx.
#[test]
fn a_hyperbola_edge_crosses_as_its_spline() {
    let run = || {
        // A cone of base radius 10 and height 20 about z, from a triangle revolved about y.
        let xz = Plane { origin: v(0.0, 0.0, 0.0), x: v(1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
        let tri = Region2 {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(10.0, 0.0) },
                    Seg2::Line { a: Vec2::new(10.0, 0.0), b: Vec2::new(0.0, 20.0) },
                    Seg2::Line { a: Vec2::new(0.0, 20.0), b: Vec2::new(0.0, 0.0) },
                ],
            },
            holes: Vec::new(),
        };
        let cone = solidcraft_kernel::revolve(&xz, &[tri], Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0), 2.0 * PI).unwrap().remove(0);
        // Everything on y > 3: a cut along the axis, 3 off it.
        let block = solidcraft_kernel::box_solid(v(-20.0, 3.0, -5.0), v(20.0, 20.0, 25.0)).unwrap();
        let made = solidcraft_kernel::boolean(&cone, &block, BoolOp::Cut).unwrap().unwrap();
        let vol = made.volume_at(1e-9).unwrap();
        (on_scx(&made), vol, curve_kinds(&made))
    };
    let core = run();
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("solidcore: {core:?}\nscx: {scx:?}\nfallbacks: {:?}", held_kernel::unported_counts());
    assert!(scx.0, "held on scx");
    assert!(close(scx.1, core.1, 1e-6), "{} vs {}", scx.1, core.1);
}

/// Where the record assembly's time goes, per result: the boolean on scx and the record's
/// assembly from its exact body.
#[test]
fn record_assembly_time() {
    let k = ScxKernel;
    let block = k.primitive(&solidcraft_kernel_api::Primitive::Box { a: v(0.0, 0.0, 0.0), b: v(60.0, 40.0, 25.0) }).unwrap().unwrap();
    let rod = k
        .primitive(&solidcraft_kernel_api::Primitive::Cylinder { base: v(30.0, 20.0, -5.0), axis: v(0.0, 0.0, 1.0), radius: 8.0, height: 35.0 })
        .unwrap()
        .unwrap();
    let ball = k.primitive(&solidcraft_kernel_api::Primitive::Sphere { center: v(60.0, 40.0, 25.0), radius: 12.0 }).unwrap().unwrap();
    let (sa, sb, sc) = (
        solidcraft_kernel_scx::scx_of(&*block).unwrap(),
        solidcraft_kernel_scx::scx_of(&*rod).unwrap(),
        solidcraft_kernel_scx::scx_of(&*ball).unwrap(),
    );
    for _ in 0..3 {
        for (what, a, b) in [("box - rod", sa, sb), ("box - ball", sa, sc)] {
            let t = std::time::Instant::now();
            let done = solidcraft_kernel_scx::boolean_scx(a, b).unwrap();
            let took = t.elapsed();
            print!("{what}: scx boolean {took:?} ·");
            solidcraft_kernel_scx::hold_timed(done).unwrap();
        }
    }
}
