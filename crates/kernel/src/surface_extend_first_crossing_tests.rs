//! Where an extension up to a plane, a sheet or a solid ends: at the first place it meets, past a border on
//! the surface itself, with what is open said (main's tests, the numbers worked out by hand there).

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, SQRT_2};

use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::history::FaceOrigin;
use crate::surface_extend::*;
use crate::{Body, KernelError, SplitTool, TrimKeep, measure, patch_region};

/// How many edges two different faces share.
fn joining_edges(b: &Body) -> usize {
    let t = b.topology();
    (0..t.edge_count()).filter(|e| t.edge_faces(*e).len() == 2).count()
}

/// How many edges one face uses twice: its seams.
fn own_seams(b: &Body) -> usize {
    let t = b.topology();
    (0..t.edge_count()).filter(|e| t.edge_faces(*e).len() == 1 && t.edge_uses(*e).is_some_and(|u| u.len() == 2)).count()
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-9)
}

fn area(b: &Body) -> f64 {
    measure(b).unwrap().area
}

fn with(mode: ExtendMode, limit: ExtendLimit, neighbours: bool) -> ExtendOptions {
    ExtendOptions { mode, limit, neighbours, angle: 0.0 }
}

fn edges(b: &Body) -> usize {
    b.edge_count()
}

/// The strip of the cylinder of radius 10 about Z from angle 0 to `sweep`, `height` tall.
fn tall_strip(sweep: f64, height: f64) -> Body {
    let arc = vec![Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep }];
    crate::extrude_sheet(&Plane::XY, &[arc], 0.0, height).unwrap()
}

/// Half a tube of radius 10 and 10 high, taken 5 further at a rim: 150 pi, still one face with the
/// edges it had.
#[test]
fn a_half_tube_taken_further_at_its_rim_keeps_its_one_face() {
    let tube = tall_strip(PI, 10.0);
    let taller = extend_surface(&tube, &[Vec3::new(0.0, 10.0, 10.0)], &with(ExtendMode::Natural, ExtendLimit::Distance(5.0), true)).unwrap();
    assert!(rel(area(&taller), 150.0 * PI) < 1e-9, "{}", area(&taller));
    assert_eq!((taller.face_count(), edges(&taller), joining_edges(&taller)), (1, edges(&tube), 0));
}

/// #41326: a strip `sweep` round extended up to a plane that crosses its cylinder at two
/// angles ends at the first of them, `first`: the area is 10 · height · `first`. The quarter
/// strip and x = -6 (first at π - acos 0.6): it was doubled from a height of 471 on, where a
/// tenth of its diagonal is more than the 15 π of the turn it leaves open. The strip of 240°
/// and the plane through 315° and 345°: wrong at any height, as the search came to a full
/// turn by doubling. The sheet starts where it did: nothing is left beside (10, 0).
#[test]
fn an_extension_up_to_a_plane_stops_at_the_first_crossing_whatever_the_height() {
    let quarter = (FRAC_PI_2, Vec3::new(-6.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0), PI - 0.6f64.det_acos());
    let (middle, half) = (330f64.to_radians(), 15f64.to_radians());
    let out = Vec3::new(middle.det_cos(), middle.det_sin(), 0.0);
    let far = (240f64.to_radians(), out * (10.0 * half.det_cos()), out, middle - half);
    for (height, (sweep, origin, normal, first)) in [20.0, 470.0, 472.0, 1000.0, 5000.0, 20000.0].into_iter().flat_map(|h| [(h, quarter), (h, far)]) {
        let what = format!("{height} high, {sweep} round");
        let strip = tall_strip(sweep, height);
        let tool = SplitTool::Plane(Plane::from_normal(origin, normal).unwrap());
        let at = [Vec3::new(10.0 * sweep.det_cos(), 10.0 * sweep.det_sin(), 0.5 * height)];
        let got = extend_surface(&strip, &at, &with(ExtendMode::Natural, ExtendLimit::UpTo(&tool), true)).unwrap();
        let want = 10.0 * height * first;
        assert!(rel(area(&got), want) < 1e-6, "{what}: {} vs {want}", area(&got));
        assert_eq!((got.face_count(), edges(&got)), (1, 4), "{what}");
        let beside = Vec3::new(10.0 * 0.05f64.det_cos(), -10.0 * 0.05f64.det_sin(), 0.5 * height);
        assert!(got.face_at(beside, 0.1).is_none(), "{what}: a piece on the far side");
    }
}

/// Both ends of the quarter strip out up to a plane that crosses its cylinder at `first` and
/// `second` degrees: the area is 10 · height times the angle from the one round to the other
/// over the strip. The rim from far edge to far edge was taken for a far edge the plane had
/// left on, so no length was long enough, and it was refused at any height. 1000 high the first
/// length tried is past the turn for both ends, and the distance named there is no limit.
#[test]
fn both_ends_extended_up_to_a_plane_stop_at_its_two_crossings() {
    for (height, (first, second)) in [20.0, 1000.0]
        .into_iter()
        .flat_map(|h| [(130.0_f64, 320.0_f64), (100.0, 350.0), (160.0, 290.0), (100.0, 320.0), (165.0, 285.0)].map(|c| (h, c)))
    {
        let strip = tall_strip(FRAC_PI_2, height);
        let (middle, half) = ((0.5 * (first + second)).to_radians(), (0.5 * (second - first)).to_radians());
        let out = Vec3::new(middle.det_cos(), middle.det_sin(), 0.0);
        let tool = SplitTool::Plane(Plane::from_normal(out * (10.0 * half.det_cos()), out).unwrap());
        let at = [Vec3::new(0.0, 10.0, 0.5 * height), Vec3::new(10.0, 0.0, 0.5 * height)];
        let got = extend_surface(&strip, &at, &with(ExtendMode::Natural, ExtendLimit::UpTo(&tool), true))
            .unwrap_or_else(|e| panic!("{height} high, {first} and {second}: {e}"));
        let want = 10.0 * height * (first + 360.0 - second).to_radians();
        assert!(rel(area(&got), want) < 1e-6, "{height} high, {first} and {second}: {} vs {want}", area(&got));
        assert_eq!((got.face_count(), edges(&got)), (1, 4), "{height} high, {first} and {second}");
    }
}

/// The same strip, 1000 high, up to the face x = -6 of a block and up to the whole block.
#[test]
fn an_extension_up_to_a_block_stops_at_the_first_crossing_of_a_tall_sheet() {
    let strip = tall_strip(FRAC_PI_2, 1000.0);
    let block = crate::box_solid(Vec3::new(-30.0, -30.0, -5.0), Vec3::new(-6.0, 30.0, 1005.0)).unwrap();
    let face = crate::surfaces::nearest_face(&block, Vec3::new(-6.0, 0.0, 500.0)).unwrap();
    let tool = SplitTool::Face { body: &block, face };
    let want = 1e4 * (PI - 0.6f64.det_acos());
    for (what, limit) in [("face", ExtendLimit::UpTo(&tool)), ("body", ExtendLimit::UpToBody(&block))] {
        let got = extend_surface(&strip, &[Vec3::new(0.0, 10.0, 500.0)], &with(ExtendMode::Natural, limit, true)).unwrap();
        assert!(rel(area(&got), want) < 1e-6, "{what}: {} vs {want}", area(&got));
        assert_eq!(got.face_count(), 1, "{what}");
    }
}

/// #41326 on a sheet of several faces: a flat wall 15 long before the arc. By the 15 π left open
/// the arc's face closes on itself and comes off the wall, which is refused as faces that part.
/// Built to be cut back it gets a gap instead, and stays on the wall. Up to
/// x = -6 the arc ends at the first crossing at any height; up to a plane that leans away and
/// crosses only the lower two thirds of the cylinder it is refused.
#[test]
fn an_extension_of_an_arc_beside_a_wall_does_not_close_on_itself() {
    let wall = Seg2::Line { a: Vec2::new(10.0, -15.0), b: Vec2::new(10.0, 0.0) };
    let arc = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: FRAC_PI_2 };
    for height in [20.0, 200.0, 1000.0] {
        let sheet = crate::extrude_sheet(&Plane::XY, &[vec![wall, arc]], 0.0, height).unwrap();
        assert_eq!((sheet.face_count(), joining_edges(&sheet), own_seams(&sheet)), (2, 1, 0), "{height}");
        let at = [Vec3::new(0.0, 10.0, 0.5 * height)];
        let to = |normal: Vec3| {
            let tool = SplitTool::Plane(Plane::from_normal(Vec3::new(-6.0, 0.0, 0.0), normal).unwrap());
            extend_surface(&sheet, &at, &with(ExtendMode::Natural, ExtendLimit::UpTo(&tool), true))
        };
        let got = to(Vec3::new(-1.0, 0.0, 0.0)).unwrap_or_else(|e| panic!("{height} high: {e}"));
        let want = height * (15.0 + 10.0 * (PI - 0.6f64.det_acos()));
        assert!(rel(area(&got), want) < 1e-6, "{height}: {} vs {want}", area(&got));
        assert_eq!(got.face_count(), 2, "{height}");
        if let Ok(got) = to(Vec3::new(-1.0, 0.0, -6.0 / height)) {
            panic!("{height} high, up to the leaning plane: built, area {}", area(&got));
        }
    }
}

/// A quarter of a cylinder of radius 10, 20 high, alone and with a flat wall 15 long before it, its
/// free end extended. Up to a plane that crosses the cylinder at 250° and 300° it goes on past half
/// a turn to the first of them, 10 · 250π/180 · 20 of arc. Up to one that leans away and crosses only
/// the lower two thirds of the cylinder it is refused: it went round to just short of its own start,
/// 1094.2 and 1394.2 of area, and nothing was said.
#[test]
fn an_arc_goes_past_half_a_turn_and_never_all_the_way_round_to_its_own_start() {
    let wall = Seg2::Line { a: Vec2::new(10.0, -15.0), b: Vec2::new(10.0, 0.0) };
    let arc = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: FRAC_PI_2 };
    for (chain, before) in [(vec![arc], 0.0), (vec![wall, arc], 300.0)] {
        let sheet = crate::extrude_sheet(&Plane::XY, &[chain], 0.0, 20.0).unwrap();
        for mode in [ExtendMode::Natural, ExtendMode::Curvature] {
            let to = |at: Vec3, normal: Vec3| {
                let tool = SplitTool::Plane(Plane::from_normal(at, normal).unwrap());
                extend_surface(&sheet, &[Vec3::new(0.0, 10.0, 10.0)], &with(mode, ExtendLimit::UpTo(&tool), true))
            };
            let (between, half) = (275f64.to_radians(), 25f64.to_radians());
            let out = Vec3::new(between.det_cos(), between.det_sin(), 0.0);
            let got = to(out * (10.0 * half.det_cos()), out).unwrap_or_else(|e| panic!("{mode:?}, {before}: {e}"));
            let want = before + 200.0 * 250f64.to_radians();
            assert!(rel(area(&got), want) < 1e-6, "{mode:?}: {} vs {want}", area(&got));
            if let Ok(got) = to(Vec3::new(-6.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, -0.3)) {
                panic!("{mode:?}, up to the leaning plane: built, area {}", area(&got));
            }
        }
    }
}

/// The same whole turn by the other ways to the target: the leaning plane as a sheet, up to its face,
/// up to the whole of it, and trimmed by each other with Extend on; and a quarter of a cone, radius
/// 10 at z = 0 and 6 at z = 20, up to x = −7, which the cone leaves at z = 15. Up to x = −3 it
/// builds: along each ruling's slant √416 / 20, r from 6 to 10, the turn is π/2 + asin(3 / r).
/// And a quarter of a torus, its tube of radius 10 about a ring of 30, the upper outer quarter of
/// the tube, up to x = −35, which only the part with ρ = 30 + 10 cos φ over 35 reaches. Up to
/// x = −20 it is ∫ 10 ρ (π/2 + asin(20 / ρ)) dφ over φ from 0 to π/2, 1230.6011.
#[test]
fn a_surface_is_never_run_all_the_way_round_by_any_way_to_a_target_it_crosses_in_part() {
    let arc = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: FRAC_PI_2 };
    let sheet = crate::extrude_sheet(&Plane::XY, &[vec![arc]], 0.0, 20.0).unwrap();
    let at = [Vec3::new(0.0, 10.0, 10.0)];
    let up = Vec3::new(-0.3, 0.0, 1.0);
    let leaning = Plane { origin: Vec3::new(-6.0, 0.0, 0.0), x: Vec3::Y, y: up * (1.0 / up.length()) };
    let outer = Loop2::polygon(&[Vec2::new(-20.0, -5.0), Vec2::new(20.0, -5.0), Vec2::new(20.0, 30.0), Vec2::new(-20.0, 30.0)]);
    let wall = patch_region(&leaning, &Region2 { outer, holes: vec![] }).unwrap();
    let face = SplitTool::Face { body: &wall, face: 0 };
    for (what, limit) in [("its face", ExtendLimit::UpTo(&face)), ("all of it", ExtendLimit::UpToBody(&wall))] {
        if let Ok(got) = extend_surface(&sheet, &at, &with(ExtendMode::Natural, limit, true)) {
            panic!("{what}: built, area {}", area(&got));
        }
    }
    let (inside, above) = (TrimKeep::Side(Vec3::new(50f64.sqrt(), 50f64.sqrt(), 10.0)), TrimKeep::Side(Vec3::new(-6.0, 15.0, 0.0)));
    if let Ok((got, _)) = crate::mutual_trim(&sheet, &wall, inside, above, true) {
        panic!("trimmed: built, area {}", area(&got));
    }

    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    let side = Seg2::Line { a: Vec2::new(10.0, 0.0), b: Vec2::new(6.0, 20.0) };
    let tube = Seg2::Arc { center: Vec2::new(30.0, 0.0), radius: 10.0, start: 0.0, sweep: FRAC_PI_2 };
    let eighth = 10.0 * 0.5f64.sqrt();
    for (what, section, [r, z], whole, want, part) in
        [("cone", side, [8.0, 10.0], -3.0, 319.1486, -7.0), ("torus", tube, [30.0 + eighth, eighth], -20.0, 1230.6011, -35.0)]
    {
        let round = crate::revolve_sheet(&xz, &[vec![section]], Vec2::ZERO, Vec2::Y, 0.0, FRAC_PI_2).unwrap();
        // The free end over y, whichever way the quarter was turned.
        let free: Vec<Vec3> = [-r, r].map(|y| Vec3::new(0.0, y, z)).into_iter().filter(|p| round.face_at(*p, 1e-6).is_some()).collect();
        assert_eq!(free.len(), 1, "{what}");
        let to = |x: f64| {
            let tool = SplitTool::Plane(Plane::from_normal(Vec3::new(x, 0.0, 0.0), -Vec3::X).unwrap());
            extend_surface(&round, &free, &with(ExtendMode::Natural, ExtendLimit::UpTo(&tool), true))
        };
        let got = to(whole).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert!((area(&got) - want).abs() < 1e-3, "{what}: {}", area(&got));
        if let Ok(got) = to(part) {
            panic!("{what}: built, area {}", area(&got));
        }
    }
}

/// #41326 on a tube trimmed to its half x > 0, whose length is named a hair short of the turn.
/// Up to the plane x = -6 it ends at the first crossing, π / 2 and π - acos 0.6 round from
/// y = -10, at any height; up to a plane that leans away and crosses only the lower two thirds
/// of the cylinder it is refused.
#[test]
fn an_extension_of_a_tall_trimmed_tube_stops_at_the_first_crossing() {
    let circle = vec![Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: 2.0 * PI }];
    for height in [20.0, 400.0, 1000.0, 5000.0] {
        let tube = crate::extrude_sheet(&Plane::XY, std::slice::from_ref(&circle), 0.0, height).unwrap();
        let cut = SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, 0.0, 0.0), Vec3::X).unwrap());
        let half = crate::trim_keep(&tube, &cut, TrimKeep::Side(Vec3::new(10.0, 0.0, 0.5 * height))).unwrap();
        let what = format!("{height} high, a half of {} faces", half.face_count());
        let at = [Vec3::new(0.0, 10.0, 0.5 * height)];
        let to = |normal: Vec3| {
            let tool = SplitTool::Plane(Plane::from_normal(Vec3::new(-6.0, 0.0, 0.0), normal).unwrap());
            extend_surface(&half, &at, &with(ExtendMode::Natural, ExtendLimit::UpTo(&tool), true))
        };
        let got = to(Vec3::new(-1.0, 0.0, 0.0)).unwrap_or_else(|e| panic!("{what}: {e}"));
        let want = 10.0 * height * (FRAC_PI_2 + PI - 0.6f64.det_acos());
        assert!(rel(area(&got), want) < 1e-6, "{what}: {} vs {want}", area(&got));
        if let Ok(got) = to(Vec3::new(-1.0, 0.0, -6.0 / height)) {
            panic!("{what}, up to the leaning plane: built, area {}", area(&got));
        }
    }
}

/// The same hook where its crossing was passed with only the "not checked" note (#35351).
///
/// Natural continues the cubic, x = 45t − 78t² + 37t³ and y = 36t² − 30t³, past t = 1. It is at
/// one point at t and s where, with p = t + s and q = ts, 45 − 78p + 37(p² − q) = 0 and
/// 36p − 30(p² − q) = 0: p = 45/33.6 and q = p² − 1.2p, so t ≈ 0.1579 and s ≈ 1.1814, 5.41 mm
/// of arc past the edge. The grid's lines lay over the whole spline, t = 0 to 1.358 at 16 mm, and
/// none fell between the edge and the crossing clear of the edge. Tangent's crossing, 5.62 mm
/// below the edge, was missed so at 60 mm; at 100 and 150 mm only that grid has a line short
/// of it, so these stay refused.
///
/// Curvature at 24 to 26 mm turns back up over the edge's height, so the sweep that splits the
/// extension off cuts it in two, and the piece read first, undecided, ended the check before
/// the other. From 28 mm on that split is refused itself, and nothing was read. In both the
/// extension passes the span at t ≈ 0.15 (its own spline evaluated apart from the kernel),
/// as Natural's does.
#[test]
fn a_hooked_sheet_run_back_through_itself_is_refused_at_the_distances_it_was_only_noted() {
    let v = Vec2::new;
    let hook = vec![Seg2::Cubic { p0: v(0.0, 0.0), p1: v(15.0, 0.0), p2: v(4.0, 12.0), p3: v(4.0, 6.0) }];
    let sheet = crate::extrude_sheet(&Plane::XY, &[hook], 0.0, 20.0).unwrap();
    let end = Vec3::new(4.0, 6.0, 10.0);
    let extended = |mode, d: f64| extend_surface_noted(&sheet, &[end], &with(mode, ExtendLimit::Distance(d), true));
    for (mode, distances) in [
        (ExtendMode::Natural, [15.5, 16.0, 25.0, 26.0, 40.0]),
        (ExtendMode::Tangent, [25.0, 40.0, 60.0, 100.0, 150.0]),
        (ExtendMode::Curvature, [24.0, 25.0, 26.0, 30.0, 40.0]),
    ] {
        for d in distances {
            match extended(mode, d) {
                Ok((_, notes)) => panic!("{mode:?} {d}: built, {notes:?}"),
                Err(e) => assert!(e.to_string().contains("run back through the face it extends"), "{mode:?} {d}: {e}"),
            }
        }
    }
    // Short of the crossing each builds, checked, with nothing said.
    for (mode, d) in [(ExtendMode::Natural, 5.0), (ExtendMode::Tangent, 5.0), (ExtendMode::Curvature, 8.0)] {
        let (short, notes) = extended(mode, d).unwrap();
        assert_eq!(short.face_count(), 1, "{mode:?} {d}");
        assert!(notes.is_empty(), "{mode:?} {d}: {notes:?}");
    }
}

/// #38598: a flat middle 20 wide between two bends of radius 5, 20 long, both bends cut at
/// 45° by one plane (y = 5√½ − 5), so each end edge is trimmed within its cylinder, as every
/// face of a STEP import is. The two ends share no vertex: two chains. Tangent, both picked
/// together, each runs off flat at 45° as it does alone, nothing said. The sheet's section is 20 + 2 · 5π/4 long, so
/// d on each end makes the area (20 + 5π/2 + 2d) · 20, the ends at x = ±(10 + (5 + d)√½) and
/// y = 5√½ − 5 − d√½. 10 is past the 5π/4 of cylinder left, which used to be refused; 3 is
/// short of it, which used to bend on. Up to the plane y = −5 the flat is 5√½ / √½ = 5 long.
///
/// Test change (scx's ruling): main sews a flat strip on each end, five faces and 10 + 2 · 3 = 16
/// edges. scx grows the end face itself, with no seam at the old edge: the sheet keeps its three
/// faces of four edges each, 3 · 4 − 2 = 10 edges, and each end's flat is on the face of its bend.
#[test]
fn a_tangent_extension_of_two_trimmed_ends_runs_each_off_flat() {
    let half = 0.5f64.sqrt();
    let cap = vec![
        Seg2::Arc { center: Vec2::new(10.0, -5.0), radius: 5.0, start: 0.0, sweep: FRAC_PI_2 },
        Seg2::Line { a: Vec2::new(10.0, 0.0), b: Vec2::new(-10.0, 0.0) },
        Seg2::Arc { center: Vec2::new(-10.0, -5.0), radius: 5.0, start: FRAC_PI_2, sweep: FRAC_PI_2 },
    ];
    let whole = crate::extrude_sheet(&Plane::XY, &[cap], 0.0, 20.0).unwrap();
    let (x, y) = (10.0 + 5.0 * half, 5.0 * half - 5.0);
    let level = |y: f64| SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, y, 0.0), Vec3::Y).unwrap());
    let s = crate::trim(&whole, &level(y), Vec3::new(0.0, 0.0, 10.0)).unwrap();
    assert_eq!((s.face_count(), edges(&s)), (3, 10));
    let ends = [Vec3::new(x, y, 10.0), Vec3::new(-x, y, 10.0)];

    let floor = level(-5.0);
    for (limit, d) in [(ExtendLimit::Distance(10.0), 10.0), (ExtendLimit::Distance(3.0), 3.0), (ExtendLimit::UpTo(&floor), 5.0)] {
        let (out, notes) = extend_surface_noted(&s, &ends, &with(ExtendMode::Tangent, limit, true)).unwrap_or_else(|e| panic!("{d}: {e}"));
        assert!(notes.is_empty(), "{d}: {notes:?}");
        assert_eq!((out.face_count(), edges(&out)), (3, 10), "{d}");
        let side = (22.5f64).to_radians();
        let ends_on = [1.0, -1.0].map(|way: f64| {
            // Halfway round the bend that was there, at the old edge, and a little before the new one.
            let at = [(10.0 + 5.0 * side.det_sin(), 5.0 * side.det_cos() - 5.0), (x, y), (x + 0.9 * d * half, y - 0.9 * d * half)];
            at.map(|(x, y)| out.face_at(Vec3::new(way * x, y, 10.0), 1e-6).unwrap_or_else(|| panic!("{d}: no face at ({}, {y})", way * x)))
        });
        for on in ends_on {
            assert!(on.iter().all(|f| *f == on[0]), "{d}: one end on several faces: {on:?}");
        }
        assert_ne!(ends_on[0][0], ends_on[1][0], "{d}: both ends on one face");
        let m = measure(&out).unwrap();
        let want = (20.0 + 2.5 * PI + 2.0 * d) * 20.0;
        assert!(rel(m.area, want) < 1e-6, "{d}: {} vs {want}", m.area);
        let tip = x + d * half;
        assert!((m.bbox.max.x - tip).abs() < 1e-6 && (m.bbox.min.x + tip).abs() < 1e-6, "{d}: {:?}", m.bbox);
        assert!((m.bbox.min.y - (y - d * half)).abs() < 1e-6, "{d}: {:?}", m.bbox);
    }
}

/// The planar region of `points` in z = 0.
fn floor(points: &[[f64; 2]]) -> Body {
    let pts: Vec<Vec2> = points.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    patch_region(&Plane::XY, &Region2 { outer: Loop2::polygon(&pts), holes: vec![] }).unwrap()
}

/// The square 0…20 × 0…20 of #31077, its edge x = 20.
fn square20() -> Body {
    let r =
        Region2 { outer: Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(20.0, 0.0), Vec2::new(20.0, 20.0), Vec2::new(0.0, 20.0)]), holes: vec![] };
    patch_region(&Plane::XY, &r).unwrap()
}

/// The sheet over the open chain `xz` of points (x, z), y from `y0` to `y1`.
fn over_y(xz: &[(f64, f64)], y0: f64, y1: f64) -> Body {
    let chain = xz.windows(2).map(|p| Seg2::Line { a: Vec2::new(p[0].0, p[0].1), b: Vec2::new(p[1].0, p[1].1) }).collect();
    // (its normal is x cross z, against y)
    crate::extrude_sheet(&Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z }, &[chain], -y1, -y0).unwrap()
}

/// The upright sheet on the plane through `at` along x (`Vec3::X`) or y, `len` long, over z.
fn upright_from(at: Vec3, along: Vec3, len: f64, [z0, z1]: [f64; 2]) -> Body {
    let r = Region2 { outer: Loop2::polygon(&[Vec2::new(0.0, z0), Vec2::new(len, z0), Vec2::new(len, z1), Vec2::new(0.0, z1)]), holes: vec![] };
    patch_region(&Plane { origin: at, x: along, y: Vec3::Z }, &r).unwrap()
}

/// The natural extension of `s` at `at` up to the whole of `target`: its area, and where it
/// ends past the target (the point named, the farthest, the edges), all of that end measured.
fn up_to_whole(s: &Body, at: Vec3, target: &Body) -> (f64, Option<(Vec3, f64, usize)>) {
    let (out, notes) = extend_surface_noted(s, &[at], &with(ExtendMode::Natural, ExtendLimit::UpToBody(target), true)).unwrap();
    assert_eq!(out.face_count(), 1);
    let h = out.history().unwrap();
    assert!(h.faces.iter().all(|f| f.origins.contains(&FaceOrigin::Face { operand: 0, face: 0 })), "{h:?}");
    let past = match notes.as_slice() {
        [] => None,
        [ExtendNote::EndsPastBody { at, farthest, edges, unchecked: None }] => Some((*at, *farthest, *edges)),
        other => panic!("{other:?}"),
    };
    (area(&out), past)
}

/// Up to a flat sheet, x 0…40, y 0…30, z = 0, from an upright one whose lower side (z = 4 of
/// 4…20) stands past the sheet's border: it goes down to the sheet's plane, as up to its face,
/// and the end that hangs free there is named by its middle and its distance from the sheet.
/// Across x = X, y 10…25, the sheet is 15 · 20 = 300: wholly past by 5, by 0.01 and by 360; on
/// the border (X = 40) and inside it nothing is free. Along y = 10, x 20…50, 30 · 20 = 600, a
/// third of it past the border: of its ends and the points every 30/8 between, 42.5, 46.25
/// and 50 are off the sheet, 46.25 the middle one, 50 the farthest, 10. In a hole of the sheet,
/// x 10…20, y 10…20: across x = 15, y 12…18, 6 · 20 = 120, its middle 5 from the hole's sides.
#[test]
fn a_side_past_a_flat_sheets_border_goes_to_its_plane() {
    let rect = |x0, y0, x1, y1| Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]);
    let base = patch_region(&Plane::XY, &Region2 { outer: rect(0.0, 0.0, 40.0, 30.0), holes: vec![] }).unwrap();
    let near = |got: Option<(Vec3, f64, usize)>, at: Vec3, far: f64| {
        let (p, farthest, edges) = got.unwrap();
        assert!(p.dist(at) < 1e-6 && (farthest - far).abs() < 1e-6 && edges == 1, "{p:?} {farthest} {edges}: {at:?} {far}");
    };
    for x in [45.0, 40.01, 400.0, 40.0, 30.0] {
        let s = upright_from(Vec3::new(x, 10.0, 0.0), Vec3::Y, 15.0, [4.0, 20.0]);
        let (a, past) = up_to_whole(&s, Vec3::new(x, 17.5, 4.0), &base);
        assert!(rel(a, 300.0) < 1e-9, "x = {x}: {a}");
        if x > 40.0 {
            near(past, Vec3::new(x, 17.5, 0.0), x - 40.0);
        } else {
            assert!(past.is_none(), "x = {x}: {past:?}");
        }
    }
    let s = upright_from(Vec3::new(20.0, 10.0, 0.0), Vec3::X, 30.0, [4.0, 20.0]);
    let (a, past) = up_to_whole(&s, Vec3::new(35.0, 10.0, 4.0), &base);
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    near(past, Vec3::new(46.25, 10.0, 0.0), 10.0);
    let hole = rect(10.0, 10.0, 20.0, 20.0);
    let holed = patch_region(&Plane::XY, &Region2 { outer: rect(0.0, 0.0, 40.0, 30.0), holes: vec![hole] }).unwrap();
    assert!(rel(area(&holed), 1100.0) < 1e-9);
    let s = upright_from(Vec3::new(15.0, 12.0, 0.0), Vec3::Y, 6.0, [4.0, 20.0]);
    let (a, past) = up_to_whole(&s, Vec3::new(15.0, 15.0, 4.0), &holed);
    assert!(rel(a, 120.0) < 1e-9, "{a}");
    near(past, Vec3::new(15.0, 15.0, 0.0), 5.0);
    // An upright sheet under the flat one, its lower side down: it points away, and nothing stops it.
    let below = upright_from(Vec3::new(45.0, 10.0, -30.0), Vec3::Y, 15.0, [4.0, 20.0]);
    let e = extend_surface(&below, &[Vec3::new(45.0, 17.5, -26.0)], &with(ExtendMode::Natural, ExtendLimit::UpToBody(&base), true)).unwrap_err();
    assert!(e.to_string().contains("never meets the body"), "{e}");
}

/// Where the extension has to meet the body, one that only passes beside it is a miss before
/// anything is looked for there. The flat sheet x 0…40, y 0…30 has 65 square holes, so 264 free
/// edges, more than [`MAX_BORDER_EDGES`]: Surface Extend refuses to look beside it with that
/// reason, for the sheet across x = 45, natural and as a strip at 0°; for a mutual trim it is the
/// plain miss, which lets Trim try another side. Stopped work is no miss.
#[test]
fn an_extension_that_has_to_meet_a_body_is_not_looked_for_beside_it() {
    let rect = |x0, y0, x1, y1| Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]);
    let holes = (0..13).flat_map(|i| (0..5).map(move |j| (1.0 + 3.0 * f64::from(i), 1.0 + 6.0 * f64::from(j))));
    let holes = holes.map(|(x, y)| rect(x, y, x + 1.0, y + 1.0)).collect();
    let base = patch_region(&Plane::XY, &Region2 { outer: rect(0.0, 0.0, 40.0, 30.0), holes }).unwrap();
    let s = upright_from(Vec3::new(45.0, 10.0, 0.0), Vec3::Y, 15.0, [4.0, 20.0]);
    let at = [Vec3::new(45.0, 17.5, 4.0)];
    for opts in [with(ExtendMode::Natural, ExtendLimit::UpToBody(&base), true), law(0.0, ExtendLimit::UpToBody(&base))] {
        let e = extend_surface(&s, &at, &opts).unwrap_err();
        assert!(e.to_string().contains("not supported yet: an extension that passes beside"), "{e}");
    }
}

/// A wall exactly as wide as the left leg of a U whose lower border stands 1 above the sheet: both
/// legs' extensions pass under it, and its surface, extended, stops them. It ends on the rim of the
/// left one and is continued to the right one only because that has to be parted too: 10 × 15 and
/// 10 × 22.5 more, 1375, as up to the same wall through the sheet
/// ([`extend_of_two_legs_up_to_a_spline_wall_over_one_or_between_them_reaches_both`]). Extended
/// alone past a longer right leg, the left one stops there and the right one stays whole, 1450, natural
/// and as a strip at 0°. The ends are 1 below the wall or, on the right, farther from it.
#[test]
fn legs_past_the_border_of_a_spline_wall_as_wide_as_one_of_them_end_on_its_surface() {
    let third = 10.0 / 3.0;
    let cubic = Seg2::Cubic { p0: Vec2::new(0.0, 45.0), p1: Vec2::new(third, 46.0), p2: Vec2::new(2.0 * third, 44.0), p3: Vec2::new(10.0, 45.0) };
    let through = crate::extrude_sheet(&Plane::XY, &[vec![cubic]], -5.0, 5.0).unwrap();
    let at = Plane::from_normal(Vec3::new(0.0, 0.0, 1.0), Vec3::Z).unwrap();
    let wall = crate::surface_trim::trim_keep(&through, &SplitTool::Plane(at), TrimKeep::Side(Vec3::new(5.0, 45.0, 3.0))).unwrap();
    let picks = [Vec3::new(5.0, 30.0, 0.0), Vec3::new(35.0, 30.0, 0.0)];
    for (right, at, want, ends) in [(30.0, &picks[..], 1375.0, 2), (60.0, &picks[..1], 1450.0, 1)] {
        // (a strip's surface is fitted to a tolerance)
        let ways = [(with(ExtendMode::Natural, ExtendLimit::UpToBody(&wall), true), 1e-6), (law(0.0, ExtendLimit::UpToBody(&wall)), 1e-5)];
        // One strip takes one chain of edges, so only the leg alone is extended both ways.
        for (opts, close) in ways.into_iter().take(if at.len() == 1 { 2 } else { 1 }) {
            let (out, notes) = extend_surface_noted(&u_sheet(right), at, &opts).unwrap();
            assert!(rel(area(&out), want) < close, "{right}: {}", area(&out));
            let [ExtendNote::EndsPastBody { edges, unchecked: None, .. }] = notes.as_slice() else { panic!("{right}: {notes:?}") };
            assert_eq!(*edges, ends, "{right}");
        }
    }
}

/// Beside a sheet of several faces each part goes to the face nearest it, continued. The sheet
/// over (x, z) = (0, 0), (20, 0), (40, 10), y 0…30, from an upright sheet with z 20…30:
/// - past the raised end, across x = 45, y 10…25: the plane of the raised face is at
///   10 + 5/2 = 12.5 there, 15 · 17.5 = 262.5, and (45, 12.5) lies √(5² + 2.5²) from its end;
/// - past the side, along y = 40 over all of x: 40 · 30 less the triangle 20 · 10 / 2 under the
///   raised face, 1100, on two edges, each 10 from the sheet.
///
/// Two faces in one plane are one: across x = 45 over the joint at y = 30, y 20…40, 20 · 30;
/// and right along their joint, y = 30, x 20…50, 30 · 30. Where the second face falls away
/// ((40, −10)) its plane continued would stop the first part above the first face: refused.
#[test]
fn a_side_past_a_sheet_of_several_faces_goes_to_the_nearest_ones() {
    let bent = over_y(&[(0.0, 0.0), (20.0, 0.0), (40.0, 10.0)], 0.0, 30.0);
    assert_eq!(bent.face_count(), 2);
    let end = upright_from(Vec3::new(45.0, 10.0, 0.0), Vec3::Y, 15.0, [20.0, 30.0]);
    let (a, past) = up_to_whole(&end, Vec3::new(45.0, 17.5, 20.0), &bent);
    assert!(rel(a, 262.5) < 1e-9, "{a}");
    let (at, far, edges) = past.unwrap();
    assert!(at.dist(Vec3::new(45.0, 17.5, 12.5)) < 1e-6 && (far - 5.5901699437494745).abs() < 1e-6 && edges == 1, "{at:?} {far} {edges}");
    let side = upright_from(Vec3::new(0.0, 40.0, 0.0), Vec3::X, 40.0, [20.0, 30.0]);
    let (a, past) = up_to_whole(&side, Vec3::new(20.0, 40.0, 20.0), &bent);
    assert!(rel(a, 1100.0) < 1e-9, "{a}");
    let (_, far, edges) = past.unwrap();
    assert!((far - 10.0).abs() < 1e-6 && edges == 2, "{far} {edges}");

    let two = crate::stitch(
        &[&floor(&[[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]]), &floor(&[[0.0, 30.0], [40.0, 30.0], [40.0, 60.0], [0.0, 60.0]])],
        0.0,
    )
    .unwrap();
    assert_eq!(two.face_count(), 2);
    let across = upright_from(Vec3::new(45.0, 20.0, 0.0), Vec3::Y, 20.0, [20.0, 30.0]);
    let (a, past) = up_to_whole(&across, Vec3::new(45.0, 30.0, 20.0), &two);
    assert!(rel(a, 600.0) < 1e-9 && past.is_some_and(|(_, far, _)| (far - 5.0).abs() < 1e-6), "{a} {past:?}");
    let joint = upright_from(Vec3::new(20.0, 30.0, 0.0), Vec3::X, 30.0, [20.0, 30.0]);
    let (a, past) = up_to_whole(&joint, Vec3::new(35.0, 30.0, 20.0), &two);
    assert!(rel(a, 900.0) < 1e-9 && past.is_some_and(|(_, far, _)| (far - 10.0).abs() < 1e-6), "{a} {past:?}");

    let ridge = over_y(&[(0.0, 0.0), (20.0, 0.0), (40.0, -10.0)], 0.0, 30.0);
    let e = extend_surface(&side, &[Vec3::new(20.0, 40.0, 20.0)], &with(ExtendMode::Natural, ExtendLimit::UpToBody(&ridge), true)).unwrap_err();
    assert!(e.to_string().contains("on the face nearest there"), "{e}");
}

/// Past a corner of a sheet of two faces every place is as near one face as the other, and the
/// extension ends on the first of their planes it meets, whichever face the sheet names first:
/// - faces from (30, 25) at 60° and at 110°, up to them the sheet x 0…10, y 0…20: the plane at
///   60° is at x = 30 − (25 − y) / √3, 20 · (30 − 15 / √3) = 426.795 in all, its end up to
///   25 / sin 60° = 50 / √3 from the corner; the plane at 110° is farther, 709.192;
/// - faces x = 30, y 25…35, and y = 25, x 30…40, up to them the 20 × 20 square: 20 · 30 = 600,
///   25 from the corner (the second plane runs along the extension and never meets it).
///
/// The first the same turned about a slanted axis and moved away, where rounding decides which of
/// the two is nearer.
#[test]
fn a_side_past_a_sheets_corner_does_not_depend_on_the_order_of_its_faces() {
    let short = floor(&[[0.0, 0.0], [10.0, 0.0], [10.0, 20.0], [0.0, 20.0]]);
    let faces = |a: Vec3, b: Vec3| [a, b].map(|along| upright_from(Vec3::new(30.0, 25.0, 0.0), along, 10.0, [-2.0, 2.0]));
    let turned = |b: &Body| crate::transform(b, Vec3::new(400.0, -300.0, 250.0), Vec3::ZERO, Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0), 0.7).unwrap();
    // A sheet on the extended side's middle, turned along with the rest to find the pick.
    let marker = upright_from(Vec3::new(10.0, 10.0, 0.0), Vec3::X, 1.0, [0.0, 1.0]);
    let turned_short = turned(&short);
    let pick = turned(&marker)
        .edge_faces_and_points()
        .into_iter()
        .flat_map(|(_, points)| points)
        .find(|p| turned_short.face_at(*p, 1e-6).is_some())
        .unwrap();
    let x = 21.33974596215561; // 30 − 15 / √3
    // 60° and 110° from x toward y
    let [a, b] = faces(Vec3::new(0.5, 0.8660254037844386, 0.0), Vec3::new(-0.3420201433256687, 0.9396926207859084, 0.0));
    for pair in [[&a, &b], [&b, &a]] {
        let v = crate::stitch(&pair, 0.0).unwrap();
        assert_eq!(v.face_count(), 2);
        let (got, past) = up_to_whole(&short, Vec3::new(10.0, 10.0, 0.0), &v);
        assert!(rel(got, 20.0 * x) < 1e-9, "{got}");
        let (at, far, edges) = past.unwrap();
        assert!(at.dist(Vec3::new(x, 10.0, 0.0)) < 1e-6 && (far - 28.86751345948129).abs() < 1e-6 && edges == 1, "{at:?} {far} {edges}");
        let (got, _) = up_to_whole(&turned_short, pick, &turned(&v));
        assert!(rel(got, 20.0 * x) < 1e-9, "turned: {got}");
    }
    let [a, b] = faces(Vec3::Y, Vec3::X);
    for pair in [[&a, &b], [&b, &a]] {
        let l = crate::stitch(&pair, 0.0).unwrap();
        assert_eq!(l.face_count(), 2);
        let (got, past) = up_to_whole(&square20(), Vec3::new(20.0, 10.0, 0.0), &l);
        assert!(rel(got, 600.0) < 1e-9, "{got}");
        let (at, far, edges) = past.unwrap();
        assert!(at.dist(Vec3::new(30.0, 10.0, 0.0)) < 1e-6 && (far - 25.0).abs() < 1e-6 && edges == 1, "{at:?} {far} {edges}");
    }
}

/// Beside a sheet whose faces rise, y 0…30, an upright one along y = 40 over x 0…40 goes down
/// from z = 30 to it:
/// - two faces at a right angle, (0, 20), (20, 0), (40, 20): 40 · 30 less the triangles under them,
///   20 · 20 / 2 each, 800, though past the joint each plane is as near one face as the other;
/// - a face 1 wide between two others, narrower than the points an edge is asked at lie apart,
///   (0, 0), (20, 0), (21, 0.25), (40, 9.75): 1200 less 1 · 0.25 / 2 and 19 · 10 / 2, 1104.875,
///   on three edges;
/// - (0, 0), (20, 0), (40, 10) with its bend rounded by 5: 1099.894 on the bend. The bend's
///   cylinder meets the extension at its top, off the sheet, so it can't be stopped on the bend:
///   refused, not built to the sharp corner at (20, 0), 0.137 off the bend (1100).
#[test]
fn a_side_past_a_sheet_ends_on_its_narrow_faces_too_or_is_refused() {
    let side = upright_from(Vec3::new(0.0, 40.0, 0.0), Vec3::X, 40.0, [25.0, 30.0]);
    let at = Vec3::new(20.0, 40.0, 25.0);
    for (chain, want, count) in
        [(vec![(0.0, 20.0), (20.0, 0.0), (40.0, 20.0)], 800.0, 2), (vec![(0.0, 0.0), (20.0, 0.0), (21.0, 0.25), (40.0, 9.75)], 1104.875, 3)]
    {
        let (a, past) = up_to_whole(&side, at, &over_y(&chain, 0.0, 30.0));
        assert!(rel(a, want) < 1e-9, "{want}: {a}");
        assert!(past.is_some_and(|(_, far, edges)| (far - 10.0).abs() < 1e-6 && edges == count), "{want}: {past:?}");
    }
    // The bend turns by atan(1/2), so it starts 5 · tan(atan(1/2) / 2) = 5 · (√5 − 2) short of the corner.
    let five = 2.23606797749979; // √5
    let x = 20.0 - 5.0 * (five - 2.0);
    let chain = vec![
        Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(x, 0.0) },
        Seg2::Arc { center: Vec2::new(x, 5.0), radius: 5.0, start: -FRAC_PI_2, sweep: 0.5f64.det_atan() },
        Seg2::Line { a: Vec2::new(x + five, 5.0 - 2.0 * five), b: Vec2::new(40.0, 10.0) },
    ];
    let bend = crate::extrude_sheet(&Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z }, &[chain], -30.0, 0.0).unwrap();
    assert_eq!(bend.face_count(), 3);
    let e = extend_surface(&side, &[at], &with(ExtendMode::Natural, ExtendLimit::UpToBody(&bend), true)).unwrap_err();
    assert!(matches!(&e, KernelError::Invalid(m) if m.contains("extended")), "{e}");
}

/// What an extension that meets the body in part says of the rest of its end, the 20 × 20 square
/// up to an upright sheet:
/// - at x = 30, y −5…25, z −5…5, with a slot y 13…14, z −3…3, narrower than the points an edge is
///   asked at lie apart: 600, open across the slot, 0.5 from its sides at the middle;
/// - the same wall only to y = 19.9: the corner (30, 20) is off it as well, by 0.1, and is the one
///   named, while the farthest is still the slot's 0.5;
/// - on the plane from the square's own corner (20, 0) along (1, 2), there only from 8 to 14 of the
///   √500 to (30, 20): 400 + 10 · 20 / 2 = 500. Of its points every eighth, those at 1, 2, 6 and 7
///   eighths and the end are off the sheet: 6 is the middle one, (27.5, 15), the end the
///   farthest, √500 − 14.
#[test]
fn an_end_that_leaves_the_body_between_two_points_or_starts_on_the_sheet_is_said() {
    let (s, at) = (square20(), Vec3::new(20.0, 10.0, 0.0));
    let rect = |x0, y0, x1, y1| Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]);
    let wall = |to: f64, holes| {
        let plane = Plane { origin: Vec3::new(30.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z };
        patch_region(&plane, &Region2 { outer: rect(-5.0, -5.0, to, 5.0), holes }).unwrap()
    };
    let slot = || vec![rect(13.0, -3.0, 14.0, 3.0)];
    let (a, past) = up_to_whole(&s, at, &wall(25.0, slot()));
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(30.0, 13.5, 0.0)) < 1e-6 && (far - 0.5).abs() < 1e-6 && edges == 1, "{p:?} {far} {edges}");
    assert!(up_to_whole(&s, at, &wall(25.0, vec![])).1.is_none());
    let (a, past) = up_to_whole(&s, at, &wall(19.9, slot()));
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(30.0, 20.0, 0.0)) < 1e-6 && (far - 0.5).abs() < 1e-6 && edges == 1, "{p:?} {far} {edges}");

    // With 70 square holes beside the slot, none of which the end comes near, it says the same,
    // however many free edges they make.
    let holes: Vec<Loop2> = (0..14)
        .flat_map(|i| (0..5).map(move |j| (-4.0 + 2.0 * f64::from(i), 10.0 + 2.0 * f64::from(j))))
        .map(|(y, z)| rect(y, z, y + 1.0, z + 1.0))
        .chain(slot())
        .collect();
    let plane = Plane { origin: Vec3::new(30.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z };
    let many = patch_region(&plane, &Region2 { outer: rect(-5.0, -5.0, 25.0, 20.0), holes }).unwrap();
    let (a, past) = up_to_whole(&s, at, &many);
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(30.0, 13.5, 0.0)) < 1e-6 && (far - 0.5).abs() < 1e-6 && edges == 1, "{p:?} {far} {edges}");

    let along = Vec3::new(0.4472135954999579, 0.8944271909999159, 0.0); // (1, 2) / √5
    let part = upright_from(Vec3::new(20.0, 0.0, 0.0) + along * 8.0, along, 6.0, [-2.0, 2.0]);
    let (a, past) = up_to_whole(&s, at, &part);
    assert!(rel(a, 500.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(27.5, 15.0, 0.0)) < 1e-6 && (far - 8.360679774997898).abs() < 1e-6 && edges == 1, "{p:?} {far} {edges}");
}

/// The distance said is the farthest of the places measured, not of the whole open end. The
/// square up to an upright sheet at x = 30, y −5…25, z −5…5, with a triangular hole, corners
/// (y, z) = (13, −1), (15, −1) and (13, 1): the end (z = 0) is open from y = 13 to the hole's
/// slanting side y + z = 14 at y = 14. The place measured there, the middle 13.5, is 0.5 / √2 =
/// 0.353553 from the slanting side. The end's farthest is where it is as far from y = 13 as from
/// that side, y − 13 = (14 − y) / √2: y − 13 = 1 / (1 + √2) = 0.414214, more than what was
/// measured, so that is said as the least it can be ([`ExtendNote::EndsPastBody`]).
#[test]
fn the_distance_of_an_open_end_is_the_farthest_measured() {
    let hole = Loop2::polygon(&[Vec2::new(13.0, -1.0), Vec2::new(15.0, -1.0), Vec2::new(13.0, 1.0)]);
    let outer = Loop2::polygon(&[Vec2::new(-5.0, -5.0), Vec2::new(25.0, -5.0), Vec2::new(25.0, 5.0), Vec2::new(-5.0, 5.0)]);
    let plane = Plane { origin: Vec3::new(30.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z };
    let wall = patch_region(&plane, &Region2 { outer, holes: vec![hole] }).unwrap();
    let (a, past) = up_to_whole(&square20(), Vec3::new(20.0, 10.0, 0.0), &wall);
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(30.0, 13.5, 0.0)) < 1e-6 && edges == 1, "{p:?} {edges}");
    assert!((far - 0.353553).abs() < 1e-6, "{far}");
    // The end's farthest place, by the kernel's own distance to the sheet, lies farther.
    let to_wall = wall.closest_to_points(&[0], &[[30.0, 13.414214, 0.0]]).unwrap();
    assert!((to_wall[0].as_ref().unwrap().distance - 0.414214).abs() < 1e-6);
}

/// One free edge that crosses the end twice opens it between: the square up to an upright sheet at
/// x = 30, y −150…100, z −30…30, whose hole is a single closed cubic in (y, z) from (0, 72/35)
/// back to it. Its z = −100t³ + (930/7)t² − (230/7)t + 72/35 is 0 at t = 1/10, 1/5 and 36/35, so
/// the hole reaches the end (z = 0) at y = 13 and 14 only. The hole's ends and its middle
/// (y = −125/6) are nearest the end's own corner y = 0, and the evenly spaced points lie at
/// 12.5 and 15. The point between the two, (30, 13.5), is √((y(t) − 13.5)² + z(t)²) from the
/// hole's edge, least at t = 0.108255: 0.070376. The area is 600 as without the hole.
#[test]
fn an_end_that_one_free_edge_crosses_twice_is_open_between() {
    let closed = Vec2::new(0.0, 72.0 / 35.0);
    let hole = Loop2 {
        segs: vec![Seg2::Cubic {
            p0: closed,
            p1: Vec2::new(3625.0 / 54.0, -934.0 / 105.0),
            p2: Vec2::new(-6625.0 / 54.0, 2566.0 / 105.0),
            p3: closed,
        }],
    };
    let outer = Loop2::polygon(&[Vec2::new(-150.0, -30.0), Vec2::new(100.0, -30.0), Vec2::new(100.0, 30.0), Vec2::new(-150.0, 30.0)]);
    let plane = Plane { origin: Vec3::new(30.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z };
    let wall = patch_region(&plane, &Region2 { outer, holes: vec![hole] }).unwrap();
    let (a, past) = up_to_whole(&square20(), Vec3::new(20.0, 10.0, 0.0), &wall);
    assert!(rel(a, 600.0) < 1e-9, "{a}");
    let (p, far, edges) = past.unwrap();
    assert!(p.dist(Vec3::new(30.0, 13.5, 0.0)) < 1e-3 && (far - 0.070376).abs() < 1e-3 && edges == 1, "{p:?} {far} {edges}");
}

/// A side of the extension is no end of it, also where a cut leaves a piece of the side with
/// neither end on the surface. The 20 × 20 square goes up to one solid: a round post of radius 2
/// about (25, 0), right on the line of the square's side y = 0, and behind it a wall x 40…42,
/// y 5…15, both standing on a plate whose top is 12 below. The post takes half its circle off:
/// 40 · 20 − 2π. The end is that half circle, on the post, and x = 40, y 0…20, which runs past
/// the wall by 5 at either side; of its points every 2.5, those at y = 0, 2.5, 17.5 and 20 are
/// off it, 2.5 or 17.5 the middle one. What is left of the side y = 0, x 27…40, is no end: its
/// points lie up to √((40 − 35.125)² + 5²) = 6.98 from the solid. Natural, and as a strip at 0°.
#[test]
fn a_side_left_between_two_cuts_is_no_end() {
    let post = crate::cylinder(Vec3::new(25.0, 0.0, -13.0), Vec3::Z, 2.0, 15.0).unwrap();
    let wall = crate::box_solid(Vec3::new(40.0, 5.0, -13.0), Vec3::new(42.0, 15.0, 2.0)).unwrap();
    let plate = crate::box_solid(Vec3::new(21.0, -4.0, -14.0), Vec3::new(44.0, 17.0, -12.0)).unwrap();
    let both = [post, wall].iter().fold(plate, |all, b| crate::boolean(&all, b, crate::BoolOp::Union).unwrap().unwrap());
    let (s, at) = (square20(), [Vec3::new(20.0, 10.0, 0.0)]);
    for opts in [with(ExtendMode::Natural, ExtendLimit::UpToBody(&both), true), law(0.0, ExtendLimit::UpToBody(&both))] {
        let (out, notes) = extend_surface_noted(&s, &at, &opts).unwrap();
        assert!(rel(area(&out), 800.0 - 2.0 * PI) < 1e-6, "{}", area(&out));
        let [ExtendNote::EndsPastBody { at: p, farthest, edges: 1, unchecked: None }] = notes.as_slice() else { panic!("{notes:?}") };
        assert!((p.x - 40.0).abs() < 1e-6 && ((p.y - 10.0).abs() - 7.5).abs() < 1e-6 && p.z.abs() < 1e-6, "{p:?}");
        assert!((farthest - 5.0).abs() < 1e-6, "{farthest}");
    }
}

/// Past the end of a round sheet, the round goes on: a quarter of a cylinder of radius 10
/// about y, from 45° to 135°, so out to x = 5√2, y 0…30. An upright sheet across x = 8, y 10…20,
/// z 12…20 goes down to z = √(10² − 8²) = 6: 10 · 14 = 140, that far from the sheet's end at
/// (5√2, 5√2).
#[test]
fn a_side_past_the_end_of_a_round_sheet_goes_to_its_cylinder() {
    let arc = vec![Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: FRAC_PI_4, sweep: FRAC_PI_2 }];
    let round = crate::extrude_sheet(&Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z }, &[arc], -30.0, 0.0).unwrap();
    let s = upright_from(Vec3::new(8.0, 10.0, 0.0), Vec3::Y, 10.0, [12.0, 20.0]);
    let (a, past) = up_to_whole(&s, Vec3::new(8.0, 15.0, 12.0), &round);
    assert!(rel(a, 140.0) < 1e-6, "{a}");
    let (at, far, edges) = past.unwrap();
    let end = Vec3::new(5.0 * SQRT_2, 15.0, 5.0 * SQRT_2);
    assert!(at.dist(Vec3::new(8.0, 15.0, 6.0)) < 1e-6 && (far - at.dist(end)).abs() < 1e-6 && edges == 1, "{at:?} {far} {edges}");
}

/// The square's edge x = 20 up to an upright sheet at x = 30 that stands beside it, y 25…31,
/// z −2…2: 20 · 30 = 600, natural and as a strip at 0°, its end up to 25 from the sheet; grown to
/// meet it, the sheet reaches from y = 0 to 31, 4 · 31 = 124. As a box there, it has no border to
/// go on past: refused, as before.
#[test]
fn a_strip_past_a_sheets_border_and_the_sheet_grown_to_it() {
    let s = square20();
    let at = [Vec3::new(20.0, 10.0, 0.0)];
    let beside = upright_from(Vec3::new(30.0, 25.0, 0.0), Vec3::Y, 6.0, [-2.0, 2.0]);
    for opts in [with(ExtendMode::Natural, ExtendLimit::UpToBody(&beside), true), law(0.0, ExtendLimit::UpToBody(&beside))] {
        let (out, notes) = extend_surface_noted(&s, &at, &opts).unwrap();
        assert!(rel(area(&out), 600.0) < 1e-9, "{}", area(&out));
        let [ExtendNote::EndsPastBody { at: p, farthest, edges: 1, unchecked: None }] = notes.as_slice() else { panic!("{notes:?}") };
        assert!(p.dist(Vec3::new(30.0, 10.0, 0.0)) < 1e-6 && (farthest - 25.0).abs() < 1e-6, "{p:?} {farthest}");
        let (out, grown) = extend_surface_growing_target(&s, &at, &opts).unwrap();
        let grown = grown.unwrap();
        assert!(rel(area(&out), 600.0) < 1e-9 && rel(area(&grown), 124.0) < 1e-9, "{} {}", area(&out), area(&grown));
    }
    let block = crate::box_solid(Vec3::new(30.0, 25.0, -2.0), Vec3::new(34.0, 31.0, 2.0)).unwrap();
    let e = extend_surface(&s, &at, &with(ExtendMode::Natural, ExtendLimit::UpToBody(&block), true)).unwrap_err();
    assert!(e.to_string().contains("never meets the body"), "{e}");
}

/// Two surfaces that trim each other have to meet: one that would only pass beside a sheet of
/// two faces is refused, though an extension up to that sheet builds. A guard: it was refused in
/// these words before an extension went beside a sheet, too.
#[test]
fn a_mutual_trim_does_not_reach_beside_a_sheet() {
    let bent = over_y(&[(0.0, 0.0), (20.0, 0.0), (40.0, 10.0)], 0.0, 30.0);
    let side = upright_from(Vec3::new(5.0, 40.0, 0.0), Vec3::X, 30.0, [20.0, 30.0]);
    let (a, _) = up_to_whole(&side, Vec3::new(20.0, 40.0, 20.0), &bent);
    // 30 · 30 less the triangle under the raised face from x = 20 to 35: 15 · 7.5 / 2.
    assert!(rel(a, 900.0 - 56.25) < 1e-9, "{a}");
    let keep = (TrimKeep::Side(Vec3::new(10.0, 15.0, 0.0)), TrimKeep::Side(Vec3::new(20.0, 40.0, 25.0)));
    let e = crate::mutual_trim(&bent, &side, keep.0, keep.1, true).unwrap_err();
    assert!(e.to_string().contains("never meets the body"), "{e}");
}

fn law(angle_deg: f64, limit: ExtendLimit) -> ExtendOptions {
    ExtendOptions { mode: ExtendMode::Law, limit, neighbours: true, angle: angle_deg.to_radians() }
}

/// A flat U on z = 0: legs x 0…10 and 30…40 up from a base x 0…40, y −10…0, the left one to y = 30
/// and the right one to y = `right`.
fn u_sheet(right: f64) -> Body {
    let corners = [[0.0, -10.0], [40.0, -10.0], [40.0, right], [30.0, right], [30.0, 0.0], [10.0, 0.0], [10.0, 30.0], [0.0, 30.0]];
    let outer = Loop2::polygon(&corners.map(|c| Vec2::new(c[0], c[1])));
    patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap()
}
