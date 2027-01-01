//! Mutual trims whose sheets end beside each other: which end is extended, and where it then ends (main's
//! tests, the numbers worked out by hand there).

use std::f64::consts::PI;

use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::surface_extend::{ExtendLimit, ExtendMode, ExtendOptions, extend_surface};
use crate::surface_trim::*;
use crate::{Body, extrude_sheet, measure, patch_region, stitch};

fn natural(limit: ExtendLimit<'_>) -> ExtendOptions<'_> {
    ExtendOptions { mode: ExtendMode::Natural, limit, neighbours: true, angle: 0.0 }
}

/// How many edges only one face uses.
fn free_edges(b: &Body) -> usize {
    (0..b.edge_count()).filter(|e| b.topology().edge_uses(*e).is_some_and(|u| u.len() == 1)).count()
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-12)
}

fn rect(plane: &Plane, u0: f64, v0: f64, u1: f64, v1: f64) -> Body {
    let outer = Loop2::polygon(&[Vec2::new(u0, v0), Vec2::new(u1, v0), Vec2::new(u1, v1), Vec2::new(u0, v1)]);
    patch_region(plane, &Region2 { outer, holes: vec![] }).unwrap()
}

fn area(b: &Body) -> f64 {
    measure(b).unwrap().area
}

/// `a` and `b` trimmed by each other, extended at every side ([`mutual_trim_noted`]), and of each
/// whether a side of it was left short.
fn at_every_side(a: &Body, b: &Body, keep_a: TrimKeep, keep_b: TrimKeep) -> (Body, Body, [bool; 2]) {
    let (ta, tb, further) = mutual_trim_noted(a, b, keep_a, keep_b, true, ShortSides::Every).unwrap();
    let left_short = ["first", "second"].map(|name| further.iter().any(|side| side.surface == name && side.left_short.is_some()));
    (ta, tb, left_short)
}

/// A folded sheet, (x, z) = (−6, 2) (0, 8) (8, 4), y = 2…8, over a sheet of three faces, a floor
/// z = 0 from x = −4 to 20, a wall up to z = 9.5 there and a ceiling back to x = 2. The left end is
/// the nearest side: √8 from the floor's end, against 4 from the right end down to the floor and
/// 3.5 from the middle of the right leg's sides up to the ceiling. It runs on to z = 0 at x = −8,
/// 4 past the floor's end. Surface Extend takes it there, 6 · (8√2 + √(8² + 4²)), but beside the
/// floor it has nothing to trim by: it is left as it was, which is said, and the right end alone
/// goes down to (16, 0). The folded sheet is then 6 · (6√2 + √(16² + 8²)), and the floor keeps
/// x = −4…16, 120. With the nearest side only, the trim is refused.
#[test]
fn a_nearest_side_that_only_passes_beside_a_sheet_is_left_and_the_other_end_extended() {
    let xz = Plane::new(Vec3::new(0.0, 8.0, 0.0), Vec3::X, Vec3::Z).unwrap();
    let over = |chain: &[(f64, f64)]| {
        let lines = chain.windows(2).map(|p| Seg2::Line { a: Vec2::new(p[0].0, p[0].1), b: Vec2::new(p[1].0, p[1].1) }).collect();
        extrude_sheet(&xz, &[lines], 0.0, 6.0).unwrap()
    };
    let folded = over(&[(-6.0, 2.0), (0.0, 8.0), (8.0, 4.0)]);
    let room = over(&[(-4.0, 0.0), (20.0, 0.0), (20.0, 9.5), (2.0, 9.5)]);
    assert_eq!((folded.face_count(), room.face_count()), (2, 3));
    let (diagonal, leg) = (2.0_f64.sqrt(), 5.0_f64.sqrt());

    let past = extend_surface(&folded, &[Vec3::new(-6.0, 5.0, 2.0)], &natural(ExtendLimit::UpToBody(&room))).unwrap();
    assert!(rel(area(&past), 6.0 * (8.0 * diagonal + 4.0 * leg)) < 1e-6, "{}", area(&past));

    let (kf, kr) = (TrimKeep::Side(Vec3::new(0.0, 5.0, 8.0)), TrimKeep::Side(Vec3::new(0.0, 5.0, 0.0)));
    let want = 6.0 * (6.0 * diagonal + 8.0 * leg);
    let (tf, tr, missed) = at_every_side(&folded, &room, kf, kr);
    assert!(rel(area(&tf), want) < 1e-6 && rel(area(&tr), 120.0) < 1e-6, "{} {} vs {want} 120", area(&tf), area(&tr));
    assert_eq!(missed, [true, false]);
    let (tr, tf, missed) = at_every_side(&room, &folded, kr, kf);
    assert!(rel(area(&tf), want) < 1e-6 && rel(area(&tr), 120.0) < 1e-6, "{} {} vs {want} 120", area(&tf), area(&tr));
    assert_eq!(missed, [false, true]);

    // Told as the side let go, with the one extended instead, and nothing else.
    let (_, _, further) = mutual_trim_noted(&folded, &room, kf, kr, true, ShortSides::Every).unwrap();
    let [left, right] = further.as_slice() else { panic!("{further:?}") };
    assert!(
        (left.at.unwrap() - Vec3::new(-6.0, 5.0, 2.0)).len() < 1e-9 && (right.at.unwrap() - Vec3::new(8.0, 5.0, 4.0)).len() < 1e-9,
        "{further:?}"
    );
    assert!(left.nearest_let_go && left.note().unwrap().contains("never meets the body") && right.left_short.is_none(), "{further:?}");

    let e = mutual_trim_noted(&folded, &room, kf, kr, true, ShortSides::Nearest).unwrap_err();
    assert!(e.to_string().contains("never meets the body"), "{e}");
}

/// Where every end would only pass beside the other sheet, the trim is refused in either order. The
/// folded sheet (x, z) = (−6, 2) (0, 8) (5, 2.5), y = 2…8, stands over a sheet (−4, 0) (0, −1) (4, 0).
/// Its right end is the nearest: 2.69 from (4, 0), against √8 from (−4, 0) at the left. Run on, the
/// right leg z = 8 − 1.1x comes to the right face's plane z = (x − 4)/4 at x = 20/3, and the left leg
/// z = x + 8 to the left one's z = −(x + 4)/4 at x = −7.2, both past the sheet's ends at x = ±4.
#[test]
fn a_folded_sheet_with_both_ends_beside_the_other_is_refused() {
    let xz = Plane::new(Vec3::new(0.0, 8.0, 0.0), Vec3::X, Vec3::Z).unwrap();
    let over = |chain: &[(f64, f64)]| {
        let lines = chain.windows(2).map(|p| Seg2::Line { a: Vec2::new(p[0].0, p[0].1), b: Vec2::new(p[1].0, p[1].1) }).collect();
        extrude_sheet(&xz, &[lines], 0.0, 6.0).unwrap()
    };
    let folded = over(&[(-6.0, 2.0), (0.0, 8.0), (5.0, 2.5)]);
    let bowl = over(&[(-4.0, 0.0), (0.0, -1.0), (4.0, 0.0)]);
    let (kf, kb) = (TrimKeep::Side(Vec3::new(0.0, 5.0, 8.0)), TrimKeep::Side(Vec3::new(0.0, 5.0, -1.0)));
    for sides in [ShortSides::Every, ShortSides::Nearest] {
        for (a, b, ka, kb) in [(&folded, &bowl, kf, kb), (&bowl, &folded, kb, kf)] {
            let e = mutual_trim_noted(a, b, ka, kb, true, sides).unwrap_err();
            assert!(e.to_string().contains("never meets the body"), "{sides:?}: {e}");
        }
    }
}

/// A further end extended together with one that does come down on the other sheet keeps the shape
/// it has had since #37839, also where it ends beside the sheet: the face under the one end,
/// continued, stops both. The folded sheet (x, z) = (−5, 3) (0, 8) (8, 1), y = 2…8, over the floor
/// z = 0, x = −4…20, of a sheet of three faces: its right end comes down at x = 64/7 and its left one
/// runs on to x = −8, 4 past the floor's end. The folded sheet is 6 · (8√2 + √((64/7)² + 8²)) and the
/// floor keeps x = −4…64/7, 6 · 92/7.
#[test]
fn a_further_end_extended_with_one_that_meets_a_sheet_keeps_its_shape() {
    let xz = Plane::new(Vec3::new(0.0, 8.0, 0.0), Vec3::X, Vec3::Z).unwrap();
    let over = |chain: &[(f64, f64)]| {
        let lines = chain.windows(2).map(|p| Seg2::Line { a: Vec2::new(p[0].0, p[0].1), b: Vec2::new(p[1].0, p[1].1) }).collect();
        extrude_sheet(&xz, &[lines], 0.0, 6.0).unwrap()
    };
    let folded = over(&[(-5.0, 3.0), (0.0, 8.0), (8.0, 1.0)]);
    let room = over(&[(-4.0, 0.0), (20.0, 0.0), (20.0, 9.5), (2.0, 9.5)]);
    let foot = 64.0_f64 / 7.0;
    let want = [6.0 * (8.0 * 2.0_f64.sqrt() + (foot * foot + 64.0).sqrt()), 6.0 * (4.0 + foot)];
    let (kf, kr) = (TrimKeep::Side(Vec3::new(0.0, 5.0, 8.0)), TrimKeep::Side(Vec3::new(0.0, 5.0, 0.0)));
    let (tf, tr, first) = at_every_side(&folded, &room, kf, kr);
    let (sr, sf, second) = at_every_side(&room, &folded, kr, kf);
    for (tf, tr, missed) in [(tf, tr, first), (sf, sr, second)] {
        assert!(rel(area(&tf), want[0]) < 1e-6 && rel(area(&tr), want[1]) < 1e-6, "{} {} vs {want:?}", area(&tf), area(&tr));
        assert_eq!(missed, [false, false]);
    }
}

/// The plane x = `x` as a sheet over y `y0…y1`, z `z0…z1`.
fn wall_at(x: f64, y0: f64, y1: f64, z0: f64, z1: f64) -> Body {
    let yz = Plane::new(Vec3::new(x, 0.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
    rect(&yz, y0, z0, y1, z1)
}

/// An arch along y = 2…8 on the circle of radius 5 about (x, z) = (0, `cz`): one face for
/// each arc of `arcs` (its start angle from +x toward +z, and its sweep), end to end. Each arc
/// is extruded alone and the faces sewn, since one extrusion makes arcs of one circle one face.
fn arch(cz: f64, arcs: &[(f64, f64)]) -> Body {
    // x across, z up; the plane's normal is −y, so −8…−2 along it is y = 8…2.
    let xz = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).unwrap();
    let faces: Vec<Body> = arcs
        .iter()
        .map(|(start, sweep)| {
            let arc = vec![Seg2::Arc { center: Vec2::new(0.0, cz), radius: 5.0, start: *start, sweep: *sweep }];
            extrude_sheet(&xz, &[arc], -8.0, -2.0).unwrap()
        })
        .collect();
    let a = match faces.as_slice() {
        [one] => one.clone(),
        many => stitch(&many.iter().collect::<Vec<_>>(), 0.0).unwrap(),
    };
    assert_eq!(a.face_count(), arcs.len());
    a
}

/// A sheet of two faces beside the part is no more there to meet than one of one face: the quarter
/// arch of [`a_kept_part_is_extended_at_an_end_of_its_own`] and a floor over y = 10…20 that rises
/// at 45° from x = 10. Surface Extend up to the whole of it stops on the floor's surface,
/// continued, which is no joint for a trim: the quarter is left as it is, and why is told.
#[test]
fn a_kept_part_is_not_extended_beside_a_sheet_of_two_faces() {
    let (whole, quarter) = (arch(1.0, &[(0.0, 7.0 / 6.0 * PI)]), arch(1.0, &[(0.0, PI / 2.0)]));
    let xz = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).unwrap();
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) };
    let floor = |x0: f64| extrude_sheet(&xz, &[vec![line([x0, 0.0], [10.0, 0.0]), line([10.0, 0.0], [14.0, 4.0])]], -20.0, -10.0).unwrap();
    let (sheet, part) = (floor(-10.0), floor(0.0));
    assert_eq!(sheet.face_count(), 2);
    let at = [Vec3::new(5.0, 5.0, 1.0)];
    let past = extend_surface(&quarter, &at, &natural(ExtendLimit::UpToBody(&sheet))).unwrap();
    assert!(rel(area(&past), 30.0 * (PI / 2.0 + 0.2_f64.det_asin())) < 1e-9, "{}", area(&past));
    let (grown, told) = kept_ends_to_meet([&quarter, &whole, &whole], [&part, &sheet, &sheet]).unwrap();
    assert!(grown.iter().all(Option::is_none), "{told:?}");
    let [side] = told.as_slice() else { panic!("{told:?}") };
    assert!(side.at.is_some_and(|p| (p - at[0]).len() < 1e-9) && side.left_short.is_some(), "{side:?}");
}

/// Surface Extend up to a whole sheet beside an arch, whose circle meets the sheet's surface short of
/// a full turn: the quarter and the half arch of radius 5 about z = 1 (y = 2…8), from x = 5 down to
/// z = 0, asin(1/5) of the circle on. The longest extension the search builds is the full turn, its
/// far end back on the arch, and still ends on the floor's surface there: over y = 10…20 a floor of
/// one face, one that lies right of the circle's middle only, and one of two level faces. A solid
/// beside the arch has no border to run on past, and is not reached.
#[test]
fn an_arch_beside_a_sheet_ends_on_its_surface_short_of_a_full_turn() {
    let low = 0.2_f64.det_asin();
    let right = rect(&Plane::XY, 0.0, 10.0, 10.0, 20.0);
    let level = stitch(&[&rect(&Plane::XY, -10.0, 10.0, 0.0, 20.0), &right], 0.0).unwrap();
    assert_eq!(level.face_count(), 2);
    let at = [Vec3::new(5.0, 5.0, 1.0)];
    for sweep in [PI / 2.0, PI] {
        let arch = arch(1.0, &[(0.0, sweep)]);
        for (what, sheet) in [("one face", &rect(&Plane::XY, -10.0, 10.0, 10.0, 20.0)), ("right", &right), ("two level faces", &level)] {
            let out = extend_surface(&arch, &at, &natural(ExtendLimit::UpToBody(sheet))).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert!(rel(area(&out), 30.0 * (sweep + low)) < 1e-9, "{what}: {}", area(&out));
        }
        let solid = crate::build::box_solid(Vec3::new(-10.0, 10.0, -2.0), Vec3::new(10.0, 20.0, 0.0)).unwrap();
        extend_surface(&arch, &at, &natural(ExtendLimit::UpToBody(&solid))).unwrap_err();
    }
}

/// #44302: a flat floor that crosses a half-cylinder wall at its two sides while stopping
/// short of the wall in the middle is extended at its far edge when `extend` and
/// `ShortSides::Every` are on, closing the open slot in either argument order, while
/// `extend = false`, `ShortSides::Nearest`, and a narrow wall on a wide floor stay unchanged.
#[test]
fn mutual_trim_extends_crossing_floor_to_close_curved_wall_slot() {
    let half_wall = || {
        let arc = vec![Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: 0.0, sweep: std::f64::consts::PI }];
        extrude_sheet(&Plane::XY, &[arc], -10.0, 20.0).unwrap()
    };
    let floor = rect(&Plane::XY, -20.0, 0.0, 20.0, 10.0);
    let wall = half_wall();
    let kf = TrimKeep::Side(Vec3::new(0.0, 5.0, 0.0));
    let kw = TrimKeep::Side(Vec3::new(0.0, 20.0, 10.0));
    let half_disc = 0.5 * std::f64::consts::PI * 20.0 * 20.0;
    let upper_wall = 20.0 * std::f64::consts::PI * 20.0;

    // Both argument orders close the slot cleanly into the exact half-disc + upper wall.
    let (tf, tw, notes) = mutual_trim_noted(&floor, &wall, kf, kw, true, ShortSides::Every).unwrap();
    assert!(notes.iter().all(|n| n.note().is_none()), "{notes:?}");
    assert!(rel(area(&tf), half_disc) < 1e-5, "floor area {}", area(&tf));
    assert!(rel(area(&tw), upper_wall) < 1e-5, "wall area {}", area(&tw));
    let sewn = stitch(&[&tf, &tw], 0.0).unwrap();
    assert_eq!(free_edges(&sewn), 4, "only outer perimeter stays open");

    let (tw2, tf2, notes2) = mutual_trim_noted(&wall, &floor, kw, kf, true, ShortSides::Every).unwrap();
    assert!(notes2.iter().all(|n| n.note().is_none()), "{notes2:?}");
    assert!(rel(area(&tf2), half_disc) < 1e-5, "reversed floor area {}", area(&tf2));
    assert!(rel(area(&tw2), upper_wall) < 1e-5, "reversed wall area {}", area(&tw2));

    // Asymmetric floor still maps its clipped far edge back to the original edge.
    let asym = rect(&Plane::XY, -20.0, 0.0, 25.0, 10.0);
    let (tfa, _, notes_a) = mutual_trim_noted(&asym, &wall, kf, kw, true, ShortSides::Every).unwrap();
    assert!(notes_a.iter().all(|n| n.note().is_none()), "{notes_a:?}");
    assert!(rel(area(&tfa), half_disc) < 1e-5, "asymmetric floor area {}", area(&tfa));

    // Three-face stitched coplanar floor extends all three pieces across the middle slot.
    let three_floor =
        stitch(&[&rect(&Plane::XY, -20.0, 0.0, -5.0, 10.0), &rect(&Plane::XY, -5.0, 0.0, 5.0, 10.0), &rect(&Plane::XY, 5.0, 0.0, 20.0, 10.0)], 0.0)
            .unwrap();
    let (tf3, _, notes3) = mutual_trim_noted(&three_floor, &wall, kf, kw, true, ShortSides::Every).unwrap();
    assert!(notes3.iter().all(|n| n.note().is_none()), "{notes3:?}");
    assert!(rel(area(&tf3), half_disc) < 1e-5, "3-face stitched floor area {}", area(&tf3));

    // Floor stopping short on both +y and -y inside a full cylinder closes into the full disc.
    let full_cyl = {
        let a1 = vec![Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: 0.0, sweep: std::f64::consts::PI }];
        let a2 = vec![Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: std::f64::consts::PI, sweep: std::f64::consts::PI }];
        stitch(&[&extrude_sheet(&Plane::XY, &[a1], -10.0, 20.0).unwrap(), &extrude_sheet(&Plane::XY, &[a2], -10.0, 20.0).unwrap()], 0.0).unwrap()
    };
    let strip = rect(&Plane::XY, -20.0, -10.0, 20.0, 10.0);
    let (t_disc, _, notes_full) = mutual_trim_noted(&strip, &full_cyl, TrimKeep::Side(Vec3::ZERO), kw, true, ShortSides::Every).unwrap();
    assert!(notes_full.iter().all(|n| n.note().is_none()), "{notes_full:?}");
    assert!(rel(area(&t_disc), 2.0 * half_disc) < 1e-5, "full disc area {}", area(&t_disc));

    // With extend = false or ShortSides::Nearest, the floor is left unextended (~382.64 mm^2).
    let (tf_no, _, _) = mutual_trim_noted(&floor, &wall, kf, kw, false, ShortSides::Every).unwrap();
    assert!(area(&tf_no) < 390.0 && area(&tf_no) > 375.0, "extend=false area {}", area(&tf_no));
    let (tf_near, _, _) = mutual_trim_noted(&floor, &wall, kf, kw, true, ShortSides::Nearest).unwrap();
    assert!(area(&tf_near) < 390.0 && area(&tf_near) > 375.0, "Nearest area {}", area(&tf_near));

    // Narrow wall crossing a wider floor is NOT widened sideways.
    let wide_floor = rect(&Plane::XY, -20.0, -10.0, 20.0, 10.0);
    let narrow_wall = wall_at(0.0, -10.0, 10.0, -5.0, 10.0);
    let (tw_f, tw_w, _) = mutual_trim_noted(
        &wide_floor,
        &narrow_wall,
        TrimKeep::Side(Vec3::new(0.0, 5.0, 0.0)),
        TrimKeep::Side(Vec3::new(0.0, 0.0, 5.0)),
        true,
        ShortSides::Every,
    )
    .unwrap();
    assert!(rel(area(&tw_f), 400.0) < 1e-6, "wide floor {}", area(&tw_f));
    assert!(rel(area(&tw_w), 200.0) < 1e-6, "narrow wall must not widen: {}", area(&tw_w));

    // Slanted narrow trapezoid wall (wider at top than bottom) crossing a wider floor is also
    // NOT widened sideways because its slanted sides' top endpoints do not lie on the cut line.
    let xz = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).unwrap();
    let trap_pts = [Vec2::new(-8.0, -5.0), Vec2::new(8.0, -5.0), Vec2::new(12.0, 10.0), Vec2::new(-12.0, 10.0)];
    let trap_wall = patch_region(&xz, &Region2 { outer: Loop2::polygon(&trap_pts), holes: vec![] }).unwrap();
    let (_, tw_trap, _) = mutual_trim_noted(
        &wide_floor,
        &trap_wall,
        TrimKeep::Side(Vec3::new(0.0, 5.0, 0.0)),
        TrimKeep::Side(Vec3::new(0.0, 0.0, 5.0)),
        true,
        ShortSides::Every,
    )
    .unwrap();
    let want_trap = 640.0 / 3.0;
    assert!(rel(area(&tw_trap), want_trap) < 1e-5, "slanted narrow wall must not widen: {} vs {want_trap}", area(&tw_trap));

    // Both surfaces crossing with bounded middle slots (a flat floor short of a half-cylinder
    // wall, and that wall short at its bottom of an arched floor): both extensions survive in
    // the final pair. Here a half-cylinder wall along Z with a rectangular cutout in its lower
    // half (stopping short of z = 0 in the middle? Even simpler: two perpendicular half-cylinders
    // or a notched floor + notched wall). Use a flat floor [-20, 20] x [0, 10] and a curved
    // wall extruded from z = -10..20 whose bottom is trimmed at z = 0 on the sides while
    // keeping its top — already tested above; test both planar triangles with bounded slots via
    // two curved sheets: cylinder 1 (x^2 + y^2 = 20^2, y >= 0, z in [-20, 10]) and cylinder 2
    // (x^2 + z^2 = 20^2, z >= 0, y in [-20, 10]). Each crosses the other at its two sides and
    // stops short in the middle (y = 10 vs y = 20, and z = 10 vs z = 20).
    let cyl_y =
        extrude_sheet(&Plane::XY, &[vec![Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: 0.0, sweep: std::f64::consts::PI }]], -20.0, 10.0)
            .unwrap();
    let cyl_z =
        extrude_sheet(&xz, &[vec![Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: 0.0, sweep: std::f64::consts::PI }]], -10.0, 20.0).unwrap();
    let (tc1, tc2, notes_both) = mutual_trim_noted(
        &cyl_y,
        &cyl_z,
        TrimKeep::Side(Vec3::new(0.0, 20.0, -5.0)),
        TrimKeep::Side(Vec3::new(0.0, -5.0, 20.0)),
        true,
        ShortSides::Every,
    )
    .unwrap();
    assert!(notes_both.iter().all(|n| n.note().is_none()), "both-short notes: {notes_both:?}");
    let sewn_both = stitch(&[&tc1, &tc2], 0.0).unwrap();
    // Both cylinders meet all along their intersection curve (z = y for x in [-20, 20]):
    // only the 6 outer perimeter edges (3 on each cylinder: two straight ends + one back arc) stay open.
    assert_eq!(free_edges(&sewn_both), 6, "both extensions must stay closed along the seam");
}
