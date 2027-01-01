//! Faces that go back to their surface's own bounds stay sewn to the faces beside them, or are said to be
//! apart (main's tests, the numbers worked out by hand there).

use std::f64::consts::PI;

use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::history::Change;
use crate::surface_bounds::BoundsApart;
use crate::surface_extend::*;
use crate::{Body, KernelError, SplitTool, measure, patch_region};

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

/// Whether `b` has an edge of `uses` face uses from `p` to `q` (either way).
fn edge_between(b: &Body, p: Vec3, q: Vec3, uses: usize) -> bool {
    let t = b.topology();
    (0..t.edge_count()).any(|e| {
        let ends = t.edge_vertices(e).map(|v| v.map(|v| b.vertex_point(v as usize)));
        let Some([Some(a), Some(z)]) = ends else { return false };
        let same = (a.dist(p) < 1e-6 && z.dist(q) < 1e-6) || (a.dist(q) < 1e-6 && z.dist(p) < 1e-6);
        same && t.edge_uses(e).is_some_and(|u| u.len() == uses)
    })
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

/// The two arcs of [`parabola_pair`].
fn parabola_spans() -> [Seg2; 2] {
    let v = Vec2::new;
    let c = |p0, p1, p2, p3| Seg2::Cubic { p0, p1, p2, p3 };
    [c(v(0.0, 0.0), v(8.0, 4.0), v(16.0, 4.0), v(24.0, 0.0)), c(v(24.0, 0.0), v(28.0, 8.0), v(28.0, 16.0), v(24.0, 24.0))]
}

/// The plane square to `n`, `d` along it from the origin, as a trim's tool.
fn across(n: Vec3, d: f64) -> SplitTool<'static> {
    SplitTool::Plane(Plane::from_normal(n * d, n).unwrap())
}

/// The faces of the edges at `at` back on their bounds, with what is said of it.
fn back(b: &Body, at: &[Vec3]) -> (Body, Vec<ExtendNote>) {
    extend_surface_noted(b, at, &with(ExtendMode::Natural, ExtendLimit::Bounds, true)).unwrap()
}

/// The faces, shells and edges of `b`.
fn counts(b: &Body) -> (usize, usize, usize) {
    (b.face_count(), b.shell_count(), edges(b))
}

/// Every order of three things.
const ORDERS: [[usize; 3]; 6] = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];

/// #34039's sheet: the parabola y = x (24 − x) / 48 from (0, 0) to (24, 0) (its quadratic
/// Bézier (0, 0), (12, 6), (24, 0) raised to the cubic (0, 0), (8, 4), (16, 4), (24, 0)), and
/// the same arc turned a quarter about (24, 0) up to (24, 24), extruded 0…20 along Z and cut
/// at z = 10: two faces sewn along x = 24, y = 0 from z = 0 to 10. Each arc is
/// L = ∫₀²⁴ √(1 + (1/2 − x/24)²) dx = 48 ∫₀^½ √(1 + t²) dt = 6√5 + 24 asinh(1/2)
/// = 24.965491666…; the sheet as cut is 2 · 10 L. Returns it and L.
fn parabola_pair() -> (Body, f64) {
    let sheet = crate::extrude_sheet(&Plane::XY, &[parabola_spans().to_vec()], 0.0, 20.0).unwrap();
    let half = crate::trim(&sheet, &across(Vec3::Z, 10.0), Vec3::new(12.0, 3.0, 5.0)).unwrap();
    let l = 6.0 * 5f64.sqrt() + 24.0 * 0.5f64.det_asinh();
    assert_eq!((half.face_count(), half.shell_count()), (2, 1));
    assert!(rel(area(&half), 20.0 * l) < 1e-7, "{} vs {}", area(&half), 20.0 * l);
    (half, l)
}

/// #34039: both faces' top edges back to the bounds in one feature, each face back on its own
/// surface's box (0…20 high): 2 · 20 L, the two faces sewn along the whole of x = 24, y = 0
/// (z 0…20), one shell of 4 + 4 − 1 = 7 edges. Before, refused ("not supported yet"). Both
/// faces are the faces they were, bounded differently. Picked again, they are refused: already
/// on their bounds.
#[test]
fn two_faces_go_back_to_their_bounds_sewn_along_their_seam() {
    let (half, l) = parabola_pair();
    let bounds = with(ExtendMode::Natural, ExtendLimit::Bounds, true);
    let tops = [Vec3::new(12.0, 3.0, 10.0), Vec3::new(27.0, 12.0, 10.0)];
    let back = extend_surface(&half, &tops, &bounds).unwrap();
    assert!(rel(area(&back), 40.0 * l) < 1e-7, "{} vs {}", area(&back), 40.0 * l);
    assert_eq!((back.face_count(), back.shell_count(), edges(&back)), (2, 1, 7));
    assert!(edge_between(&back, Vec3::new(24.0, 0.0, 0.0), Vec3::new(24.0, 0.0, 20.0), 2), "the seam is sewn all along");
    let changes: Vec<Change> = back.history().unwrap().faces.iter().map(|f| f.change).collect();
    assert_eq!(changes, [Change::Modified, Change::Modified]);
    let again = [Vec3::new(12.0, 3.0, 20.0), Vec3::new(27.0, 12.0, 20.0)];
    assert!(extend_surface(&back, &again, &bounds).unwrap_err().to_string().contains("already lies on its surface's bounds"));
}

/// One face of #34039's sheet back to its bounds stays sewn to the other: 10 L + 20 L = 30 L,
/// one shell, the seam shared from z = 0 to 10 and the untrimmed face's side free on from 10
/// to 20 (its side split at the other face's corner): 4 + 1 + 4 − 1 = 8 edges. Before, the
/// face was untrimmed apart from the other: two shells. Only the picked face changed.
#[test]
fn one_face_back_to_its_bounds_stays_sewn_to_the_face_beside_it() {
    let (half, l) = parabola_pair();
    let bounds = with(ExtendMode::Natural, ExtendLimit::Bounds, true);
    let back = extend_surface(&half, &[Vec3::new(12.0, 3.0, 10.0)], &bounds).unwrap();
    assert!(rel(area(&back), 30.0 * l) < 1e-7, "{} vs {}", area(&back), 30.0 * l);
    assert_eq!((back.face_count(), back.shell_count(), edges(&back)), (2, 1, 8));
    let (low, mid, top) = (Vec3::new(24.0, 0.0, 0.0), Vec3::new(24.0, 0.0, 10.0), Vec3::new(24.0, 0.0, 20.0));
    assert!(edge_between(&back, low, mid, 2) && edge_between(&back, mid, top, 1), "sewn up to z = 10, free above");
    let mut changes: Vec<Change> = back.history().unwrap().faces.iter().map(|f| f.change).collect();
    changes.sort_by_key(|c| *c == Change::Modified);
    assert_eq!(changes, [Change::Kept, Change::Modified]);
}

/// #34039 on three faces: the spans of [`spline_spans`] are congruent (the second the first
/// mirrored in x = 15, the third the first moved 30 along x), so each is a third of the sheet
/// `A`, cut at z = 10 to `A / 2`. The middle one back to its bounds: `A / 2 + A / 6`; the two
/// ends: `A / 2 + A / 3`. Either way one shell, every seam shared as before.
#[test]
fn faces_of_three_go_back_to_their_bounds_sewn_to_the_rest() {
    let whole = area(&spline_spans());
    let cut = SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, 0.0, 10.0), Vec3::Z).unwrap());
    let half = crate::trim(&spline_spans(), &cut, Vec3::new(7.5, 2.5, 5.0)).unwrap();
    assert_eq!((half.face_count(), edges(&half)), (3, 10));
    assert!(rel(area(&half), whole / 2.0) < 1e-7);
    let bounds = with(ExtendMode::Natural, ExtendLimit::Bounds, true);
    let middle = extend_surface(&half, &[Vec3::new(22.5, 2.5, 10.0)], &bounds).unwrap();
    assert!(rel(area(&middle), whole * 2.0 / 3.0) < 1e-7, "{} vs {}", area(&middle), whole * 2.0 / 3.0);
    let ends = extend_surface(&half, &[Vec3::new(7.5, 2.5, 10.0), Vec3::new(37.5, 2.5, 10.0)], &bounds).unwrap();
    assert!(rel(area(&ends), whole * 5.0 / 6.0) < 1e-7, "{} vs {}", area(&ends), whole * 5.0 / 6.0);
    // Cut, 3 · 4 edges less the 2 seams: 10. The middle back: its two seams split at z = 10,
    // 6 + 4 + 4 − 2 = 12; the ends back: one seam of each split, 5 + 4 + 5 − 2 = 12.
    for (out, what, modified) in [(&middle, "middle", 1), (&ends, "ends", 2)] {
        assert_eq!((out.face_count(), out.shell_count(), edges(out)), (3, 1, 12), "{what}");
        let changes: Vec<Change> = out.history().unwrap().faces.iter().map(|f| f.change).collect();
        assert_eq!(changes.iter().filter(|c| **c == Change::Modified).count(), modified, "{what}: {changes:?}");
        assert_eq!(changes.iter().filter(|c| **c == Change::Kept).count(), 3 - modified, "{what}: {changes:?}");
        for (x, y) in [(15.0, 5.0), (30.0, 0.0)] {
            assert!(edge_between(out, Vec3::new(x, y, 0.0), Vec3::new(x, y, 10.0), 2), "{what}: the seam at x = {x} is sewn");
        }
    }
}

/// A face whose trim ran across its surface, not along its box: the saddle of
/// [`extended_back_to_the_surfaces_bounds`] cut at x = 5 into halves sewn along the cut. One
/// half back on its bounds is the whole saddle, lying over the other half: it can't be sewn
/// back along the cut, so it is untrimmed apart from it as before (two shells, area the saddle
/// and the other half) and said to be. Both halves back together would lie on each other:
/// refused. A face sewn back says nothing.
#[test]
fn faces_whose_bounds_part_are_untrimmed_apart_or_refused() {
    let front = (Plane::XZ, vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(10.0, 0.0) }]);
    let back = (Plane { origin: Vec3::new(0.0, 10.0, 0.0), ..Plane::XZ }, vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(10.0, -10.0) }]);
    let saddle = crate::loft_sheet(&[front, back]).unwrap();
    let cut = SplitTool::Plane(Plane::from_normal(Vec3::new(5.0, 0.0, 0.0), Vec3::X).unwrap());
    let a = crate::trim(&saddle, &cut, Vec3::new(1.0, 5.0, 0.5)).unwrap();
    let b = crate::trim(&saddle, &cut, Vec3::new(9.0, 5.0, 4.5)).unwrap();
    let sewn = crate::surfaces::stitch(&[&a, &b], 1e-4).unwrap();
    assert_eq!((sewn.face_count(), sewn.shell_count()), (2, 1));
    let bounds = with(ExtendMode::Natural, ExtendLimit::Bounds, true);
    let (one, said) = extend_surface_noted(&sewn, &[Vec3::new(0.0, 5.0, 0.0)], &bounds).unwrap();
    assert_eq!((one.face_count(), one.shell_count()), (2, 2));
    assert_eq!(said, [ExtendNote::BoundsLeftApart { why: BoundsApart::Parted }]);
    assert_eq!((joining_edges(&sewn), joining_edges(&one)), (1, 0));
    let want = area(&saddle) + area(&b);
    assert!(rel(area(&one), want) < 1e-7, "{} vs {want}", area(&one));
    let both = extend_surface(&sewn, &[Vec3::new(0.0, 5.0, 0.0), Vec3::new(10.0, 5.0, 5.0)], &bounds).unwrap_err();
    assert!(both.to_string().contains("don't meet again along the edges they shared"), "{both}");
    let (half, _) = parabola_pair();
    let (_, said) = extend_surface_noted(&half, &[Vec3::new(12.0, 3.0, 10.0)], &bounds).unwrap();
    assert_eq!(said, Vec::new(), "sewn back");
}

/// The two faces of [`parabola_pair`] back on their bounds one after the other, in either
/// order, are the sheet they are back in one feature: 2 · 20 L, one shell of 4 + 4 − 1 = 7
/// edges, the seam one edge from z = 0 to 20. The second face meets one that already reaches
/// to z = 20, its side split at z = 10 where the second one's corner was: the seam runs on past
/// the edge they shared, and nothing is said of it.
#[test]
fn faces_back_on_their_bounds_one_after_the_other_are_sewn_all_along() {
    let (half, l) = parabola_pair();
    let tops = [Vec3::new(12.0, 3.0, 10.0), Vec3::new(27.0, 12.0, 10.0)];
    for [first, second] in [[0, 1], [1, 0]] {
        let (one, said) = back(&half, &[tops[first]]);
        assert_eq!((counts(&one), said), ((2, 1, 8), vec![]), "{first} first");
        let (both, said) = back(&one, &[tops[second]]);
        assert!(rel(area(&both), 40.0 * l) < 1e-7, "{first} first: {} vs {}", area(&both), 40.0 * l);
        assert_eq!((counts(&both), said), ((2, 1, 7), vec![]), "{first} first");
        assert!(edge_between(&both, Vec3::new(24.0, 0.0, 0.0), Vec3::new(24.0, 0.0, 20.0), 2), "{first} first: the seam is one edge");
        let mut changes: Vec<Change> = both.history().unwrap().faces.iter().map(|f| f.change).collect();
        changes.sort_by_key(|c| *c == Change::Modified);
        assert_eq!(changes, [Change::Kept, Change::Modified], "{first} first");
    }
}

/// The same beside a face that never was trimmed: the two arcs of [`parabola_pair`] extruded
/// apart, the first cut at z = 10, stitched (10 L + 20 L, the second one's side split at the
/// cut: 4 + 5 − 1 = 8 edges). The first back on its bounds: 40 L, one shell, 7 edges.
#[test]
fn a_face_goes_back_beside_one_never_trimmed() {
    let l = parabola_pair().1;
    let [a, b] = parabola_spans().map(|arc| crate::extrude_sheet(&Plane::XY, &[vec![arc]], 0.0, 20.0).unwrap());
    let a = crate::trim(&a, &across(Vec3::Z, 10.0), Vec3::new(12.0, 3.0, 5.0)).unwrap();
    let sewn = sewn_up(&a, &b);
    assert!(rel(area(&sewn), 30.0 * l) < 1e-7, "{} vs {}", area(&sewn), 30.0 * l);
    assert_eq!(counts(&sewn), (2, 1, 8));
    let (whole, said) = back(&sewn, &[Vec3::new(12.0, 3.0, 10.0)]);
    assert!(rel(area(&whole), 40.0 * l) < 1e-7, "{} vs {}", area(&whole), 40.0 * l);
    assert_eq!((counts(&whole), said), ((2, 1, 7), vec![]));
}

/// The three spans of [`faces_of_three_go_back_to_their_bounds_sewn_to_the_rest`], one after
/// the other in every order: each adds a sixth of the whole sheet's area, the sheet stays one
/// shell, and the last leaves the sheet as it was before the cut, 3 · 4 − 2 = 10 edges.
#[test]
fn three_spans_go_back_in_every_order() {
    let sheet = spline_spans();
    let whole = area(&sheet);
    let half = crate::trim(&sheet, &across(Vec3::Z, 10.0), Vec3::new(7.5, 2.5, 5.0)).unwrap();
    let tops = [7.5, 22.5, 37.5].map(|x| Vec3::new(x, 2.5, 10.0));
    for order in ORDERS {
        let mut now = half.clone();
        for (k, i) in order.into_iter().enumerate() {
            let (next, said) = back(&now, &[tops[i]]);
            let want = whole * (4.0 + k as f64) / 6.0;
            assert!(rel(area(&next), want) < 1e-7, "{order:?}, {k}: {} vs {want}", area(&next));
            assert_eq!((next.face_count(), next.shell_count(), said), (3, 1, vec![]), "{order:?}, {k}");
            now = next;
        }
        assert_eq!(edges(&now), 10, "{order:?}");
    }
}

/// Three squares 10 × 10 round one corner, one in each of the planes z = 0, y = 0 and x = 0,
/// the corner cut off by x + y + z = 4: each loses a triangle of legs 4, 8 mm², and is still
/// as wide and as tall, so its own box is the square. 3 · 92 = 276, 3 · 5 − 3 = 12 edges.
fn cut_corner() -> Body {
    let mut squares = Vec::new();
    for (x, y) in [(Vec3::X, Vec3::Y), (Vec3::Z, Vec3::X), (Vec3::Y, Vec3::Z)] {
        let v = Vec2::new;
        let r = Region2 { outer: Loop2::polygon(&[v(0.0, 0.0), v(10.0, 0.0), v(10.0, 10.0), v(0.0, 10.0)]), holes: vec![] };
        squares.push(patch_region(&Plane { origin: Vec3::ZERO, x, y }, &r).unwrap());
    }
    let sewn = crate::stitch(&squares.iter().collect::<Vec<_>>(), 0.0).unwrap();
    let cut = SplitTool::Plane(Plane::from_normal(Vec3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0)).unwrap());
    let out = crate::trim(&sewn, &cut, Vec3::new(8.0, 8.0, 0.0)).unwrap();
    assert_eq!(counts(&out), (3, 1, 12));
    assert!(rel(area(&out), 276.0) < 1e-9, "{}", area(&out));
    out
}

/// Three faces round one corner ([`cut_corner`]) back on their bounds one after the other, in
/// every order, and two at once with the third before or after: each adds its 8 mm², and the
/// sheet stays one shell. The first runs free from both its seams' ends to the corner: 13
/// edges. The second makes the seam between the two one edge again, its other one free past
/// its end: 12. The third closes the corner: 3 · 4 − 3 = 9 edges, 300 mm². Turned and moved
/// away, the same.
#[test]
fn three_faces_round_a_corner_go_back_in_every_order() {
    let cut = cut_corner();
    let (axis, angle, away) = (Vec3::new(1.0, 2.0, 3.0), 0.7, Vec3::new(300.0, -500.0, 700.0));
    let turned = crate::transform(&cut, away, Vec3::ZERO, axis, angle).unwrap();
    let unit = axis.normalized().unwrap();
    // Rodrigues' turn of a point about the axis through the origin, then the move.
    let there = |p: Vec3| p * angle.det_cos() + unit.cross(p) * angle.det_sin() + unit * (unit.dot(p) * (1.0 - angle.det_cos())) + away;
    let edge = [Vec3::new(2.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 2.0), Vec3::new(0.0, 2.0, 2.0)];
    for (sheet, at) in [(&cut, edge), (&turned, edge.map(there))] {
        let steps = |groups: &[&[usize]]| {
            let (mut now, mut done) = (sheet.clone(), 0);
            for group in groups {
                let (next, said) = back(&now, &group.iter().map(|i| at[*i]).collect::<Vec<_>>());
                done += group.len();
                let want = 276.0 + 8.0 * done as f64;
                assert!(rel(area(&next), want) < 1e-9, "{groups:?}, {done}: {} vs {want}", area(&next));
                assert_eq!((counts(&next), said), ((3, 1, [12, 13, 12, 9][done]), vec![]), "{groups:?}, {done}");
                now = next;
            }
        };
        steps(&[&[0, 1, 2]]);
        for [a, b, c] in ORDERS {
            steps(&[&[a], &[b], &[c]]);
            steps(&[&[a, b], &[c]]);
            steps(&[&[a], &[b, c]]);
        }
    }
}

/// A face whose side leaves its neighbour and meets it again: the square 0…20 × 0…20 in y = 0
/// with the corner at (0, 0, 20) cut off by legs of 8 (400 − 32 = 368 mm²), sewn along x = 0 to
/// the square in x = 0 that has a notch 5 deep from z = 6 to 14 on that side (400 − 40 = 360).
/// They share the edge z 0…6. Back on its bounds the first runs on past the notch to z = 20,
/// where they meet again above it: 400 + 360 = 760 mm², one shell. The first has 3 + 3 edges,
/// the other 3 + 3 + 2, and they share two: 12.
#[test]
fn a_side_that_meets_its_neighbour_again_past_a_notch_is_sewn_there() {
    let v = Vec2::new;
    let flat = |x: Vec3, y: Vec3, points: &[Vec2]| {
        patch_region(&Plane { origin: Vec3::ZERO, x, y }, &Region2 { outer: Loop2::polygon(points), holes: vec![] }).unwrap()
    };
    let cut = flat(Vec3::X, Vec3::Z, &[v(0.0, 0.0), v(20.0, 0.0), v(20.0, 20.0), v(8.0, 20.0), v(0.0, 12.0)]);
    let notched = [v(0.0, 0.0), v(20.0, 0.0), v(20.0, 20.0), v(0.0, 20.0), v(0.0, 14.0), v(5.0, 14.0), v(5.0, 6.0), v(0.0, 6.0)];
    let sewn = sewn_up(&cut, &flat(Vec3::Y, Vec3::Z, &notched));
    assert!(rel(area(&sewn), 368.0 + 360.0) < 1e-9 && sewn.shell_count() == 1, "{}", area(&sewn));
    let (out, said) = back(&sewn, &[Vec3::new(4.0, 0.0, 16.0)]);
    assert!(rel(area(&out), 760.0) < 1e-9, "{}", area(&out));
    assert_eq!((counts(&out), said), ((2, 1, 12), vec![]));
    for (lo, hi) in [(0.0, 6.0), (14.0, 20.0)] {
        assert!(edge_between(&out, Vec3::new(0.0, 0.0, lo), Vec3::new(0.0, 0.0, hi), 2), "sewn from {lo} to {hi}");
    }
}

/// Four cubic spans closing smoothly round the origin (the uniform cubic B-spline whose
/// control points are the square (±10, ±10): its Bézier points are sixths and thirds of
/// theirs), as one closed wall from z = `from` to `to`, starting at (20/3, 20/3) and drawn on
/// the plane seen from above or, where `below`, on the one seen from below, so that it runs
/// round the other way.
fn round_wall(from: f64, to: f64, below: bool) -> Body {
    let v = Vec2::new;
    let plane = if below { Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Y * -1.0 } } else { Plane::XY };
    let (from, to) = if below { (-to, -from) } else { (from, to) };
    let (a, b) = (20.0 / 3.0, 10.0 / 3.0);
    let c = |p0, p1, p2, p3| Seg2::Cubic { p0, p1, p2, p3 };
    let mut chain = vec![
        c(v(a, a), v(b, 10.0), v(-b, 10.0), v(-a, a)),
        c(v(-a, a), v(-10.0, b), v(-10.0, -b), v(-a, -a)),
        c(v(-a, -a), v(-b, -10.0), v(b, -10.0), v(a, -a)),
        c(v(a, -a), v(10.0, -b), v(10.0, b), v(a, a)),
    ];
    if below {
        chain.rotate_right(1);
    }
    let out = crate::extrude_sheet_whole_curves(&plane, &[chain], from, to, &|_, _| true).unwrap();
    assert_eq!(counts(&out), (1, 1, 3), "one wall closed on its seam");
    out
}

/// A face of a closed surface gets its seam back: the wall [`round_wall`] 0…20 high cut to its
/// half x < 0, away from its seam, and sewn to the whole wall below it (−10…0) along half that
/// one's rim. Back on its bounds it is the whole wall again, its two ends one seam that it
/// shares with no other face, sewn to the wall below all round: the two walls' areas in one
/// shell. Edges: two seams, two outer rims and the rim between, one closed edge again: 5.
/// The same with either wall drawn from below, its rim running the other way round.
#[test]
fn a_closed_face_back_on_its_bounds_is_sewn_all_round() {
    for (over, under) in [(false, false), (false, true), (true, false), (true, true)] {
        let (above, below) = (round_wall(0.0, 20.0, over), round_wall(-10.0, 0.0, under));
        let half = crate::trim(&above, &across(Vec3::X, 0.0), Vec3::new(-55.0 / 6.0, 0.0, 5.0)).unwrap();
        assert!(rel(area(&half), 0.5 * area(&above)) < 1e-7, "{} of {}", area(&half), area(&above));
        let sewn = sewn_up(&half, &below);
        assert_eq!(sewn.shell_count(), 1);
        let (out, said) = back(&sewn, &[Vec3::new(-55.0 / 6.0, 0.0, 20.0)]);
        let want = area(&above) + area(&below);
        assert!(rel(area(&out), want) < 1e-7, "{over} {under}: {} vs {want}", area(&out));
        assert_eq!((counts(&out), said), ((2, 1, 5), vec![]), "{over} {under}");
        assert_eq!(own_seams(&out), 2, "each wall closes on its own seam");
        // Beside the half of the wall below, the same: sewn along that half, free round the rest.
        let low = crate::trim(&below, &across(Vec3::X, 0.0), Vec3::new(-55.0 / 6.0, 0.0, -5.0)).unwrap();
        let (out, said) = back(&sewn_up(&half, &low), &[Vec3::new(-55.0 / 6.0, 0.0, 20.0)]);
        let want = area(&above) + area(&low);
        assert!(rel(area(&out), want) < 1e-7, "{over} {under}: {} vs {want}", area(&out));
        assert_eq!((out.face_count(), out.shell_count(), said), (2, 1, vec![]), "{over} {under}");
    }
}

/// A flat wall standing on the line x = `at`.x, y = `at`.y, its outline the points `outline`
/// (how far from the line towards `to`, z). Drawn in one of the four ways `drawn` (0 to 3) of
/// laying the sketch plane's axes: x out from the line or in to it, y up or down.
fn standing(at: Vec3, to: Vec3, outline: &[(f64, f64)], drawn: u32) -> Body {
    let [x, y] = [drawn & 1, (drawn >> 1) & 1].map(|b| if b == 1 { -1.0 } else { 1.0 });
    let plane = Plane { origin: at, x: to.normalized().unwrap() * x, y: Vec3::Z * y };
    let points: Vec<Vec2> = outline.iter().map(|(u, z)| Vec2::new(u * x, z * y)).collect();
    patch_region(&plane, &Region2 { outer: Loop2::polygon(&points), holes: vec![] }).unwrap()
}

/// Three walls standing on the z axis: A in y = 0, 20 wide and 0…30 high, its top slanted down
/// to z = 28 at the axis (600 − 8 · 2 / 2 = 592 mm²); B, 20 by 0…20 (400 mm²); C in x = 0, 20
/// wide and 10…30 high, its low corner slanted off up to z = 20 at the axis (400 − 5 · 10 / 2
/// = 375 mm²). A is sewn to B along z 0…20 and to C along 20…28: 1367 mm², one shell,
/// (5 + 1) + 4 + (5 + 1) − 2 = 14 edges.
///
/// A and C both back on their bounds, C reaches down to z = 10 and lies on the seam of A and B:
/// three sides on 10…20, two of which the sewing joins, which two being up to how the walls
/// were drawn. Whichever they are, it is refused. With A and C sewn there, A and B are sewn along
/// half of what they were, and that is the reason given; with A and B sewn, C lies along their
/// seam; and in some drawings the kernel fails to sew them, which is said as a refusal too, not
/// in the kernel's words alone. A alone goes back sewn to both:
/// 1375 mm² and 5 + 4 + 5 − 2 = 12 edges. C alone is left apart, 1392 mm² in two shells, with
/// a word, as 0.73.0 built it without.
#[test]
fn a_seam_sewn_back_in_part_is_refused_however_the_walls_are_drawn() {
    let (slant_a, slant_c) = (Vec3::new(4.0, 0.0, 29.0), Vec3::new(0.0, 2.5, 15.0));
    let reasons =
        ["don't meet again along the edges they shared", "would lie along an edge of another face", "could not be sewn back on their bounds"];
    let mut given = [0; 3];
    for drawn in 0..64 {
        let a = [(0.0, 0.0), (20.0, 0.0), (20.0, 30.0), (8.0, 30.0), (0.0, 28.0)];
        let b = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)];
        let c = [(0.0, 20.0), (5.0, 10.0), (20.0, 10.0), (20.0, 30.0), (0.0, 30.0)];
        let a = standing(Vec3::ZERO, Vec3::X, &a, drawn & 3);
        let b = standing(Vec3::ZERO, Vec3::new(-3.0, -4.0, 0.0), &b, (drawn >> 2) & 3);
        let c = standing(Vec3::ZERO, Vec3::Y, &c, drawn >> 4);
        let sewn = crate::stitch(&[&a, &b, &c], 0.0).unwrap();
        assert!(rel(area(&sewn), 1367.0) < 1e-9, "{drawn}: {}", area(&sewn));
        assert_eq!(counts(&sewn), (3, 1, 14), "{drawn}");
        let both = extend_surface(&sewn, &[slant_a, slant_c], &with(ExtendMode::Natural, ExtendLimit::Bounds, true));
        let Err(KernelError::Invalid(why)) = &both else { panic!("{drawn}: {:?}", both.as_ref().map(|b| (area(b), counts(b)))) };
        let which = reasons.iter().position(|r| why.contains(r));
        given[which.unwrap_or_else(|| panic!("{drawn}: {why}"))] += 1;
        let (out, said) = back(&sewn, &[slant_a]);
        assert!(rel(area(&out), 1375.0) < 1e-9, "{drawn}: {}", area(&out));
        assert_eq!((counts(&out), said), ((3, 1, 12), vec![]), "{drawn}");
        let (out, said) = back(&sewn, &[slant_c]);
        assert!(rel(area(&out), 1392.0) < 1e-9, "{drawn}: {}", area(&out));
        assert_eq!((out.face_count(), out.shell_count(), said.len()), (3, 2, 1), "{drawn}: {said:?}");
    }
    // Test change: main's kernel sews two of the three sides, which two being up to the drawing, so
    // there some drawing gives each of the first two reasons. scx sews all three on one edge however
    // the walls are drawn, so C lies along the seam of A and B in every one.
    assert_eq!(given, [0, 64, 0], "parted, lying along, not sewn");
}

/// A wall kept is asked about too. A, 20 wide and 0…20 high in x = 0, its top slanted down to
/// z = 10 at the axis (400 − 5 · 10 / 2 = 375 mm²); B in y = 0, 20 by 0…20 (400); K from the
/// axis to (20, 10), 10…20 high (10 √500); M joining the far sides of B and K (10 by 0…20,
/// 200). Stitched, B is sewn to A along z 0…10 and to K along 10…20; that second seam is
/// unstitched, so B and K stand open there on one line. A back on its bounds reaches up along
/// both: whichever two the sewing joins, a third is left open on them, so A is left apart with
/// a word, 400 + 400 + 200 + 10 √500 mm² in two shells, the same however the walls are drawn.
#[test]
fn a_kept_wall_left_open_on_a_new_seam_is_seen_however_the_walls_are_drawn() {
    for drawn in 0..64 {
        let a = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (5.0, 20.0), (0.0, 10.0)];
        let rectangle = |wide: f64, low: f64| [(0.0, low), (wide, low), (wide, 20.0), (0.0, 20.0)];
        let a = standing(Vec3::ZERO, Vec3::Y, &a, drawn & 3);
        let b = standing(Vec3::ZERO, Vec3::X, &rectangle(20.0, 0.0), (drawn >> 2) & 3);
        let k = standing(Vec3::ZERO, Vec3::new(2.0, 1.0, 0.0), &rectangle(500f64.sqrt(), 10.0), drawn >> 4);
        let m = standing(Vec3::new(20.0, 0.0, 0.0), Vec3::Y, &rectangle(10.0, 0.0), 0);
        let sewn = crate::stitch(&[&a, &b, &m, &k], 0.0).unwrap();
        let (cut, left) = crate::unstitch_edges(&sewn, &[Vec3::new(0.0, 0.0, 15.0)]).unwrap();
        let open = left.unwrap();
        assert_eq!((cut.len(), counts(&open)), (0, (4, 1, 16)), "{drawn}");
        let (out, said) = back(&open, &[Vec3::new(0.0, 2.5, 15.0)]);
        let want = 1000.0 + 10.0 * 500f64.sqrt();
        assert!(rel(area(&out), want) < 1e-9, "{drawn}: {} vs {want}", area(&out));
        assert_eq!((counts(&out), said.len()), ((4, 2, 16), 1), "{drawn}: {said:?}");
    }
}

/// Two tubes of radius 10 sewn round the rim they share at z = 0, one 0…20 cut by the plane
/// 0.3 x + z = 12 and one −10…0 cut by 0.3 x + z = −6: heights 12 and 6 on average, 2 π 10 · 18
/// mm². A cylinder cut so is as high as its cut reaches, 0…15 and −9…0. Both back on their
/// bounds: 2 π 10 · 24 mm², one shell, and two seams, two free rims and the shared one, 5
/// edges. Each is drawn on the plane seen from above, from below (its circle runs the other
/// way round), or turned a quarter, 30° or 45° (where the two circles start at different
/// places, the shared rim is two edges, 6 in all). One of them alone: 2 π 10 · 21 mm², sewn as
/// well. The whole sheet turned and moved away, the same.
#[test]
fn closed_walls_go_back_sewn_round_their_rim_whichever_way_each_is_drawn() {
    const STARTS: [f64; 5] = [0.0, 0.0, 90.0, 30.0, 45.0];
    let circle = || vec![Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: 2.0 * PI }];
    let tube = |from: f64, to: f64, drawn: usize| {
        let start = STARTS[drawn].to_radians();
        let (c, s) = (start.det_cos(), start.det_sin());
        let (x, y) = (Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0) * if drawn == 1 { -1.0 } else { 1.0 });
        let (from, to) = if drawn == 1 { (-to, -from) } else { (from, to) };
        crate::extrude_sheet(&Plane { origin: Vec3::ZERO, x, y }, &[circle()], from, to).unwrap()
    };
    let slanted = |z: f64| SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, 0.0, z), Vec3::new(0.3, 0.0, 1.0)).unwrap());
    let (axis, angle, away) = (Vec3::new(1.0, 2.0, 3.0), 0.7, Vec3::new(30.0, -50.0, 70.0));
    let unit = axis.normalized().unwrap();
    // Rodrigues' turn of a point about the axis through the origin, then the move.
    let there = |p: Vec3| p * angle.det_cos() + unit.cross(p) * angle.det_sin() + unit * (unit.dot(p) * (1.0 - angle.det_cos())) + away;
    let ends = [Vec3::new(0.0, -10.0, 12.0), Vec3::new(0.0, -10.0, -6.0)];
    let check = |sewn: &Body, [high, low]: [Vec3; 2], same_start: bool, drawn: &str| {
        assert!(rel(area(sewn), 360.0 * PI) < 1e-7, "{drawn}: {}", area(sewn));
        assert_eq!(sewn.shell_count(), 1, "{drawn}");
        let (out, said) = back(sewn, &[high, low]);
        assert!(rel(area(&out), 480.0 * PI) < 1e-7, "{drawn}: {}", area(&out));
        assert_eq!((counts(&out), said), ((2, 1, if same_start { 5 } else { 6 }), vec![]), "{drawn}");
        for one in [high, low] {
            let (out, said) = back(sewn, &[one]);
            assert!(rel(area(&out), 420.0 * PI) < 1e-7, "{drawn}, {one:?}: {}", area(&out));
            assert_eq!((out.face_count(), out.shell_count(), said), (2, 1, vec![]), "{drawn}, {one:?}");
        }
    };
    let others = [(0, 3), (3, 0), (1, 3), (0, 4), (4, 1), (3, 4)];
    for (over, under) in (0..3).flat_map(|a| (0..3).map(move |b| (a, b))).chain(others) {
        let a = crate::trim(&tube(0.0, 20.0, over), &slanted(12.0), Vec3::new(-10.0, 0.0, 2.0)).unwrap();
        let b = crate::trim(&tube(-10.0, 0.0, under), &slanted(-6.0), Vec3::new(10.0, 0.0, -1.0)).unwrap();
        let sewn = sewn_up(&a, &b);
        let same_start = STARTS[over].to_bits() == STARTS[under].to_bits();
        check(&sewn, ends, same_start, &format!("{over} {under}"));
        let turned = crate::transform(&sewn, away, Vec3::ZERO, axis, angle).unwrap();
        check(&turned, ends.map(there), same_start, &format!("{over} {under}, turned"));
    }
}

/// Walls that share a long bent edge are sewn along it again. The edge is a wave: ten cubic
/// spans 4 long, each from a crest (tangent along x) to the next, 2 to one side and to the
/// other, so smooth from span to span, one curve and one face to a wall. On it one wall 0…20,
/// cut at z = 12, and one −10…0, cut at z = −6. Back on their bounds, both or either alone, they
/// are the walls as they were made: a seam, a free edge above and below, and two sides each, 7
/// edges in one shell. By its chords alone the kernel proves too little of such an edge at a
/// time to say that the seam is sewn all along.
#[test]
fn walls_on_a_long_wave_go_back_sewn_along_it() {
    let v = Vec2::new;
    let chain: Vec<Seg2> = (0..10)
        .map(|i| {
            let (x, y) = (4.0 * f64::from(i), if i % 2 == 0 { 2.0 } else { -2.0 });
            Seg2::Cubic { p0: v(x, y), p1: v(x + 4.0 / 3.0, y), p2: v(x + 8.0 / 3.0, -y), p3: v(x + 4.0, -y) }
        })
        .collect();
    let wall = |from: f64, to: f64| crate::extrude_sheet_whole_curves(&Plane::XY, std::slice::from_ref(&chain), from, to, &|_, _| true).unwrap();
    let (above, below) = (wall(0.0, 20.0), wall(-10.0, 0.0));
    assert_eq!((counts(&above), counts(&below)), ((1, 1, 4), (1, 1, 4)));
    // The first span is at y = 0 in its middle.
    let high = crate::trim(&above, &across(Vec3::Z, 12.0), Vec3::new(2.0, 0.0, 5.0)).unwrap();
    let low = crate::trim(&below, &across(Vec3::Z, -6.0), Vec3::new(2.0, 0.0, -2.0)).unwrap();
    let sewn = sewn_up(&high, &low);
    assert_eq!(counts(&sewn), (2, 1, 7));
    let (top, foot) = (Vec3::new(2.0, 0.0, 12.0), Vec3::new(2.0, 0.0, -6.0));
    for (at, want) in
        [(vec![top, foot], area(&above) + area(&below)), (vec![top], area(&above) + area(&low)), (vec![foot], area(&high) + area(&below))]
    {
        let (out, said) = back(&sewn, &at);
        assert!(rel(area(&out), want) < 1e-7, "{at:?}: {} vs {want}", area(&out));
        assert_eq!((counts(&out), said), ((2, 1, 7), vec![]), "{at:?}");
    }
}

/// A wall held by corners alone is not let go. Three walls 40 by 20 from the z axis, stitched:
/// two share the edge on it and the third is held by that edge's two ends only (one shell, 11
/// edges, 8 vertices, whichever two they are). A fourth, 30 by 20, stands on the far side of
/// the first with its far top corner cut off (600 − 8 · 8 / 2 = 568 mm²): 2968 mm², 11 + 5 − 1
/// = 15 edges, 8 + 5 − 2 = 11 vertices, one shell. That one back on its bounds (3000 mm²) could
/// be sewn along its whole side again, but the faces are put side by side in sets that edges
/// join, and the third wall would come off the axis's ends without a word. So it is left apart
/// itself, with why, as 0.73.0 built it without: two shells, 11 + 4 = 15 edges, 8 + 4 = 12
/// vertices. Two faces at once are refused for it.
///
/// The second wall's far top corner cut off too (800 − 32 mm²): 2936 mm², 16 edges, 12
/// vertices. That wall back alone (2968 mm²) is left apart with the same reason, whether it is
/// one of the two sewn on the axis or the one held there, which shares no edge to lose: two
/// shells, 13 vertices, and 16 edges in the first case, 15 in the second.
///
/// The reason does not hide another: beside the walls of
/// [`a_seam_sewn_back_in_part_is_refused_however_the_walls_are_drawn`], a fourth 10 by 10
/// touching A's far top corner only (1367 + 100 mm², one shell, 14 + 4 = 18 edges). C back on
/// its bounds would not be sewn as it was with or without that one, and is told so.
#[test]
fn a_wall_held_by_corners_alone_is_not_let_go() {
    let rectangle = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)];
    let slanted = [(0.0, 0.0), (40.0, 0.0), (40.0, 12.0), (32.0, 20.0), (0.0, 20.0)];
    let cut = [(0.0, 0.0), (30.0, 0.0), (30.0, 12.0), (22.0, 20.0), (0.0, 20.0)];
    let fourth = standing(Vec3::new(40.0, 0.0, 0.0), Vec3::Y, &cut, 0);
    let corner = Vec3::new(40.0, 26.0, 16.0);
    let shape = |b: &Body| (counts(b), b.vertex_count());
    for order in ORDERS {
        for drawn in 0..4 {
            let to = [Vec3::X, Vec3::Y, Vec3::new(-3.0, -4.0, 0.0)];
            let mut walls: Vec<Body> = order.iter().map(|i| standing(Vec3::ZERO, to[*i], &rectangle, if *i == 1 { drawn } else { 0 })).collect();
            walls.push(fourth.clone());
            let sewn = crate::stitch(&walls.iter().collect::<Vec<_>>(), 0.0).unwrap();
            assert!(rel(area(&sewn), 2968.0) < 1e-9, "{order:?} {drawn}: {}", area(&sewn));
            assert_eq!(shape(&sewn), ((4, 1, 15), 11), "{order:?} {drawn}");
            let (out, said) = back(&sewn, &[corner]);
            assert!(rel(area(&out), 3000.0) < 1e-9, "{order:?} {drawn}: {}", area(&out));
            assert_eq!(shape(&out), ((4, 2, 15), 12), "{order:?} {drawn}");
            assert_eq!(said, [ExtendNote::BoundsLeftApart { why: BoundsApart::HeldByACorner }], "{order:?} {drawn}");
        }
    }
    let far = Vec3::new(0.0, 36.0, 16.0);
    for order in ORDERS {
        let walls = [
            standing(Vec3::ZERO, Vec3::X, &rectangle, 0),
            standing(Vec3::ZERO, Vec3::Y, &slanted, 0),
            standing(Vec3::ZERO, Vec3::new(-3.0, -4.0, 0.0), &rectangle, 0),
        ];
        let in_order: Vec<&Body> = order.iter().filter_map(|i| walls.get(*i)).chain([&fourth]).collect();
        let sewn = crate::stitch(&in_order, 0.0).unwrap();
        assert!(rel(area(&sewn), 2936.0) < 1e-9, "{order:?}: {}", area(&sewn));
        assert_eq!(shape(&sewn), ((4, 1, 16), 12), "{order:?}");
        let (out, said) = back(&sewn, &[far]);
        assert!(rel(area(&out), 2968.0) < 1e-9, "{order:?}: {}", area(&out));
        // The last two listed are the two the kernel sews.
        let edges = if order[0] == 1 { 15 } else { 16 };
        assert_eq!(shape(&out), ((4, 2, edges), 13), "{order:?}");
        assert_eq!(said, [ExtendNote::BoundsLeftApart { why: BoundsApart::HeldByACorner }], "{order:?}");
        let both = extend_surface(&sewn, &[corner, far], &with(ExtendMode::Natural, ExtendLimit::Bounds, true));
        let held = matches!(&both, Err(KernelError::Invalid(m)) if m.contains("held to the others by a corner alone"));
        assert!(held, "{order:?}: {:?}", both.map(|b| shape(&b)));
    }
    let a = [(0.0, 0.0), (20.0, 0.0), (20.0, 30.0), (8.0, 30.0), (0.0, 28.0)];
    let b = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)];
    let c = [(0.0, 20.0), (5.0, 10.0), (20.0, 10.0), (20.0, 30.0), (0.0, 30.0)];
    let touching = [(0.0, 30.0), (10.0, 30.0), (10.0, 40.0), (0.0, 40.0)];
    for drawn in 0..4 {
        let sewn = crate::stitch(
            &[
                &standing(Vec3::ZERO, Vec3::X, &a, 0),
                &standing(Vec3::ZERO, Vec3::new(-3.0, -4.0, 0.0), &b, 0),
                &standing(Vec3::ZERO, Vec3::Y, &c, drawn),
                &standing(Vec3::new(20.0, 0.0, 0.0), Vec3::Y, &touching, 0),
            ],
            0.0,
        )
        .unwrap();
        assert!(rel(area(&sewn), 1467.0) < 1e-9, "{drawn}: {}", area(&sewn));
        assert_eq!(shape(&sewn), ((4, 1, 18), 15), "{drawn}");
        let (out, said) = back(&sewn, &[Vec3::new(0.0, 2.5, 15.0)]);
        assert!(rel(area(&out), 1492.0) < 1e-9, "{drawn}: {}", area(&out));
        let [ExtendNote::BoundsLeftApart { why }] = said.as_slice() else { panic!("{drawn}: {said:?}") };
        assert_ne!(*why, BoundsApart::HeldByACorner, "{drawn}");
    }
}

/// A seam split before stays split there. A, 20 by 0…20 in y = 0 with its top slanted down to
/// z = 12 at the axis (400 − 8 · 8 / 2 = 368 mm²), sewn along z 0…12 to B in x = 0, 20 by 0…20,
/// whose side has a vertex at z = 5: 768 mm², 6 + 6 − 2 = 10 edges. A back on its bounds: 800
/// mm², sewn along 0…5 and 5…20, the split at A's old corner gone and B's own kept: 5 + 5 − 2
/// = 8 edges.
#[test]
fn a_split_the_seam_had_before_stays() {
    let a = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (8.0, 20.0), (0.0, 12.0)];
    let b = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0), (0.0, 5.0)];
    for drawn in 0..16 {
        let sewn = sewn_up(&standing(Vec3::ZERO, Vec3::X, &a, drawn & 3), &standing(Vec3::ZERO, Vec3::Y, &b, drawn >> 2));
        assert!(rel(area(&sewn), 768.0) < 1e-9, "{drawn}: {}", area(&sewn));
        assert_eq!(counts(&sewn), (2, 1, 10), "{drawn}");
        let (out, said) = back(&sewn, &[Vec3::new(4.0, 0.0, 16.0)]);
        assert!(rel(area(&out), 800.0) < 1e-9, "{drawn}: {}", area(&out));
        assert_eq!((counts(&out), said), ((2, 1, 8), vec![]), "{drawn}");
        for (lo, hi) in [(0.0, 5.0), (5.0, 20.0)] {
            assert!(edge_between(&out, Vec3::new(0.0, 0.0, lo), Vec3::new(0.0, 0.0, hi), 2), "{drawn}: sewn from {lo} to {hi}");
        }
    }
}

/// One seam lost and another edge met is not a sheet sewn as before, though the faces share
/// as many edges: the first arc of [`parabola_pair`] cut to z 0…10, and to z 10…20 between
/// x = 6 and 18, sewn along that stretch of the cut. The low piece back on its bounds is the
/// whole 0…20, lying over the other, whose top lies on its top: it is left apart, and said to
/// be. With t = 1/2 − x/24 the arc from x = 6 to 18 is
/// 24 ∫ √(1 + t²) dt over ±1/4 = 24 (√17/16 + asinh(1/4)) = 12.1239…: 20 L + 10 times that.
#[test]
fn a_face_that_meets_another_edge_instead_of_its_seam_is_left_apart() {
    let l = parabola_pair().1;
    let wall = || crate::extrude_sheet(&Plane::XY, &[vec![parabola_spans()[0]]], 0.0, 20.0).unwrap();
    let cut = |b: &Body, n: Vec3, d: f64, z: f64| crate::trim(b, &across(n, d), Vec3::new(12.0, 3.0, z)).unwrap();
    let low = cut(&wall(), Vec3::Z, 10.0, 5.0);
    let high = cut(&cut(&cut(&wall(), Vec3::Z, 10.0, 15.0), Vec3::X, 6.0, 15.0), Vec3::X, 18.0, 15.0);
    let sewn = sewn_up(&low, &high);
    assert_eq!((sewn.shell_count(), joining_edges(&sewn)), (1, 1));
    let (out, said) = back(&sewn, &[Vec3::new(12.0, 3.0, 0.0)]);
    let want = 20.0 * l + 240.0 * (17f64.sqrt() / 16.0 + 0.25f64.det_asinh());
    assert!(rel(area(&out), want) < 1e-7, "{} vs {want}", area(&out));
    assert_eq!((counts(&out), said), ((2, 2, 8), vec![ExtendNote::BoundsLeftApart { why: BoundsApart::Parted }]));
}

/// A face that comes to lie along an edge of a face it was not sewn to is left apart, with
/// that reason. The arcs of [`parabola_pair`], the first cut to z 0…10 and the second cut in
/// two at z = 14, all sewn (10 L + 20 L): back on its bounds the first runs on along the lower
/// one's side to z = 14, then along the upper one's, which it shared nothing with: 40 L in two
/// shells. The same where a piece of the first arc, z 14…18 and x 12…24 (4 · L / 2), stands
/// sewn to a whole second one: the first back on its bounds lies over it, its side open on
/// the seam of the two: 20 L + 20 L + 2 L in two shells.
#[test]
fn a_face_that_comes_to_lie_along_another_is_left_apart() {
    let l = parabola_pair().1;
    let wall = |i: usize| crate::extrude_sheet(&Plane::XY, &[vec![parabola_spans()[i]]], 0.0, 20.0).unwrap();
    let first = crate::trim(&wall(0), &across(Vec3::Z, 10.0), Vec3::new(12.0, 3.0, 5.0)).unwrap();
    let half = |z: f64| crate::trim(&wall(1), &across(Vec3::Z, 14.0), Vec3::new(27.0, 12.0, z)).unwrap();
    let piece = |b: &Body, n: Vec3, d: f64| crate::trim(b, &across(n, d), Vec3::new(18.0, 2.25, 16.0)).unwrap();
    let over = piece(&piece(&piece(&wall(0), Vec3::Z, 14.0), Vec3::Z, 18.0), Vec3::X, 12.0);
    for (rest, faces, want) in [([half(5.0), half(18.0)], 3, 40.0 * l), ([wall(1), over], 3, 42.0 * l)] {
        let sewn = crate::stitch(&[&first, &rest[0], &rest[1]], 0.0).unwrap();
        assert_eq!((sewn.face_count(), sewn.shell_count()), (faces, 1));
        let (out, said) = back(&sewn, &[Vec3::new(6.0, 2.25, 10.0)]);
        assert!(rel(area(&out), want) < 1e-7, "{} vs {want}", area(&out));
        assert_eq!((out.face_count(), out.shell_count(), said), (faces, 2, vec![ExtendNote::BoundsLeftApart { why: BoundsApart::LiesAlong }]));
    }
}

/// Three cubic spans of a spline meeting tangent, extruded 0…20 along Z: a sheet of three
/// faces, as a fit-point spline's surface is (#3830).
fn spline_spans() -> Body {
    let v = Vec2::new;
    let c = |p0, p1, p2, p3| Seg2::Cubic { p0, p1, p2, p3 };
    let chain = vec![
        c(v(0.0, 0.0), v(5.0, 0.0), v(10.0, 5.0), v(15.0, 5.0)),
        c(v(15.0, 5.0), v(20.0, 5.0), v(25.0, 0.0), v(30.0, 0.0)),
        c(v(30.0, 0.0), v(35.0, 0.0), v(40.0, 5.0), v(45.0, 5.0)),
    ];
    crate::extrude_sheet(&Plane::XY, &[chain], 0.0, 20.0).unwrap()
}

/// Two sheets stitched into one body of two faces, the longer edge split where the shorter
/// one ends.
fn sewn_up(a: &Body, b: &Body) -> Body {
    let s = crate::stitch(&[a, b], 0.0).unwrap();
    assert_eq!(s.face_count(), 2);
    s
}
