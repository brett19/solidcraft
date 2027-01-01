//! Surfaces made by ruling, by a network of curves, by patching edges and by stitching (main's tests, the
//! numbers worked out by hand there).

use std::f64::consts::PI;

use solidcraft_geom::bspline::NurbsSurface;
use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::LoftShape;
use crate::boundary_network::*;
use crate::fill::*;
use crate::surface_ruled::*;
use crate::surfaces::*;
use crate::{Body, Continuity, FaceSurface, box_solid, face_surface, measure, patch_region};

/// How far a surface of a network may stand off its curves (mm).
const FIT: f64 = 1e-4;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-9)
}

fn area(b: &Body) -> f64 {
    measure(b).unwrap().area
}

fn ruled(mode: RuledMode, distance: f64, face: Vec3) -> Ruled {
    Ruled { distance, mode, flip: false, corners: RuledCorners::Mitre, face: Some(face), chain_side: None }
}

fn shared(b: &Body) -> usize {
    (0..b.edge_count()).filter(|e| b.topology().edge_faces(*e).len() == 2).count()
}

/// A strip `width` wide with a round corner, leaning by `lean` degrees from the walls' normal, off
/// the level top edges (at z = 20, each `len` long) of two walls of a prism that turn by `turn`
/// degrees at the origin.
fn round_a_wall_corner(turn: f64, len: f64, width: f64, lean: f64) -> Body {
    let (s, c) = turn.to_radians().det_sin_cos();
    let outer = Loop2::polygon(&[Vec2::new(-len, 0.0), Vec2::ZERO, Vec2::new(len * c, len * s), Vec2::new(-len, 2.0 * len)]);
    let prism = crate::extrude(&Plane::XY, &[Region2 { outer, holes: vec![] }], 0.0, 20.0).unwrap().pop().unwrap();
    let rim = [Vec3::new(-0.5 * len, 0.0, 20.0), Vec3::new(0.5 * len * c, 0.5 * len * s, 20.0)];
    let mode = RuledMode::Angle { angle: lean.to_radians(), reference: None };
    let r = Ruled { corners: RuledCorners::Round, ..ruled(mode, width, Vec3::new(-0.5 * len, 0.0, 10.0)) };
    ruled_surface(&prism, &rim, &r).unwrap_or_else(|e| panic!("{turn}° at {lean}°: {e}"))
}

/// Strips off two upright walls, leaning by α from the walls' normal, with a round corner
/// (#41463): it leans by α all the way round, a cone about the upright, so it is
/// w² / 2 · cos α · T for walls that turn by T, a flat fan where α is 0, and no point of the
/// strip rises more than w · sin α over the edges. Walls 10 long that turn by 50°, 1 wide, and
/// 12 long, 60°, 2 wide; it was 0.647 mm² instead of 0.436 in the first at 1°, and 0.42 mm
/// over the strips.
#[test]
fn a_round_corner_between_two_walls_leans_as_its_strips_do() {
    for (turn, len, width) in [(50.0, 10.0, 1.0), (60.0, 12.0, 2.0), (80.0, 10.0, 1.0)] {
        for lean in [0.0, 0.1, 1.0, 3.0, 5.0, 20.0, 54.3, 60.0, 80.0] {
            let s = round_a_wall_corner(turn, len, width, lean);
            let told = format!("{turn}° at {lean}°");
            let (up, out) = f64::to_radians(lean).det_sin_cos();
            let corner = width * width / 2.0 * out * f64::to_radians(turn);
            let want = 2.0 * len * width + corner;
            assert!((area(&s) - want).abs() < 0.05 * corner, "{told}: {} vs {want}", area(&s)); // (measured on meshes)
            assert_eq!((s.face_count(), shared(&s)), (3, 2), "{told}");
            let bb = measure(&s).unwrap().bbox;
            assert!((bb.max.z - 20.0 - width * up).abs() < 1e-4 && (bb.min.z - 20.0).abs() < 1e-6, "{told}: {bb:?}");
            let cone = (0..s.face_count()).any(|i| match face_surface(&s, i) {
                Some(FaceSurface::Cone { half_angle, .. }) => (half_angle - (90.0 - lean).to_radians()).abs() < 1e-6,
                _ => false,
            });
            assert!(cone || lean == 0.0, "{told}: a cone of the strips' lean");
        }
    }
}

/// Across a flat top the corner still turns about the top's normal, and with a pull direction
/// about that: a box's top edges, 10 long, 2 wide, at 30° from the top's normal or from up,
/// so each corner is a quarter cone of π / 4 · 2 · (2 · sin 30°).
#[test]
fn a_round_corner_on_one_face_turns_about_its_normal() {
    let b = box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
    let rim = [Vec3::new(5.0, 0.0, 10.0), Vec3::new(10.0, 5.0, 10.0)];
    let (top, front) = (Vec3::new(5.0, 5.0, 10.0), Vec3::new(5.0, 0.0, 5.0));
    let lean = 30f64.to_radians();
    for (reference, face) in [(None, top), (Some(Vec3::Z), top), (Some(Vec3::Z), front)] {
        let r = Ruled { corners: RuledCorners::Round, ..ruled(RuledMode::Angle { angle: lean, reference }, 2.0, face) };
        let s = ruled_surface(&b, &rim, &r).unwrap();
        let want = 40.0 + PI / 4.0 * 2.0 * 2.0 * lean.det_sin();
        assert!((area(&s) - want).abs() < 0.01, "{r:?}: {} vs {want}", area(&s)); // (measured on meshes)
    }
}

fn sketch(label: &str, plane: Plane, segs: Vec<Seg2>) -> BoundaryCurve<'static> {
    BoundaryCurve { label: label.into(), source: CurveSource::Sketch { plane, segs }, continuity: Continuity::G0, strength: 1.0 }
}

fn line3(label: &str, a: Vec3, b: Vec3) -> BoundaryCurve<'static> {
    BoundaryCurve { label: label.into(), source: CurveSource::Points(vec![a, b]), continuity: Continuity::G0, strength: 1.0 }
}

/// Three lines of a triangle, two of them given as one curve: refused at the corner between
/// them, with what to do. Given separately, alone or with the third across them, they build the
/// triangle (#17197).
#[test]
fn a_curve_with_a_corner_is_refused_and_its_pieces_build() {
    let [a, b, c] = [Vec2::ZERO, Vec2::new(100.0, 0.0), Vec2::new(40.0, 60.0)];
    let side = |label: &str, p: Vec2, q: Vec2| sketch(label, Plane::XY, vec![Seg2::Line { a: p, b: q }]);
    let bent = sketch("U1", Plane::XY, vec![Seg2::Line { a, b }, Seg2::Line { a: b, b: c }]);
    let refused = boundary_surface(&[bent, side("U2", c, a)], &[]).unwrap_err().to_string();
    assert!(refused.contains("turning by 135.0°") && refused.ends_with("give the curves on either side of it as separate curves"), "{refused}");
    let sides = [side("U1", a, b), side("U2", b, c)];
    for across in [&[][..], &[side("V1", c, a)]] {
        let area = crate::measure_mass(&boundary_surface(&sides, across).unwrap()).unwrap().area;
        assert!((area - 3000.0).abs() < 1e-3, "{} across: {area}", across.len());
    }
}

/// #40425: a tube's lines across that run past its end rings by `past`, at one end or both, give
/// the tube they give when they end on the rings. The rings have radius 8 at z = 0 and 9.5 at
/// z = 15 and the lines lie on the cone through both, so every point of the face is
/// 8 + z / 10 from the z-axis within the fit's 1e-4 (times cos of the cone's slope, under 1), at
/// a height in [0, 15]: the parts past the rings make no surface. The area is the cone's,
/// π (8 + 9.5) √(15² + 1.5²) = 828.785 mm². The seam's edge says how far the line is from it.
/// A line 0.5 mm off the cone at both rings meets neither and is still refused.
#[test]
fn a_tube_stops_at_its_end_rings_where_a_line_runs_past_them() {
    use std::f64::consts::PI;
    let circle = |radius: f64| Seg2::Arc { center: Vec2::new(0.0, 0.0), radius, start: 0.0, sweep: 2.0 * PI };
    let rings = || [sketch("R0", Plane::XY, vec![circle(8.0)]), sketch("R1", Plane::XY.offset(15.0), vec![circle(9.5)])];
    let at = |angle: f64, z: f64| Vec3::new((8.0 + 0.1 * z) * angle.det_cos(), (8.0 + 0.1 * z) * angle.det_sin(), z);
    let want = PI * 17.5 * (15.0_f64 * 15.0 + 1.5 * 1.5).sqrt();
    for n in 1..=3 {
        for (below, above) in [(0.0, 0.0), (0.3, 0.3), (0.6, 0.6), (3.0, 3.0), (0.0, 8.0), (8.0, 0.0)] {
            let case = format!("{n} lines, {below} below and {above} above");
            let lines: Vec<BoundaryCurve> = (0..n)
                .map(|i| {
                    let angle = 0.3 + 2.0 * PI * f64::from(i) / f64::from(n);
                    line3(&format!("w{}", i + 1), at(angle, -below), at(angle, 15.0 + above))
                })
                .collect();
            let body = boundary_surface(&rings(), &lines).unwrap_or_else(|e| panic!("{case}: {e}"));
            let points = body.mesh(&crate::MeshTolerance::chord(0.01)).unwrap().positions;
            for p in points {
                let off = p.x.det_hypot(p.y) - (8.0 + 0.1 * p.z);
                assert!(off.abs() < 2.0 * FIT && p.z > -FIT && p.z < 15.0 + FIT, "{case}: {p:?}");
            }
            let area: f64 = body.faces(0.001).unwrap().iter().map(|f| f.area).sum();
            assert!((area - want).abs() < 0.05, "{case}: area {area}, not {want}");
        }
    }
    let off = |z: f64| at(0.3, z) + Vec3::new(0.5, 0.0, 0.0);
    assert!(boundary_surface(&rings(), &[line3("w1", off(-3.0), off(18.0))]).is_err(), "a line that misses the rings");
}

/// The flat sheet with the corners `corners` in z = 0.
fn flat_sheet(corners: &[[f64; 2]]) -> Body {
    let corners: Vec<Vec2> = corners.iter().map(|[x, y]| Vec2::new(*x, *y)).collect();
    patch_region(&Plane::XY, &Region2 { outer: Loop2::polygon(&corners), holes: vec![] }).unwrap()
}

/// `joined` has two faces of `area` together and one edge between them, its middle at `middle`.
fn joined_along_one_edge(joined: &Body, area: f64, middle: Vec3) {
    let got = crate::measure_mass(joined).unwrap().area;
    assert_eq!(joined.face_count(), 2);
    assert!((got - area).abs() < 1e-9 * area, "{got}, by hand {area}");
    let topology = joined.topology();
    let shared: Vec<usize> = (0..topology.edge_count()).filter(|e| topology.edge_faces(*e).len() == 2).collect();
    assert_eq!(shared.len(), 1, "{shared:?}");
    let at = crate::edge_middle(joined, shared[0]).unwrap().unwrap();
    assert!((at - middle).length() < 1e-9, "{at:?}, by hand {middle:?}");
}

/// A strip on half of a square's side, in either order (#44508): 1 + 0.5 of area. The square's
/// side is split in two (5 edges), and one of its halves is an edge of the strip's 4 as well: 8
/// edges, as many as the two had apart, 7 of them open.
#[test]
fn a_strip_on_half_of_a_squares_side_is_joined_in_either_order() {
    let square = flat_sheet(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]);
    let strip = flat_sheet(&[[0.0, -1.0], [0.5, -1.0], [0.5, 0.0], [0.0, 0.0]]);
    for (target, made) in [(&square, &strip), (&strip, &square)] {
        let joined = boundary_join(target, made).unwrap();
        joined_along_one_edge(&joined, 1.5, Vec3::new(0.25, 0.0, 0.0));
        assert_eq!((joined.edge_count(), target.edge_count() + made.edge_count()), (8, 8));
    }
}

/// An arch on one edge of a flat L with a corner on another (#44508): half a cylinder of radius
/// 5 from the L's edge y = 20 (x from 20 to 40) to the line y = 30, its corner (20, 30) on the
/// L's edge x = 20. The L has 40·20 + 20·20 = 1200, the arch π·5·20 = 100π.
#[test]
fn an_arch_with_a_corner_on_another_edge_is_joined() {
    use std::f64::consts::PI;
    let l = flat_sheet(&[[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [20.0, 20.0], [20.0, 40.0], [0.0, 40.0]]);
    let across = Plane::new(Vec3::new(20.0, 25.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
    let half = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 5.0, start: 0.0, sweep: PI };
    let arch = crate::extrude_sheet(&across, &[vec![half]], 0.0, 20.0).unwrap();
    joined_along_one_edge(&boundary_join(&l, &arch).unwrap(), 1200.0 + 100.0 * PI, Vec3::new(30.0, 20.0, 0.0));
}

/// A 40 mm square sheet on z = 0 with a 10 mm square hole in its middle, and the hole's rim: the
/// middle of each side.
fn holed_sheet() -> (Body, [Vec3; 4]) {
    let plate = crate::box_solid(Vec3::new(-20.0, -20.0, -5.0), Vec3::new(20.0, 20.0, 0.0)).unwrap();
    let cutter = crate::box_solid(Vec3::new(-5.0, -5.0, -10.0), Vec3::new(5.0, 5.0, 10.0)).unwrap();
    let sheet = copy_faces(&crate::boolean(&plate, &cutter, crate::BoolOp::Cut).unwrap().unwrap(), &[Vec3::new(15.0, 0.0, 0.0)]).unwrap();
    (sheet, [Vec3::new(0.0, -5.0, 0.0), Vec3::new(5.0, 0.0, 0.0), Vec3::new(0.0, 5.0, 0.0), Vec3::new(-5.0, 0.0, 0.0)])
}

/// The round side of a cylinder of radius 20 along x with a hole of radius 5 drilled down into it
/// from above, and four points of the hole's rim, which isn't flat.
fn holed_cylinder() -> (Body, [Vec3; 4]) {
    let round = crate::cylinder(Vec3::new(-30.0, 0.0, 0.0), Vec3::X, 20.0, 60.0).unwrap();
    let drill = crate::cylinder(Vec3::ZERO, Vec3::Z, 5.0, 30.0).unwrap();
    let drilled = crate::boolean(&round, &drill, crate::BoolOp::Cut).unwrap().unwrap();
    let low = (400.0f64 - 25.0).sqrt();
    let rim = [Vec3::new(5.0, 0.0, 20.0), Vec3::new(0.0, 5.0, low), Vec3::new(-5.0, 0.0, 20.0), Vec3::new(0.0, -5.0, low)];
    (copy_faces(&drilled, &[Vec3::new(20.0, 0.0, 20.0)]).unwrap(), rim)
}

/// Two L-shaped walls 5 high whose top edges close the square 0..10 at z = 5, and the middle of
/// each top edge: two on the first wall, two on the second.
fn two_walls() -> ([Body; 2], [Vec3; 4]) {
    use solidcraft_values::{Plane, Seg2, Vec2};
    let wall = |c: [[f64; 2]; 3]| {
        let at = |k: usize| Vec2::new(c[k][0], c[k][1]);
        crate::extrude_sheet(&Plane::XY, &[vec![Seg2::Line { a: at(0), b: at(1) }, Seg2::Line { a: at(1), b: at(2) }]], 0.0, 5.0).unwrap()
    };
    let walls = [wall([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]), wall([[10.0, 10.0], [0.0, 10.0], [0.0, 0.0]])];
    (walls, [Vec3::new(5.0, 0.0, 5.0), Vec3::new(10.0, 5.0, 5.0), Vec3::new(5.0, 10.0, 5.0), Vec3::new(0.0, 5.0, 5.0)])
}

/// Patches of the holes of [`holed_sheet`] (`sheet`) and [`holed_cylinder`] (`round`) and across [`two_walls`] (`walls`), each with
/// its area where that is known by hand: the hole's 100 mm² where nothing lifts the patch out of
/// the sheet's plane, and the square between the walls.
#[allow(clippy::type_complexity)]
fn patches(sheet: &Body, round: &Body, walls: &[Body; 2]) -> Vec<(&'static str, Option<f64>, crate::Result<(Body, PatchReport)>)> {
    let ((_, rim), (_, saddle), (_, tops)) = (holed_sheet(), holed_cylinder(), two_walls());
    let g1 = PatchSpec { continuity: Continuity::G1, ..Default::default() };
    // Test change: main's call gives the patch alone; ours gives the sheet with its hole closed, and
    // the feature takes the patch out of it, as here.
    let alone = |body: &Body, rim: &[Vec3], spec: &PatchSpec| {
        let (closed, report) = patch_edges_report(body, rim, spec)?;
        Ok((crate::patch_alone(body, &closed)?, report))
    };
    let hole = |spec: &PatchSpec| alone(sheet, &rim, spec);
    vec![
        ("plain", Some(100.0), hole(&PatchSpec::default())),
        ("tangent", Some(100.0), hole(&g1)),
        ("tangent but for one edge", Some(100.0), hole(&PatchSpec { edges: vec![(rim[0], Continuity::G0)], ..g1.clone() })),
        ("through a point 1 above", None, hole(&PatchSpec { points: vec![Vec3::new(0.0, 0.0, 1.0)], ..g1.clone() })),
        ("crowned", None, alone(round, &saddle, &PatchSpec { crown: 0.2, ..Default::default() })),
        ("across two walls", Some(100.0), patch_edges_across(&[&walls[0], &walls[1]], &tops, &PatchSpec::default())),
        ("the hole, beside a wall", Some(100.0), patch_edges_across(&[sheet, &walls[0]], &rim, &PatchSpec::default())),
    ]
}

/// The patches come out as asked: flat ones with the area by hand, the others higher than their
/// loops are (0 for the flat hole, 20 - √(20² - 5²) = 0.635 for the one in the cylinder).
fn patched_as_asked(made: &[(&'static str, Option<f64>, crate::Result<(Body, PatchReport)>)]) {
    for (what, area, made) in made {
        let (patch, report) = made.as_ref().unwrap_or_else(|e| panic!("{what}: {e}"));
        let m = crate::measure(patch).unwrap();
        assert!(patch.is_surface(), "{what}: the patch alone");
        match area {
            Some(area) => assert!((m.area / area - 1.0).abs() < 1e-6, "{what}: {} for {area}", m.area),
            None => assert!(m.bbox.max.z - m.bbox.min.z > 0.99, "{what}: {m:?}"),
        }
        assert!(report.farthest().is_some_and(|d| d < 1e-3), "{what}: {report:?}");
    }
}

/// A report that doesn't know one of its two distances has no farthest one: what isn't known
/// can't pass for 0.
#[test]
fn a_patch_report_that_does_not_know_a_distance_has_no_farthest() {
    let known = PatchReport { gap: Some(0.25), point_gap: Some(0.5), ..Default::default() };
    assert_eq!(known.farthest(), Some(0.5));
    for unknown in [PatchReport { gap: None, ..known }, PatchReport { point_gap: None, ..known }, PatchReport::default()] {
        assert_eq!(unknown.farthest(), None, "{unknown:?}");
    }
}

#[test]
fn a_patch_on_edges_is_filled_as_asked() {
    patched_as_asked(&patches(&holed_sheet().0, &holed_cylinder().0, &two_walls().0));
}

/// The same patches on surfaces another kernel gives, with as many faces and edges.
#[test]
fn a_patch_on_edges_takes_another_kernels_surfaces() {
    use crate::unrouted_tests::in_the_model;
    let want = patches(&holed_sheet().0, &holed_cylinder().0, &two_walls().0);
    let got = patches(&in_the_model(holed_sheet().0), &in_the_model(holed_cylinder().0), &two_walls().0.map(in_the_model));
    patched_as_asked(&got);
    for ((what, _, got), (.., want)) in got.iter().zip(&want) {
        let (got, want) = (&got.as_ref().unwrap().0, &want.as_ref().unwrap().0);
        assert_eq!((got.face_count(), got.edge_count()), (want.face_count(), want.edge_count()), "{what}");
    }
}

/// Values out of range are refused before anything is patched.
// Test change: main also asks a kernel that has no patch with choices; there is no such call here.
#[test]
fn a_patch_on_edges_is_refused_for_bad_values() {
    let (sheet, rim) = holed_sheet();
    for (what, at, spec) in [
        ("no edge", &rim[..0], PatchSpec::default()),
        ("a crown that is no number", &rim[..], PatchSpec { crown: f64::NAN, ..Default::default() }),
        ("a crown of 3.5", &rim[..], PatchSpec { crown: 3.5, ..Default::default() }),
        ("an edge picked at no number", &rim[..], PatchSpec { edges: vec![(Vec3::new(f64::NAN, 0.0, 0.0), Continuity::G1)], ..Default::default() }),
        ("a point at infinity", &rim[..], PatchSpec { points: vec![Vec3::new(0.0, f64::INFINITY, 0.0)], ..Default::default() }),
    ] {
        let refused = patch_edges_report(&sheet, at, &spec).map(drop);
        assert!(matches!(refused, Err(crate::KernelError::Invalid(_))), "{what}: {refused:?}");
    }
}

/// An edge 30 long beside a sheet that takes 20 of it, from 4 to 24, is measured along those 20
/// (#40199 review), and all of it where the two are sewn: with a third sheet the 20 are a seam
/// of 8 and one of 12, neither of them at the edge's middle alone.
#[test]
fn an_edge_that_runs_past_the_corners_is_measured_between_them() {
    let flat = |x: [f64; 2], z: [f64; 2]| {
        let line = Seg2::Line { a: Vec2::new(x[0], 0.0), b: Vec2::new(x[1], 0.0) };
        extrude_sheet(&Plane::XY, &[vec![line]], z[0], z[1]).unwrap()
    };
    let from = flat([0.0, 10.0], [0.0, 30.0]);
    let curve = || BoundaryCurve {
        label: "u0".into(),
        source: CurveSource::Edges { body: &from, at: vec![Vec3::new(10.0, 0.0, 15.0)] },
        continuity: Continuity::G1,
        strength: 1.0,
    };
    let beside = |made: &Body| {
        let r = boundary_side_seams(made, &curve(), 33, crate::ContinuityTolerances::default()).unwrap().expect("a chain of edges");
        assert_eq!((r.skipped, r.unmeasured), (0, 0));
        for seam in &r.seams {
            assert!(seam.gap_mm.value < 1e-9 && seam.normal_angle_deg.value < 1e-6, "{seam:?}");
            assert!(seam.points.iter().all(|p| (4.0 - 1e-9..=24.0 + 1e-9).contains(&p.z)), "{seam:?}");
        }
        let mut lengths: Vec<f64> = r.seams.iter().map(|s| s.length).collect();
        lengths.sort_by(f64::total_cmp);
        lengths
    };
    let near = |got: &[f64], want: &[f64]| {
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6), "{got:?} against {want:?}");
    };
    let (whole, low, high) = (flat([10.0, 20.0], [4.0, 24.0]), flat([10.0, 20.0], [4.0, 12.0]), flat([10.0, 20.0], [12.0, 24.0]));
    near(&beside(&whole), &[20.0]);
    near(&beside(&stitch(&[&from, &whole], 0.01).unwrap()), &[20.0]);
    near(&beside(&stitch(&[&from, &low, &high], 0.01).unwrap()), &[8.0, 12.0]);
}

/// Two boxes, one standing on the other with their fronts flush, taken apart and stitched into
/// one body: rounding the lower box's whole front edge takes only the round away. It counted
/// the upper box as a hollow of the lower one, twice its volume short, with no warning (#43775).
#[test]
fn a_round_keeps_a_stitched_on_box_solid() {
    for (lower, from, to, radius) in [
        ([100.0, 57.1, 38.0], [25.8, 0.0, 38.0], [74.3, 22.1, 72.9], 1.14),
        ([100.0, 56.5, 21.0], [10.2, 0.0, 21.0], [89.8, 44.8, 41.7], 0.63),
        ([40.0, 29.0, 17.8], [0.0, 0.0, 17.8], [22.7, 10.8, 24.2], 0.53),
    ] {
        let at = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        let mut faces = Vec::new();
        for (a, b) in [([0.0; 3], lower), (from, to)] {
            faces.extend(unstitch(&crate::box_solid(at(a), at(b)).unwrap(), &[]).unwrap().0);
        }
        let sewn = stitch_at_requested_tolerance(&faces.iter().collect::<Vec<_>>(), 0.0).unwrap();
        let edge = crate::tangent_chain(&sewn, &[Vec3::new(lower[0] - 1.0, 0.0, lower[2])]).unwrap();
        let (rounded, _) = crate::fillet_removing(&sewn, &edge, radius, crate::FilletTurn::Mitre).unwrap();
        let volume = |b: &Body| crate::measure(b).unwrap().volume;
        let round = radius * radius * (1.0 - std::f64::consts::FRAC_PI_4) * lower[0];
        let taken = volume(&sewn) - volume(&rounded);
        assert!((taken - round).abs() < 1e-6, "{lower:?}: took {taken}, the round is {round}");
    }
}

/// A loft from a regular outline (corners 20 out) to a circle 40 above it, thickened by 1
/// (#41241): beside a corner the two walls touch at the circle, and it was refused for a kink there.
///
/// The volumes are the walls' slabs by Steiner's formula: ended at the mirror planes through
/// the edges inwards, and with the wedges d^2 tan(theta / 2) along each edge outwards.
#[test]
fn a_loft_from_corners_to_a_circle_thickens() {
    for (sides, radius, t, want) in [(6, 15.0, -1.0, 4136.198), (7, 12.0, 1.0, 4021.9873 + 76.5068), (7, 17.0, 1.0, 4604.4210 + 68.7290)] {
        let what = format!("{sides} sides to {radius}, by {t}");
        let corner = |i: usize| {
            let a = std::f64::consts::TAU * (i % sides) as f64 / sides as f64;
            Vec2::new(20.0 * a.det_cos(), 20.0 * a.det_sin())
        };
        let outline = (0..sides).map(|i| Seg2::Line { a: corner(i), b: corner(i + 1) }).collect();
        let circle = Loop2::circle_from(Vec2::ZERO, radius, 0.0).segs;
        let joins = [vec![false; sides], (0..circle.len()).map(|i| i > 0).collect()];
        let shape = LoftShape { homogeneous_spacing: true, steady_halves: true, ..LoftShape::default() };
        let secs = [(Plane::XY, outline), (Plane::XY.offset(40.0), circle)];
        let sheet = loft_sheet_shaped(&secs, &joins, &[], crate::RailFit::Scale, true, &shape).unwrap();
        let solid = thicken(&sheet, t, false).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!((solid.validity(), solid.face_count()), (vec![], 4 * sides), "{what}");
        let volume = measure(&solid).unwrap().volume;
        assert!(rel(volume, want) < 2e-5, "{what}: {volume}");
    }
}

// y = 5 - x²/20, extruded along z. The underlying surface has a knot at z = 5,
// just inside the trim. The two upright edges themselves are straight.
#[test]
fn thicken_a_sheet_trimmed_just_past_a_surface_knot() {
    let section = [(-10.0, 0.0), (-5.0, 5.0), (0.0, 5.0), (5.0, 5.0), (10.0, 0.0)];
    let u = vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0];
    let bottom = 5.0 - 1e-7;
    let row = |z| section.map(|(x, y)| Vec3::new(x, y, z));
    let points = [row(0.0), row(5.0), row(10.0)].concat();
    let whole = tensor_sheet(&NurbsSurface::new([2, 1], [u, vec![0.0, 0.0, 0.5, 1.0, 1.0]], &points, &[1.0; 15]).unwrap()).unwrap();
    let cut = crate::SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, 0.0, bottom), Vec3::Z).unwrap());
    let sheet = crate::trim(&whole, &cut, Vec3::new(0.0, 5.0, 8.0)).unwrap();
    // The cross section turns through π/2 and has length 10(√2 + asinh(1)).
    let length = 10.0 * (2f64.sqrt() + 1f64.det_asinh());
    for t in [1.0, -1.0] {
        let wall = thicken(&sheet, t, false).unwrap();
        let expected = (10.0 - bottom) * (length - t * std::f64::consts::FRAC_PI_4);
        let m = measure(&wall).unwrap();
        assert_eq!((m.faces, m.edges), (6, 12));
        assert!((m.volume - expected).abs() < 1e-4, "{} vs {expected}", m.volume);
    }
}
