//! An edge on an intersection curve (#1252): meshing it, and sampling where two bodies meet,
//! neither panics nor gives non-finite points.

use solidcraft_geom::Vec3Geom as _;
use solidcraft_values::Vec3;

/// A cylinder through a sphere off its axis: the two meet along traced intersection curves.
/// Their union meshes to finite points, and the curves where they meet sample to finite points.
#[test]
fn intersection_edges_mesh_and_sample_finite() {
    let s = crate::sphere(Vec3::new(0.0, 0.0, 0.0), 5.0).unwrap();
    let c = crate::cylinder(Vec3::new(1.5, 0.0, -10.0), Vec3::Z, 2.0, 20.0).unwrap();
    let joined = crate::boolean(&s, &c, crate::BoolOp::Union).unwrap().unwrap();
    let mesh = joined.mesh(&crate::MeshTolerance::chord(0.01)).unwrap();
    assert!(mesh.positions.iter().all(|p| p.is_finite()));
    let edges = crate::meeting_edges(&s, None, &c, None, 0.01).unwrap();
    assert!(!edges.is_empty());
    assert!(edges.iter().all(|e| e.points.len() >= 2 && e.points.iter().all(|p| p.is_finite())));
}

/// The sheet over the straight line from `a` to `b` in `plane`, from `start` to `end` along its
/// normal.
fn flat_sheet(plane: &solidcraft_values::Plane, a: [f64; 2], b: [f64; 2], start: f64, end: f64) -> crate::Body {
    use solidcraft_values::{Seg2, Vec2};
    let line = Seg2::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) };
    crate::extrude_sheet(plane, &[vec![line]], start, end).unwrap()
}

/// #37151: a web standing on a base sheet meets it in one line whichever is given first. The base
/// is z = 0 over x and y from -50 to 50, the web y = 0 over x from -40 to 40, so they share the
/// points (x, 0, 0) with x from -40 to 40. Where the web ends on the base (z from 0) that line is
/// the web's own edge; where it crosses the base (z from -30) it is an edge of neither.
#[test]
fn a_sheet_that_ends_on_another_meets_it_in_either_order() {
    use solidcraft_values::Plane;
    let base = flat_sheet(&Plane::XZ, [-50.0, 0.0], [50.0, 0.0], -50.0, 50.0);
    let ends = [Vec3::new(-40.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 0.0)];
    for foot in [0.0, -30.0] {
        let web = flat_sheet(&Plane::XY, [-40.0, 0.0], [40.0, 0.0], foot, 30.0);
        for (order, a, b) in [("web first", &web, &base), ("base first", &base, &web)] {
            for face in [None, Some(&[0][..])] {
                let edges = crate::intersection::meeting_edges(a, face, b, face, 1e-2).unwrap();
                assert_eq!(edges.len(), 1, "foot {foot}, {order}, face {face:?}");
                let (p, q) = (*edges[0].points.first().unwrap(), *edges[0].points.last().unwrap());
                let off = p.dist(ends[0]).max(q.dist(ends[1])).min(p.dist(ends[1]).max(q.dist(ends[0])));
                assert!(off < 1e-8, "foot {foot}, {order}, face {face:?}: {p:?} to {q:?}");
            }
        }
    }
}

/// #37151: a web that meets a tube on both sides, on one of them with its own side edge. The tube
/// is of radius 10 about z, z from -5 to 25, one face whose seam is at x = 0; the web is y = 0, x from
/// -30 to 10, z from 0 to 20. The plane y = 0 cuts the tube in the lines x = -10 and x = 10, and the
/// web holds both over z from 0 to 20, the second as its side. With the web first the line it always
/// gave (x = -10) stays the first.
#[test]
fn a_web_that_crosses_a_tube_and_ends_on_it_meets_it_twice_in_either_order() {
    use solidcraft_values::{Plane, Seg2, Vec2};
    use std::f64::consts::{FRAC_PI_2, TAU};
    let round = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: FRAC_PI_2, sweep: TAU };
    let tube = crate::extrude_sheet(&Plane::XY, &[vec![round]], -5.0, 25.0).unwrap();
    let web = flat_sheet(&Plane::XY, [-30.0, 0.0], [10.0, 0.0], 0.0, 20.0);
    for (order, a, b) in [("web first", &web, &tube), ("tube first", &tube, &web)] {
        let edges = crate::intersection::meeting_edges(a, None, b, None, 1e-2).unwrap();
        assert_eq!(edges.len(), 2, "{order}: {edges:?}");
        let mut at = Vec::new();
        for e in &edges {
            let (p, q) = (*e.points.first().unwrap(), *e.points.last().unwrap());
            let x = 10.0 * p.x.signum();
            let ends = [Vec3::new(x, 0.0, 0.0), Vec3::new(x, 0.0, 20.0)];
            let off = p.dist(ends[0]).max(q.dist(ends[1])).min(p.dist(ends[1]).max(q.dist(ends[0])));
            // The kernel's working tolerance: where it places a crossing.
            assert!(off < 1e-5, "{order}: {p:?} to {q:?}");
            at.push((x, e.on_own_edge));
        }
        if order == "web first" {
            assert_eq!(at, [(-10.0, false), (10.0, true)]);
        } else {
            at.sort_by(|l, r| l.0.total_cmp(&r.0));
            assert_eq!(at, [(-10.0, false), (10.0, false)]);
        }
    }
}

/// #37151: a web whose foot steps down through the base. The base is z = 0 over x and y from -50 to
/// 50; the web is y = 0, x from -40 to 40, up to z = 30, its foot at z = 0 where x < 0 and at z = -30
/// where x > 0. They share (x, 0, 0) for x from -40 to 40: the web's own edge up to x = 0, then a
/// line across it. The edges cover that once, without a gap or a doubled part.
#[test]
fn a_web_with_a_stepped_foot_meets_the_base_along_its_whole_length_in_either_order() {
    use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};
    let base = flat_sheet(&Plane::XZ, [-50.0, 0.0], [50.0, 0.0], -50.0, 50.0);
    let upright = Plane { origin: Vec3::ZERO, x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0) };
    let corners = [[-40.0, 0.0], [0.0, 0.0], [0.0, -30.0], [40.0, -30.0], [40.0, 30.0], [-40.0, 30.0]].map(|c| Vec2::new(c[0], c[1]));
    let segs = (0..6).map(|i| Seg2::Line { a: corners[i], b: corners[(i + 1) % 6] }).collect();
    let web = crate::patch_region(&upright, &Region2 { outer: Loop2 { segs }, holes: Vec::new() }).unwrap();
    for (order, a, b) in [("web first", &web, &base), ("base first", &base, &web)] {
        for face in [None, Some(&[0][..])] {
            let edges = crate::intersection::meeting_edges(a, face, b, face, 1e-2).unwrap();
            let mut spans: Vec<[f64; 2]> = Vec::new();
            for e in &edges {
                assert!(e.points.iter().all(|p| p.y.abs().max(p.z.abs()) < 1e-5), "{order}, face {face:?}: {:?}", e.points);
                let (p, q) = (e.points.first().unwrap().x, e.points.last().unwrap().x);
                spans.push([p.min(q), p.max(q)]);
            }
            spans.sort_by(|l, r| l[0].total_cmp(&r[0]));
            let mut end = -40.0;
            for [from, to] in &spans {
                assert!((from - end).abs() < 1e-5, "{order}, face {face:?}: {spans:?}");
                end = *to;
            }
            assert!((end - 40.0).abs() < 1e-5, "{order}, face {face:?}: {spans:?}");
        }
    }
}

/// #37151: two boxes that touch over part of a face each. The upper is [0, 10]² by z from 0 to 10,
/// the lower [5, 15]² by z from -10 to 0, so they touch over the square [5, 10]² at z = 0. Its sides
/// x = 5 and y = 5 are the lower box's edges and x = 10 and y = 10 the upper one's, each 5 long. The
/// sides on the second box's edges are new to the first and come first, then those on its own.
#[test]
fn boxes_that_touch_over_part_of_a_face_meet_along_all_four_sides_in_either_order() {
    let upper = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
    let lower = crate::box_solid(Vec3::new(5.0, 5.0, -10.0), Vec3::new(15.0, 15.0, 0.0)).unwrap();
    // For each order, the coordinate its own two sides lie at, and the other box's.
    for (order, a, b, own, other) in [("upper first", &upper, &lower, 10.0, 5.0), ("lower first", &lower, &upper, 5.0, 10.0)] {
        let edges = crate::intersection::meeting_edges(a, None, b, None, 1e-2).unwrap();
        let flags: Vec<bool> = edges.iter().map(|e| e.on_own_edge).collect();
        assert_eq!(flags, [false, false, true, true], "{order}: {edges:?}");
        let ends_at = |e: &crate::intersection::MeetingEdge, s: Vec3, t: Vec3| {
            let (p, q) = (*e.points.first().unwrap(), *e.points.last().unwrap());
            p.dist(s).max(q.dist(t)).min(p.dist(t).max(q.dist(s))) < 1e-5
        };
        for (pair, c) in [(&edges[..2], other), (&edges[2..], own)] {
            let sides = [[Vec3::new(c, 5.0, 0.0), Vec3::new(c, 10.0, 0.0)], [Vec3::new(5.0, c, 0.0), Vec3::new(10.0, c, 0.0)]];
            for [s, t] in sides {
                assert_eq!(pair.iter().filter(|e| ends_at(e, s, t)).count(), 1, "{order}, {s:?} to {t:?}: {edges:?}");
            }
        }
    }
}

/// Imprinting each by the other (#37151) finds no curve where there is none: a web 1 mm above the
/// base, and a web whose foot is the base's own side (that base runs over y from 0 to 50, both
/// over x from -40 to 40), an edge of each, so a new edge of neither.
#[test]
fn sheets_apart_or_touching_edge_to_edge_have_no_meeting_curve() {
    use solidcraft_values::Plane;
    let whole = flat_sheet(&Plane::XZ, [-50.0, 0.0], [50.0, 0.0], -50.0, 50.0);
    let half = flat_sheet(&Plane::XZ, [-40.0, 0.0], [40.0, 0.0], 0.0, 50.0);
    for (what, base, foot) in [("apart", &whole, 1.0), ("edge to edge", &half, 0.0)] {
        let web = flat_sheet(&Plane::XY, [-40.0, 0.0], [40.0, 0.0], foot, 30.0);
        for (order, a, b) in [("web first", &web, base), ("base first", base, &web)] {
            let edges = crate::intersection::meeting_edges(a, None, b, None, 1e-2).unwrap();
            assert!(edges.is_empty(), "{what}, {order}: {edges:?}");
        }
    }
}

/// A face and itself, and two faces of one block, share only edges that both have: no new curve. The block's
/// side with another block's underside, which crosses it, gives that one line.
#[test]
fn faces_of_one_body_have_no_meeting_curve() {
    let block = crate::box_solid(Vec3::ZERO, Vec3::new(100.0, 100.0, 100.0)).unwrap();
    for f in 0..block.face_count() {
        for g in 0..block.face_count() {
            let edges = crate::intersection::meeting_edges(&block, Some(&[f]), &block, Some(&[g]), 1e-2).unwrap();
            assert!(edges.is_empty(), "faces {f} and {g}: {edges:?}");
        }
    }
    let other = crate::box_solid(Vec3::new(-50.0, 25.0, 50.0), Vec3::new(50.0, 125.0, 150.0)).unwrap();
    let at = |b: &crate::Body, p: Vec3| b.nearest_face(p).unwrap().1;
    let (side, under) = (at(&block, Vec3::new(0.0, 50.0, 10.0)), at(&other, Vec3::new(-20.0, 50.0, 50.0)));
    let edges = crate::intersection::meeting_edges(&block, Some(&[side]), &other, Some(&[under]), 1e-2).unwrap();
    let length: f64 = edges.iter().map(|e| e.points.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()).sum();
    assert!((length - 75.0).abs() < 1e-6, "{edges:?}");
    assert!(edges.iter().all(|e| e.points.iter().all(|p| p.x.abs() < 1e-9 && (p.z - 50.0).abs() < 1e-9)), "{edges:?}");
}

/// The cubic Bézier pieces of the C1 spline through `fit` (each point's tangent half the chord of
/// its neighbours), as a sketch's fit spline gives them.
fn c1_pieces(fit: &[[f64; 2]]) -> Vec<solidcraft_values::Seg2> {
    use solidcraft_values::{Seg2, Vec2};
    let p: Vec<Vec2> = fit.iter().map(|q| Vec2::new(q[0], q[1])).collect();
    let n = p.len();
    let t: Vec<Vec2> = (0..n).map(|i| (p[(i + 1).min(n - 1)] - p[i.saturating_sub(1)]) * 0.5).collect();
    (0..n - 1).map(|i| Seg2::Cubic { p0: p[i], p1: p[i] + t[i] / 3.0, p2: p[i + 1] - t[i + 1] / 3.0, p3: p[i + 1] }).collect()
}

/// #41870: the tube fits between the four sides. Each horizontal face therefore meets it
/// in a full circle about z. A rim at one end comes after the crossing in tube-first order.
#[test]
fn a_tube_ending_on_a_box_keeps_its_rim_beside_the_crossing() {
    use solidcraft_values::{Plane, Seg2, Vec2};
    use std::f64::consts::TAU;

    let block = crate::box_solid(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(60.0, 60.0, 10.0)).unwrap();
    for (radius, from, to) in [(9.5, 0.0, 20.0), (9.6, 0.0, 20.0), (10.0, 0.0, 20.0), (10.0, -5.0, 10.0), (10.0, -5.0, 15.0)] {
        let round = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius, start: 0.0, sweep: TAU };
        let tube = crate::extrude_sheet(&Plane::XY, &[vec![round]], from, to).unwrap();
        for (tube_first, a, b) in [(true, &tube, &block), (false, &block, &tube)] {
            let edges = crate::intersection::meeting_edges(a, None, b, None, 1e-2).unwrap();
            let case = format!("radius {radius}, z {from}..{to}, tube first {tube_first}");
            assert_eq!(edges.len(), 2, "{case}");
            assert!(!edges[0].on_own_edge, "{case}");
            for z in [0.0, 10.0] {
                let edge = edges.iter().find(|e| (e.points[0].z - z).abs() < 1e-8).unwrap_or_else(|| panic!("{case}: missing z = {z}"));
                assert_eq!(edge.on_own_edge, tube_first && (z == from || z == to), "{case}");
                let length = crate::route::curves::arc_length(&edge.curve, Some(edge.interval)).unwrap();
                assert!((length - TAU * radius).abs() < 1e-7, "{case}: {length}");
                assert!(edge.points[0].dist(*edge.points.last().unwrap()) < 1e-8, "{case}");
                let centre = Vec3::new(0.0, 0.0, z);
                assert!(edge.points.iter().all(|p| (p.z - z).abs() < 1e-8 && (p.dist(centre) - radius).abs() < 1e-8), "{case}");
            }
        }
    }
}

/// The wall lies inside all four sides, so its foot and its crossing each run
/// along the whole spline, from (-18, 2) to (18, -2) in the xy plane.
#[test]
fn a_wavy_wall_keeps_both_its_foot_and_its_crossing() {
    use solidcraft_values::Plane;
    let fit: Vec<_> = (0..10).map(|i| [4.0 * f64::from(i) - 18.0, if i % 2 == 0 { 2.0 } else { -2.0 }]).collect();
    let wall = crate::extrude_sheet_whole_curves(&Plane::XY, &[c1_pieces(&fit)], 0.0, 20.0, &|_, _| true).unwrap();
    let block = crate::box_solid(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(60.0, 60.0, 10.0)).unwrap();
    let edges = crate::intersection::meeting_edges(&wall, None, &block, None, 1e-2).unwrap();
    assert_eq!(edges.len(), 2);
    for (e, z) in edges.iter().zip([10.0, 0.0]) {
        assert_eq!(e.on_own_edge, z == 0.0);
        let a = Vec3::new(-18.0, 2.0, z);
        let b = Vec3::new(18.0, -2.0, z);
        let (p, q) = (e.points[0], *e.points.last().unwrap());
        assert!(p.dist(a).max(q.dist(b)).min(p.dist(b).max(q.dist(a))) < 1e-5);
    }
}

/// The length of a meeting edge, along its exact curve.
fn length(e: &crate::MeetingEdge) -> f64 {
    crate::route::curves::arc_length(&e.curve, Some(e.interval)).unwrap()
}

/// #43348: a tube of radius 28 centred at (10, 0) on a 60 x 60 x 10 box reaches past
/// the box's side at x = 30. Both pick orders give the same arcs at z = 0 and z = 10,
/// and the two upright lines at x = 30.
///
/// Test change: an upright line may run up or down. Main's test looks for both of them running up; with scx
/// one runs down. The port coordinator's decision: no shape depends on a meeting edge's direction, so the
/// test takes either. Both lines are asked for at x = 30 from z = 0 to z = 10, one on each side of the
/// tube's axis.
#[test]
fn a_tube_reaching_past_a_box_side_keeps_its_rim_in_either_order() {
    use solidcraft_math::det::DetMath;
    use solidcraft_values::{Plane, Seg2, Vec2};
    use std::f64::consts::TAU;

    let block = crate::box_solid(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 10.0)).unwrap();
    let round = Seg2::Arc { center: Vec2::new(10.0, 0.0), radius: 28.0, start: 0.0, sweep: TAU };
    let tube = crate::extrude_sheet(&Plane::XY, &[vec![round]], 0.0, 20.0).unwrap();
    let arc = 28.0 * (TAU - 2.0 * (20.0_f64 / 28.0).det_acos());
    let mut expected = vec![10.0, 10.0, arc, arc];
    expected.sort_by(f64::total_cmp);
    for (tube_first, a, b) in [(true, &tube, &block), (false, &block, &tube)] {
        let case = if tube_first { "tube first" } else { "box first" };
        let edges = crate::meeting_edges(a, None, b, None, 1e-2).unwrap();
        assert_eq!(edges.len(), 4, "{case}: {edges:?}");
        let mut lengths: Vec<f64> = edges.iter().map(|e| length(e)).collect();
        lengths.sort_by(f64::total_cmp);
        for (got, want) in lengths.iter().zip(&expected) {
            assert!((got - want).abs() < 1e-7, "{case}: {lengths:?} against {expected:?}");
        }
        for z in [0.0, 10.0] {
            let edge =
                edges.iter().find(|e| e.points.iter().all(|p| (p.z - z).abs() < 1e-8)).unwrap_or_else(|| panic!("{case}: missing arc at z = {z}"));
            assert_eq!(edge.on_own_edge, tube_first && z == 0.0, "{case}, z = {z}");
        }
        let ends = |e: &crate::MeetingEdge| (e.points[0], *e.points.last().unwrap());
        let upright = |e: &&crate::MeetingEdge| {
            let (p, q) = ends(e);
            p.z.min(q.z).abs() < 1e-8 && (p.z.max(q.z) - 10.0).abs() < 1e-8
        };
        let lines: Vec<_> = edges.iter().filter(upright).collect();
        assert_eq!(lines.len(), 2, "{case}: {edges:?}");
        // the tube's circle is at y = ±sqrt(28² - 20²) there
        let side = 384.0_f64.sqrt();
        for y in [-side, side] {
            let here = |p: Vec3| (p.x - 30.0).abs() < 1e-8 && (p.y - y).abs() < 1e-7;
            assert!(lines.iter().any(|e| here(ends(e).0) && here(ends(e).1)), "{case}: no upright line at y = {y}");
        }
    }
}
