//! Offset of a curve along a face ([`offset_on_face`]): closed-form values on planes, cylinders, a
//! spline extrusion (all developable: the offset unrolled) and a sphere (along its meridians), the
//! deviation reported on a ruled loft, the cut at a face's boundary, and the refusals.

use scx_curve::Curve;
use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use std::f64::consts::{PI, TAU};

use crate::*;

const TOL: f64 = 1e-4;

fn points(c: &(Curve, [f64; 2]), n: usize) -> Vec<Vec3> {
    let [a, b] = c.1;
    (0..=n).map(|k| Vec3::from(c.0.point(a + (b - a) * k as f64 / n as f64).to_array())).collect()
}

/// The line from `a` to `b` on [0, 1].
fn line(a: [f64; 3], b: [f64; 3]) -> (Curve, [f64; 2]) {
    (Curve::Line(scx_curve::Line::through(crate::scx::point(a), crate::scx::point(b)).unwrap()), [0.0, 1.0])
}

fn length(c: &(Curve, [f64; 2])) -> f64 {
    points(c, 4000).windows(2).map(|w| w[0].dist(w[1])).sum()
}

fn ends(c: &(Curve, [f64; 2])) -> (Vec3, Vec3) {
    let p = points(c, 1);
    (p[0], p[1])
}

/// The pair of ends in either order matches `(a, b)`.
fn same_ends((p, q): (Vec3, Vec3), a: Vec3, b: Vec3, tol: f64) -> bool {
    (p.dist(a) <= tol && q.dist(b) <= tol) || (p.dist(b) <= tol && q.dist(a) <= tol)
}

/// A strip of the XZ plane, x in [0, 40], z in [0, 30]: one planar face.
fn plane_strip() -> Body {
    extrude_sheet(&Plane::XY, &[vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(40.0, 0.0) }]], 0.0, 30.0).unwrap()
}

#[test]
fn offset_of_a_plane_strips_side_edge_is_the_parallel_line() {
    let body = plane_strip();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0)), 10.0, Vec3::new(20.0, 0.0, 15.0), TOL).unwrap();
    assert_eq!(r.curves.len(), 1);
    assert!(!r.clipped && r.deviation <= 1e-9, "{r:?}");
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.x - 10.0).abs() < 1e-9 && p.y.abs() < 1e-9), "{r:?}");
    assert!(same_ends(ends(&r.curves[0]), Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 30.0), 1e-9));
    // The bottom edge (z = 0), by 7: the line z = 7 across the whole strip.
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(20.0, 0.0, 0.0)), 7.0, Vec3::new(20.0, 0.0, 15.0), TOL).unwrap();
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.z - 7.0).abs() < 1e-9));
    assert!((length(&r.curves[0]) - 40.0).abs() < 1e-9);
}

#[test]
fn offset_of_a_discs_rim_is_the_smaller_circle() {
    let body = patch_region(&Plane::XY, &Region2 { outer: Loop2::circle(Vec2::ZERO, 10.0), holes: vec![] }).unwrap();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(10.0, 0.0, 0.0)), 3.0, Vec3::ZERO, TOL).unwrap();
    let total: f64 = r.curves.iter().map(length).sum();
    assert!((total - TAU * 7.0).abs() < 1e-4, "{total}");
    for c in &r.curves {
        assert!(points(c, 64).iter().all(|p| (p.x.det_hypot(p.y) - 7.0).abs() < TOL && p.z.abs() < 1e-9));
    }
    assert!(r.deviation <= TOL, "{r:?}");
}

#[test]
fn offset_past_the_radius_inward_folds_and_is_refused() {
    let body = patch_region(&Plane::XY, &Region2 { outer: Loop2::circle(Vec2::ZERO, 10.0), holes: vec![] }).unwrap();
    let e = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(10.0, 0.0, 0.0)), 12.0, Vec3::ZERO, TOL).unwrap_err();
    assert!(e.to_string().contains("folds over itself"), "{e}");
}

/// The scratch sheet: an arc 40 wide rising 8 (radius 29, centre (20, −21)), extruded 30 along z.
fn scratch_sheet() -> Body {
    let start = 21f64.det_atan2(20.0);
    let arc = Seg2::Arc { center: Vec2::new(20.0, -21.0), radius: 29.0, start, sweep: PI - 2.0 * start };
    extrude_sheet(&Plane::XY, &[vec![arc]], 0.0, 30.0).unwrap()
}

#[test]
fn offset_on_the_scratch_sheet_is_the_unrolled_offset_not_the_projection() {
    let body = scratch_sheet();
    assert_eq!(body.scx().unwrap().faces().len(), 1);
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0)), 10.0, Vec3::new(20.0, 8.0, 15.0), TOL).unwrap();
    // 10 mm along the arc from (0, 0): the angle from the centre turns by 10/29.
    let phi = 21f64.det_atan2(-20.0) - 10.0 / 29.0;
    let (x, y) = (20.0 + 29.0 * phi.det_cos(), -21.0 + 29.0 * phi.det_sin());
    assert!((x - 8.276).abs() < 1e-3, "{x}");
    // The projection along the sketch normal would put it at x = 10: 1.724 mm off.
    assert!((10.0 - x - 1.724).abs() < 1e-3, "{x}");
    assert_eq!(r.curves.len(), 1);
    assert!(r.deviation <= 1e-6, "{r:?}");
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.x - x).abs() < 1e-6 && (p.y - y).abs() < 1e-6), "{r:?} vs {x} {y}");
    assert!(same_ends(ends(&r.curves[0]), Vec3::new(x, y, 0.0), Vec3::new(x, y, 30.0), 1e-6));
    // The arc edge at z = 0, by 12: the same arc at z = 12, 29 × 1.52205 = 44.139 mm long.
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(20.0, 8.0, 0.0)), 12.0, Vec3::new(20.0, 8.0, 15.0), TOL).unwrap();
    let sweep = PI - 2.0 * 21f64.det_atan2(20.0);
    assert!((length(&r.curves[0]) - 29.0 * sweep).abs() < 1e-3, "{}", length(&r.curves[0]));
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.z - 12.0).abs() < 1e-6 && ((p.x - 20.0).det_hypot(p.y + 21.0) - 29.0).abs() < TOL));
}

#[test]
fn offset_of_a_cylinders_rim_is_the_circle_up_its_side() {
    let body = cylinder(Vec3::ZERO, Vec3::Z, 5.0, 20.0).unwrap();
    let (face, _) = body.scx().unwrap().faces().enumerate().find(|(_, f)| !matches!(f.surface(), scx_surface::Surface::Plane(_))).unwrap();
    let rim = Vec3::new(5.0 * 2f64.det_cos(), 5.0 * 2f64.det_sin(), 0.0);
    let r = offset_on_face(&body, face, OffsetFrom::Edge(rim), 6.0, Vec3::new(rim.x, rim.y, 10.0), TOL).unwrap();
    let total: f64 = r.curves.iter().map(length).sum();
    assert!((total - TAU * 5.0).abs() < 1e-3, "{total}");
    for c in &r.curves {
        assert!(points(c, 16).iter().all(|p| (p.z - 6.0).abs() < 1e-6 && (p.x.det_hypot(p.y) - 5.0).abs() < TOL));
    }
}

/// A cubic profile extruded 30 along z: a spline surface (developable).
fn spline_sheet() -> (Body, Seg2) {
    let cubic = Seg2::Cubic { p0: Vec2::new(0.0, 0.0), p1: Vec2::new(10.0, 15.0), p2: Vec2::new(30.0, -10.0), p3: Vec2::new(40.0, 5.0) };
    (extrude_sheet(&Plane::XY, &[vec![cubic]], 0.0, 30.0).unwrap(), cubic)
}

/// The point at arc length `s` along the cubic from its start (Simpson's rule, bisection).
fn cubic_at_length(c: Seg2, s: f64) -> Vec2 {
    let Seg2::Cubic { p0, p1, p2, p3 } = c else { panic!() };
    let at = |t: f64| p0 * (1.0 - t).det_powi(3) + p1 * (3.0 * t * (1.0 - t).det_powi(2)) + p2 * (3.0 * t * t * (1.0 - t)) + p3 * t.det_powi(3);
    let speed = |t: f64| ((p1 - p0) * (3.0 * (1.0 - t).det_powi(2)) + (p2 - p1) * (6.0 * t * (1.0 - t)) + (p3 - p2) * (3.0 * t * t)).len();
    let len = |b: f64| {
        let n = 2000;
        let h = b / n as f64;
        (0..=n)
            .map(|k| {
                speed(k as f64 * h)
                    * if k == 0 || k == n {
                        1.0
                    } else if k % 2 == 1 {
                        4.0
                    } else {
                        2.0
                    }
            })
            .sum::<f64>()
            * h
            / 3.0
    };
    let (mut a, mut b) = (0.0, 1.0);
    for _ in 0..60 {
        let m = 0.5 * (a + b);
        if len(m) < s { a = m } else { b = m }
    }
    at(0.5 * (a + b))
}

#[test]
fn offset_on_a_spline_extrusion_is_the_profile_point_at_that_arc_length() {
    let (body, cubic) = spline_sheet();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0)), 10.0, Vec3::new(20.0, 2.5, 15.0), TOL).unwrap();
    let q = cubic_at_length(cubic, 10.0);
    assert_eq!(r.curves.len(), 1);
    assert!(r.deviation <= TOL, "{r:?}");
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.x - q.x).abs() < 1e-5 && (p.y - q.y).abs() < 1e-5), "{r:?} vs {q:?}");
    assert!((length(&r.curves[0]) - 30.0).abs() < 1e-5);
}

#[test]
fn offset_on_a_sphere_runs_down_the_meridians() {
    // A zone of the sphere of radius 20 about y, latitudes 0.2 to 1.2 rad, all the way round.
    let arc = Seg2::Arc { center: Vec2::ZERO, radius: 20.0, start: 0.2, sweep: 1.0 };
    let body = revolve_sheet(&Plane::XY, &[vec![arc]], Vec2::ZERO, Vec2::Y, 0.0, TAU).unwrap();
    // Picked opposite the profile (the seam).
    let low = Vec3::new(-20.0 * 0.2f64.det_cos(), 20.0 * 0.2f64.det_sin(), 0.0);
    let toward = Vec3::new(-20.0 * 0.7f64.det_cos(), 20.0 * 0.7f64.det_sin(), 0.0);
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(low), 5.0, toward, TOL).unwrap();
    // Latitude 0.2 + 5/20: a circle of radius 20 cos 0.45 at height 20 sin 0.45.
    let (rad, h) = (20.0 * 0.45f64.det_cos(), 20.0 * 0.45f64.det_sin());
    let total: f64 = r.curves.iter().map(length).sum();
    assert!((total - TAU * rad).abs() < 1e-3, "{total} vs {}", TAU * rad);
    for c in &r.curves {
        for p in points(c, 32) {
            assert!((p.y - h).abs() < TOL && (p.x.det_hypot(p.z) - rad).abs() < TOL, "{p:?}");
        }
    }
    assert!(r.deviation <= TOL, "{r:?}");
}

#[test]
fn offset_on_a_ruled_loft_reports_its_deviation() {
    // An arc at z = 0 lofted to a line at z = 30: a ruled surface that twists.
    let arc = Seg2::Arc { center: Vec2::new(20.0, -21.0), radius: 29.0, start: 21f64.det_atan2(20.0), sweep: PI - 2.0 * 21f64.det_atan2(20.0) };
    let top = Plane { origin: Vec3::new(0.0, 0.0, 30.0), ..Plane::XY };
    let body = loft_sheet(&[(Plane::XY, vec![arc]), (top, vec![Seg2::Line { a: Vec2::new(40.0, 0.0), b: Vec2::new(0.0, 0.0) }])]).unwrap();
    let s = body.scx().unwrap().faces().next().unwrap().surface().clone();
    // The bottom arc, by 8 up the face.
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(20.0, 8.0, 0.0)), 8.0, Vec3::new(20.0, 4.0, 15.0), 0.01)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(!r.curves.is_empty());
    assert!(r.deviation > 0.0 && r.deviation <= 0.01, "{r:?}");
    for c in &r.curves {
        for p in points(c, 32) {
            let q = crate::scx::point(p.into());
            let uv = crate::scx::with_cx(|cx| {
                let mut budget = cx.budget();
                s.invert(q, None, None, &mut budget, cx.stop).unwrap().foot().at
            });
            assert!(Vec3::from(s.point(uv).to_array()).dist(p) <= 0.01, "{p:?} is off the face");
            // Along the face it is 8 from the bottom edge; straight up, no more than that.
            assert!(p.z <= 8.0 + 1e-6 && p.z > 4.0, "{p:?}");
        }
    }
}

#[test]
fn offset_of_a_trapezoids_base_is_cut_by_its_slanted_sides() {
    let outer = Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(30.0, 20.0), Vec2::new(10.0, 20.0)]);
    let body = patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(20.0, 0.0, 0.0)), 5.0, Vec3::new(20.0, 10.0, 0.0), TOL).unwrap();
    assert!(r.clipped);
    assert_eq!(r.curves.len(), 1);
    // To the boundary test's width (10⁻⁶ of the body's size): the cut ends on the slanted sides.
    assert!(same_ends(ends(&r.curves[0]), Vec3::new(2.5, 5.0, 0.0), Vec3::new(37.5, 5.0, 0.0), 1e-4), "{r:?}");
    assert!((length(&r.curves[0]) - 35.0).abs() < 2e-4);
}

#[test]
fn offset_of_a_curve_lying_on_the_face_goes_to_the_picked_side() {
    let body = plane_strip();
    let line = line([20.0, 0.0, 0.0], [20.0, 0.0, 30.0]);
    for (toward, x) in [(Vec3::new(35.0, 0.0, 15.0), 32.5), (Vec3::new(5.0, 0.0, 15.0), 7.5)] {
        let r = offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&line)), 12.5, toward, TOL).unwrap();
        assert!(points(&r.curves[0], 16).iter().all(|p| (p.x - x).abs() < 1e-9), "{r:?}");
        assert!((length(&r.curves[0]) - 30.0).abs() < 1e-9);
    }
}

/// Flip ([`offset_on_face_to`]): the same side point, the other side of the curve; from an edge
/// the offset goes into the face only, so Flip is refused there.
#[test]
fn a_flipped_offset_of_a_curve_goes_to_the_other_side_of_the_side_point() {
    let body = plane_strip();
    let line = line([20.0, 0.0, 0.0], [20.0, 0.0, 30.0]);
    // The line x = 20 by 12.5: toward x = 35 is x = 32.5, flipped x = 7.5; toward x = 5 flipped is 32.5.
    for (toward, x) in [(Vec3::new(35.0, 0.0, 15.0), 7.5), (Vec3::new(5.0, 0.0, 15.0), 32.5)] {
        let r = crate::offset_curve::offset_on_face_to(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&line)), 12.5, toward, TOL, true).unwrap();
        assert!(points(&r.curves[0], 16).iter().all(|p| (p.x - x).abs() < 1e-9), "{r:?}");
        assert!((length(&r.curves[0]) - 30.0).abs() < 1e-9);
    }
    // Not flipped, it is offset_on_face.
    let toward = Vec3::new(35.0, 0.0, 15.0);
    let r = crate::offset_curve::offset_on_face_to(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&line)), 12.5, toward, TOL, false).unwrap();
    assert_eq!(r, offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&line)), 12.5, toward, TOL).unwrap());
    let e = crate::offset_curve::offset_on_face_to(&body, 0, OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0)), 10.0, toward, TOL, true).unwrap_err();
    assert!(e.to_string().contains("always goes into the face"), "{e}");
}

/// The side a point picks comes back named by the curve's direction, and asked for by that name
/// the offset stays on it wherever the curve goes (#37146): the line x = 20 up z on the sheet
/// y = 0, 5 toward x = 25, is x = 25; the line x = 30, past that point, 5 to the same side is
/// x = 35, where the point itself would give x = 25. Flip goes to the other side of it.
#[test]
fn a_named_side_stays_when_the_curve_moves_past_the_point() {
    use crate::offset_curve::{CurveSide, OffsetToward, offset_on_face_to};
    let body = plane_strip();
    let line = |x: f64| [line([x, 0.0, 0.0], [x, 0.0, 30.0])];
    let at = |x: f64, toward: OffsetToward, flip: bool| {
        let r = offset_on_face_to(&body, 0, OffsetFrom::Curves(&line(x)), 5.0, toward, TOL, flip).unwrap();
        let p = points(&r.curves[0], 16);
        assert!(p.iter().all(|q| (q.x - p[0].x).abs() < 1e-9), "{r:?}");
        (p[0].x, r.side)
    };
    let near = |x: f64, want: f64| assert!((x - want).abs() < 1e-9, "{x} is not {want}");
    let point = OffsetToward::Point(Vec3::new(25.0, 0.0, 15.0));
    let (x, side) = at(20.0, point, false);
    near(x, 25.0);
    let side = side.unwrap();
    let other = if side == CurveSide::Left { CurveSide::Right } else { CurveSide::Left };
    assert_eq!(at(30.0, point, false).1, Some(other), "the line has passed the point");
    near(at(30.0, point, false).0, 25.0);
    for (toward, flip, x) in [(side, false, 35.0), (side, true, 25.0), (other, false, 25.0), (other, true, 35.0)] {
        let (got, reported) = at(30.0, OffsetToward::Side(toward), flip);
        near(got, x);
        assert_eq!(reported, Some(toward), "the side asked for, before the flip");
    }
    // With the point on the line itself the named side still stands; the point alone is refused.
    near(at(25.0, OffsetToward::Side(side), false).0, 30.0);
    assert!(offset_on_face_to(&body, 0, OffsetFrom::Curves(&line(25.0)), 5.0, point, TOL, false).is_err());
    let edge = offset_on_face_to(&body, 0, OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0)), 5.0, point, TOL, false).unwrap();
    assert_eq!(edge.side, None, "an edge's offset goes into the face, whatever the point");
}

/// A strip 128 × 0.2 whose top edge is split at x = 2: the point (2, 0) on the bottom edge is
/// 0.2 from the split's vertex but on the bottom edge itself, so the bottom edge is the source.
/// Offset 0.05 into the strip: the line y = 0.05, 128 long (not y = 0.15 from the top piece).
#[test]
fn the_edge_picked_is_the_one_the_point_lies_on_not_a_near_vertex() {
    let outer = Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(128.0, 0.0), Vec2::new(128.0, 0.2), Vec2::new(2.0, 0.2), Vec2::new(0.0, 0.2)]);
    let body = patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(2.0, 0.0, 0.0)), 0.05, Vec3::new(64.0, 0.1, 0.0), TOL).unwrap();
    assert_eq!(r.curves.len(), 1, "{r:?}");
    assert!(points(&r.curves[0], 64).iter().all(|p| (p.y - 0.05).abs() < 1e-9 && p.z.abs() < 1e-9), "{r:?}");
    assert!((length(&r.curves[0]) - 128.0).abs() < 1e-6, "{}", length(&r.curves[0]));
    // The edge's point the link keeps: the pick itself, on the bottom edge.
    assert!(r.edge_at.is_some_and(|p| p.dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-9), "{:?}", r.edge_at);
}

/// The side of a curve is the side the point is on however near it: on the strip the line
/// x = 20 by 12.5 toward a point 0.01 to its right is the line x = 32.5.
#[test]
fn a_side_point_near_the_curve_still_picks_its_side() {
    let body = plane_strip();
    let line = line([20.0, 0.0, 0.0], [20.0, 0.0, 30.0]);
    for (toward, x) in [(Vec3::new(20.01, 0.0, 15.0), 32.5), (Vec3::new(19.99, 0.0, 15.0), 7.5)] {
        let r = offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&line)), 12.5, toward, TOL).unwrap();
        assert!(points(&r.curves[0], 16).iter().all(|p| (p.x - x).abs() < 1e-9), "{toward:?} {r:?}");
    }
}

/// A plate 1000 × 20 with a notch over x in [495, 505] down to y = 0.1, above the bottom edge's
/// middle: the bottom edge by 5 is the line y = 5 cut by the notch, x in [0, 495] and [505, 1000]
/// (990 long), not refused for want of room at the edge's middle.
#[test]
fn an_edge_with_a_notch_at_its_middle_offsets_either_side_of_it() {
    let outer = Loop2::polygon(&[
        Vec2::new(0.0, 0.0),
        Vec2::new(1000.0, 0.0),
        Vec2::new(1000.0, 20.0),
        Vec2::new(505.0, 20.0),
        Vec2::new(505.0, 0.1),
        Vec2::new(495.0, 0.1),
        Vec2::new(495.0, 20.0),
        Vec2::new(0.0, 20.0),
    ]);
    let body = patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap();
    let r = offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(500.0, 0.0, 0.0)), 5.0, Vec3::new(200.0, 10.0, 0.0), TOL).unwrap();
    assert!(r.clipped, "{r:?}");
    assert_eq!(r.curves.len(), 2, "{r:?}");
    for c in &r.curves {
        assert!(points(c, 64).iter().all(|p| (p.y - 5.0).abs() < 1e-9 && !(495.0 + 1e-2..505.0 - 1e-2).contains(&p.x)), "{c:?}");
    }
    let total: f64 = r.curves.iter().map(length).sum();
    assert!((total - 990.0).abs() < 1e-2, "{total}");
}

/// The recovery probes of a partly leaving offset end on the range's own ends: over [-0.1, 0.2]
/// `a + (b - a) * 32 / 32` is 0.20000000000000004, past a spline's interval.
#[test]
fn the_last_recovery_probe_is_the_ranges_own_end() {
    use crate::offset_curve::probe;
    assert_eq!(-0.1 + (0.2 - -0.1) * 32.0 / 32.0, 0.200_000_000_000_000_04);
    assert_eq!(probe([-0.1, 0.2], 0), -0.1);
    assert_eq!(probe([-0.1, 0.2], 32), 0.2);
    assert_eq!(probe([0.0, 1.0], 16), 0.5);
}

#[test]
fn offset_curve_refusals() {
    let body = plane_strip();
    let inside = Vec3::new(20.0, 0.0, 15.0);
    let edge = OffsetFrom::Edge(Vec3::new(0.0, 0.0, 15.0));
    let msg = |r: Result<FaceOffset>| r.unwrap_err().to_string();
    // The strip is 40 wide: 50 leaves it everywhere.
    assert!(msg(offset_on_face(&body, 0, edge, 50.0, inside, TOL)).contains("runs off the face everywhere"));
    assert!(msg(offset_on_face(&body, 0, edge, 0.0, inside, TOL)).contains("positive"));
    assert!(msg(offset_on_face(&body, 0, edge, -1.0, inside, TOL)).contains("positive"));
    assert!(msg(offset_on_face(&body, 0, edge, 5.0, inside, 0.0)).contains("tolerance"));
    assert!(msg(offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(20.0, 9.0, 15.0)), 5.0, inside, TOL)).contains("not on an edge"));
    let off = line([20.0, 3.0, 0.0], [20.0, 3.0, 30.0]);
    assert!(msg(offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&off)), 5.0, inside, TOL)).contains("not on the face"));
    let on = line([20.0, 0.0, 0.0], [20.0, 0.0, 30.0]);
    assert!(
        msg(offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&on)), 5.0, Vec3::new(20.0, 0.0, 3.0), TOL))
            .contains("lies on the curve")
    );
    assert!(msg(offset_on_face(&body, 0, OffsetFrom::Curves(&[]), 5.0, inside, TOL)).contains("no curve"));
    assert!(offset_on_face(&body, 7, edge, 5.0, inside, TOL).is_err());
}

#[test]
fn a_slanted_line_between_opposite_edges_offsets_on_either_side() {
    let body = extrude_sheet(&Plane::XY, &[vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(50.0, 0.0) }]], 0.0, 40.0).unwrap();
    let slanted = line([0.0, 0.0, 10.0], [50.0, 0.0, 30.0]);
    let from = OffsetFrom::Curves(std::slice::from_ref(&slanted));
    // The last two picks project into the first 1% of the line and onto its start, respectively.
    for (x, z, side) in [(25.0, 25.0, 1.0), (25.0, 15.0, -1.0), (0.0, 11.0, 1.0), (0.0, 9.0, -1.0)] {
        let r = offset_on_face(&body, 0, from, 2.0, Vec3::new(x, 0.0, z), TOL).unwrap();
        assert_eq!(r.curves.len(), 1);
        assert!(r.clipped && r.deviation <= TOL);
        // The source line has equation 5z - 2x - 50 = 0.
        let norm = 29.0_f64.sqrt();
        for p in points(&r.curves[0], 16) {
            assert!(((5.0 * p.z - 2.0 * p.x - 50.0) / norm - side * 2.0).abs() < TOL, "{p:?}");
            assert!(p.y.abs() < TOL && (-TOL..=50.0 + TOL).contains(&p.x));
        }
        // The shift in x is 4/√29. Clipping removes (4/√29)/(5/√29) mm at one end.
        let (a, b) = ends(&r.curves[0]);
        assert!((a.dist(b) - (10.0 * norm - 0.8)).abs() < 2.0 * TOL);
    }
    assert!(offset_on_face(&body, 0, from, 2.0, Vec3::new(25.0, 0.0, 20.0), TOL).unwrap_err().to_string().contains("lies on the curve"));

    // Steep slanted line where an endpoint-projected pick has tiny perpendicular separation
    // relative to tangential distance past the start: total distance to the probe can grow
    // even on the picked side, so signed transverse projection must still choose the right side.
    let narrow = extrude_sheet(&Plane::XY, &[vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(1.0, 0.0) }]], 0.0, 40.0).unwrap();
    let steep = line([0.0, 0.0, 10.0], [1.0, 0.0, 30.0]);
    let steep_from = OffsetFrom::Curves(std::slice::from_ref(&steep));
    let r = offset_on_face(&narrow, 0, steep_from, 0.1, Vec3::new(0.0, 0.0, 9.9), TOL).unwrap();
    assert_eq!(r.curves.len(), 1);
    let steep_norm = 401.0_f64.sqrt();
    // Pick (0, 0, 9.9) lies on the side 20x - z + 10 > 0 (since 20*0 - 9.9 + 10 = +0.1 > 0).
    for p in points(&r.curves[0], 8) {
        assert!(((20.0 * p.x - p.z + 10.0) / steep_norm - 0.1).abs() < TOL, "{p:?}");
    }
}

/// A curve with a corner: along z = 10 from x = 5 to 20, then falling 1 in 10 to x = 35. Its true
/// offset by 5 upwards is two lines, 5 square from each leg, whose ends at the corner lie
/// 2 · 5 · sin(θ/2) = 0.4981 apart, θ = atan(1/10). No one curve follows that, so scx's halving of
/// the spans at the corner runs to its limit, and the offset it gives is off by the distance it
/// says, checked here against the two lines. Asked within 0.01 that is refused, naming the
/// distance; asked within more than it, it is given. (APP-228: it was given either way.)
#[test]
fn an_offset_that_does_not_reach_its_tolerance_is_refused_with_how_far_off_it_is() {
    let body = plane_strip();
    let points = [[5.0, 0.0, 10.0], [20.0, 0.0, 10.0], [35.0, 0.0, 8.5]];
    let knots = scx_nurbs::KnotVector::new(1, vec![0.0, 0.0, 0.5, 1.0, 1.0]).unwrap();
    let bent = (Curve::Nurbs(std::sync::Arc::new(scx_nurbs::NurbsCurve::<3>::new(knots, points.to_vec(), None).unwrap())), [0.0, 1.0]);
    let from = OffsetFrom::Curves(std::slice::from_ref(&bent));
    let up = Vec3::new(20.0, 0.0, 20.0);
    let theta = 0.1f64.det_atan2(1.0);
    let gap = 10.0 * (0.5 * theta).det_sin();
    assert!((gap - 0.4981).abs() < 1e-4, "{gap}");

    // Within 1 mm it is given: it says how far off it is, no more than the gap and rounding.
    let r = offset_on_face(&body, 0, from, 5.0, up, 1.0).unwrap();
    assert_eq!(r.curves.len(), 1, "{r:?}");
    // How far it really is from the true offset of the same parameter, by hand.
    let off = |c: &(Curve, [f64; 2])| {
        (0..=20_000)
            .map(|k| k as f64 / 20_000.0)
            .filter(|t| *t != 0.5)
            .map(|t| {
                let want = if t < 0.5 {
                    Vec3::new(5.0 + 30.0 * t, 0.0, 15.0)
                } else {
                    let s = 2.0 * t - 1.0;
                    Vec3::new(20.0 + 15.0 * s + 5.0 * theta.det_sin(), 0.0, 10.0 - 1.5 * s + 5.0 * theta.det_cos())
                };
                Vec3::from(c.0.point(t).to_array()).dist(want)
            })
            .fold(0.0, f64::max)
    };
    assert!(off(&r.curves[0]) > 0.1, "{}", off(&r.curves[0]));

    // Within 0.01 it can't be: the refusal says how far off the best curve still is, which is at
    // least a quarter of the gap and at most the gap and a half.
    let e = offset_on_face(&body, 0, from, 5.0, up, 0.01).unwrap_err().to_string();
    let reached: f64 = e.split("up to ").nth(1).and_then(|s| s.split(' ').next()).and_then(|s| s.parse().ok()).unwrap_or_else(|| panic!("{e}"));
    assert!((0.25 * gap..1.5 * gap).contains(&reached), "{reached} against a gap of {gap}: {e}");
    assert!(e.contains("past the tolerance of 0.01 mm"), "{e}");
    // Just above what was reached it is given again, off by what it says.
    let r = offset_on_face(&body, 0, from, 5.0, up, 1.001 * reached).unwrap();
    assert!(r.deviation <= 1.001 * reached, "{r:?}");

    // The leg before the corner alone is a line, exact within any tolerance.
    // (Its own line, not a range of the bent curve that ends at the corner: there scx reads the
    // direction of the leg after it.)
    let leg = line([5.0, 0.0, 10.0], [20.0, 0.0, 10.0]);
    let r = offset_on_face(&body, 0, OffsetFrom::Curves(std::slice::from_ref(&leg)), 5.0, up, TOL).unwrap();
    assert!(self::points(&r.curves[0], 16).iter().all(|p| (p.z - 15.0).abs() < 1e-9), "{r:?}");
}

/// A smooth curve no offset of 1025 stations reaches: a disc's rim of radius 100, offset 10
/// inwards, is the circle of radius 90. A cubic between stations 2π/1024 apart strays from it by
/// about 90 · (2π/1024)⁴ / 384 = 3.3e-10 mm, so within 1e-10 it is refused, and within 1e-7 given.
#[test]
fn a_smooth_offset_asked_finer_than_its_stations_reach_is_refused() {
    let body = patch_region(&Plane::XY, &Region2 { outer: Loop2::circle(Vec2::ZERO, 100.0), holes: vec![] }).unwrap();
    let ask = |tolerance: f64| offset_on_face(&body, 0, OffsetFrom::Edge(Vec3::new(100.0, 0.0, 0.0)), 10.0, Vec3::ZERO, tolerance);
    let r = ask(1e-7).unwrap();
    assert!(r.deviation <= 1e-7, "{r:?}");
    for c in &r.curves {
        assert!(points(c, 4000).iter().all(|p| (p.x.det_hypot(p.y) - 90.0).abs() <= 1.5e-7 && p.z.abs() < 1e-9));
    }
    let e = ask(1e-10).unwrap_err().to_string();
    assert!(e.contains("mm from the true offset, past the tolerance of 0.0000000001 mm"), "{e}");
}

/// Where the left of a curve is on each kind of face (behaviour decision 297): seen along the curve
/// with the face's front up, `front x direction`, whichever way the face's surface runs. Radius 10 and
/// 4 mm along the wall are 0.4 rad about its axis.
///
/// The source is the line up z at (10, 0). On a post the front is +x there, so left is -y, the turn by
/// -0.4 rad; on the wall of a hole it is -x, and left is +y. On a sheet it is the way the sheet faces.
#[test]
fn the_left_of_a_curve_is_seen_from_the_face_s_front() {
    use crate::offset_curve::{CurveSide, OffsetToward, offset_on_face_to};
    let post = cylinder(Vec3::ZERO, Vec3::Z, 10.0, 20.0).unwrap();
    let block = cylinder(Vec3::ZERO, Vec3::Z, 30.0, 20.0).unwrap();
    let bored = boolean(&block, &post, BoolOp::Cut).unwrap().unwrap();
    // Mirrored in the plane y = 0, each is its own image; its faces still face out.
    let mirrored = |b: &Body| transform_matrix(b, [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]).unwrap();
    let whole = vec![Loop2::circle(Vec2::ZERO, 10.0).segs];
    let tube = extrude_sheet(&Plane::XY, &whole, 0.0, 20.0).unwrap();
    let turned = crate::surfaces::reverse_faces(&tube, &[]).unwrap();
    let source = [line([10.0, 0.0, 0.0], [10.0, 0.0, 20.0])];
    let at = |turn: f64| Vec3::new(10.0 * turn.det_cos(), 10.0 * turn.det_sin(), 10.0);
    for (what, body, outward) in [
        ("a post", &post, true),
        ("a post mirrored", &mirrored(&post), true),
        ("a hole", &bored, false),
        ("a hole mirrored", &mirrored(&bored), false),
        ("a tube", &tube, true),
        ("a tube turned over", &turned, false),
    ] {
        let face = body.nearest_face(at(2.0)).unwrap().1;
        let normal = body.face_normal_at(face, at(2.0)).unwrap().unwrap();
        assert_eq!(normal.dot(Vec3::new(2f64.det_cos(), 2f64.det_sin(), 0.0)) > 0.0, outward, "{what}: which way it faces");
        let go = |toward: OffsetToward, flip: bool| {
            let r = offset_on_face_to(body, face, OffsetFrom::Curves(&source), 4.0, toward, TOL, flip)
                .unwrap_or_else(|e| panic!("{what}, {toward:?}: {e}"));
            assert!(!r.clipped && r.curves.len() == 1, "{what}, {toward:?}: {r:?}");
            assert!((length(&r.curves[0]) - 20.0).abs() < 1e-6, "{what}, {toward:?}");
            let p = points(&r.curves[0], 8)[4];
            (p.y.det_atan2(p.x), (p.x.det_hypot(p.y) - 10.0).abs() < 1e-6, r.side)
        };
        let left = if outward { -0.4 } else { 0.4 };
        for (side, turn) in [(CurveSide::Left, left), (CurveSide::Right, -left)] {
            for (flip, turn) in [(false, turn), (true, -turn)] {
                let (got, on, reported) = go(OffsetToward::Side(side), flip);
                assert!((got - turn).abs() < 1e-6 && on, "{what}, {side:?}, flip {flip}: at {got}, not {turn} rad");
                assert_eq!(reported, Some(side), "{what}: the side asked for");
            }
            // The point on that side gives the same line, and the same side back.
            let (got, _, reported) = go(OffsetToward::Point(at(0.6 * turn.signum())), false);
            assert!((got - turn).abs() < 1e-6, "{what}, a point at {turn}: at {got}");
            assert_eq!(reported, Some(side), "{what}: the side the point is on");
        }
    }
}

/// From an edge the offset goes into the face, whichever way the face's front looks: from the lower
/// rim of a hole of radius 10, 4 up its wall, the circle at z = 4, and from its upper rim z = 16.
#[test]
fn an_offset_from_the_rim_of_a_hole_goes_up_its_wall() {
    let block = cylinder(Vec3::ZERO, Vec3::Z, 30.0, 20.0).unwrap();
    let post = cylinder(Vec3::ZERO, Vec3::Z, 10.0, 20.0).unwrap();
    let bored = boolean(&block, &post, BoolOp::Cut).unwrap().unwrap();
    let face = bored.nearest_face(Vec3::new(0.0, 10.0, 10.0)).unwrap().1;
    for (rim, z) in [(0.0, 4.0), (20.0, 16.0)] {
        let r = offset_on_face(&bored, face, OffsetFrom::Edge(Vec3::new(10.0, 0.0, rim)), 4.0, Vec3::new(0.0, 10.0, 10.0), TOL).unwrap();
        assert!(r.curves.iter().all(|c| points(c, 32).iter().all(|p| (p.z - z).abs() < 1e-6 && (p.x.det_hypot(p.y) - 10.0).abs() < 1e-6)), "{r:?}");
        assert!((r.curves.iter().map(length).sum::<f64>() - TAU * 10.0).abs() < 1e-3);
        assert_eq!(r.side, None);
    }
}

/// The left on a conical bore: the cone widens from r = 10 at z = 0 to r = 25 at z = 20, so its slant
/// is 25 long and its half angle a has sin a = 0.6. Unrolled about the apex (z = -40/3) the ruling at
/// angle 0 runs from s = 10/0.6 to 25/0.6. The point 4 square to it at s lies hypot(s, 4) from the
/// apex and atan(4/s) round it, which is atan(4/s)/0.6 about the axis. The front looks at the axis, so
/// left is +y, as in a hole.
#[test]
fn the_left_of_a_ruling_in_a_conical_bore_is_seen_from_its_front() {
    use crate::offset_curve::{CurveSide, OffsetToward, offset_on_face_to};
    // The second axis of XZ is -Z.
    let ring = [Vec2::new(10.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, -20.0), Vec2::new(25.0, -20.0)];
    let ring = Region2 { outer: Loop2::polygon(&ring), holes: vec![] };
    let bored = revolve(&Plane::XZ, &[ring], Vec2::ZERO, Vec2::Y, TAU).unwrap().pop().unwrap();
    let face = bored.nearest_face(Vec3::new(-17.5, 0.0, 10.0)).unwrap().1;
    let source = [line([10.0, 0.0, 0.0], [25.0, 0.0, 20.0])];
    for (side, sign) in [(CurveSide::Left, 1.0), (CurveSide::Right, -1.0)] {
        let r = offset_on_face_to(&bored, face, OffsetFrom::Curves(&source), 4.0, OffsetToward::Side(side), TOL, false).unwrap();
        assert_eq!(r.side, Some(side));
        for p in r.curves.iter().flat_map(|c| points(c, 16)) {
            // From the apex along the slant, of which 0.8 is height.
            let slant = (p.z + 40.0 / 3.0) / 0.8;
            let s = (slant * slant - 16.0).sqrt();
            let turn = sign * (4.0 / s).det_atan() / 0.6;
            let want = Vec3::new(0.6 * slant * turn.det_cos(), 0.6 * slant * turn.det_sin(), p.z);
            assert!(p.dist(want) < 2.0 * TOL, "{side:?}: {p:?}, not {want:?}");
        }
    }
}

/// An offset runs across the seam of a tube as on a post (APP-244): the wall of a circle of radius 10
/// extruded as a sheet, whose seam is at angle 0. From the line at `from` rad, 4 mm to either side is
/// 0.4 rad on, with the seam between, on the source or on the offset; and round the tube at height z a
/// circle's offset is whole.
#[test]
fn an_offset_runs_across_the_seam_of_a_tube() {
    let tube = extrude_sheet(&Plane::XY, &[Loop2::circle(Vec2::ZERO, 10.0).segs], 0.0, 20.0).unwrap();
    let at = |turn: f64, z: f64| Vec3::new(10.0 * turn.det_cos(), 10.0 * turn.det_sin(), z);
    for from in [0.0, 0.1, 0.39, 0.4, -0.1, -0.39, 3.0] {
        for sign in [1.0, -1.0] {
            let (a, b) = (at(from, 0.0), at(from, 20.0));
            let source = [line([a.x, a.y, a.z], [b.x, b.y, b.z])];
            let r = offset_on_face(&tube, 0, OffsetFrom::Curves(&source), 4.0, at(from + 0.6 * sign, 10.0), TOL)
                .unwrap_or_else(|e| panic!("from {from} to {sign}: {e}"));
            assert!(!r.clipped && r.curves.len() == 1, "from {from} to {sign}: {r:?}");
            let want = from + 0.4 * sign;
            assert!(points(&r.curves[0], 8).iter().all(|p| p.dist(at(want, p.z)) < 1e-6), "from {from} to {sign}: {r:?}");
            assert!((length(&r.curves[0]) - 20.0).abs() < 1e-6);
        }
    }
}

/// How a side solidcore saved reads (behaviour decision 297), measured with 0.78.0: on a face that closes on
/// itself it went by the surface's normal, so the side is the other one where the front is against it. A
/// hollow that a bore opens has a rim, and goes by the front like every other face; so does a hole's wall.
#[test]
fn a_side_solidcore_saved_is_swapped_only_on_a_closed_face_against_its_surface() {
    use crate::SolidcoreSide::{AsSaved, Other, Unknown};
    let block = box_solid(Vec3::new(-30.0, -30.0, -30.0), Vec3::new(30.0, 30.0, 30.0)).unwrap();
    let ball = sphere(Vec3::ZERO, 10.0).unwrap();
    let ring = torus(Vec3::ZERO, 20.0, 6.0).unwrap();
    let mirrored = |b: &Body| transform_matrix(b, [[-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]).unwrap();
    let cut = |a: &Body, b: &Body| boolean(a, b, BoolOp::Cut).unwrap().unwrap();
    let bore = cylinder(Vec3::ZERO, Vec3::Z, 4.0, 60.0).unwrap();
    for (what, whole, x) in [("ball", &ball, 10.0), ("ring", &ring, 26.0)] {
        let hollow = cut(&block, whole);
        let sheet = as_surface(whole).unwrap();
        for (kind, body, want) in [
            ("plain", whole.clone(), AsSaved),
            ("mirrored", mirrored(whole), Other),
            ("hollow", hollow.clone(), Other),
            ("mirrored hollow", mirrored(&hollow), AsSaved),
            ("sheet", sheet.clone(), AsSaved),
            ("sheet turned over", crate::surfaces::reverse_faces(&sheet, &[]).unwrap(), Unknown),
        ] {
            let face = body.nearest_face(Vec3::new(x, 0.0, 0.0)).unwrap().1;
            assert_eq!(crate::solidcore_side(&body, face).unwrap(), want, "{what}, {kind}");
        }
    }
    for (what, body, at) in [
        ("a hollow ball with a bore", cut(&cut(&block, &ball), &bore), Vec3::new(10.0, 0.0, 0.0)),
        ("a bore", cut(&block, &bore), Vec3::new(4.0, 0.0, 15.0)),
    ] {
        let face = body.nearest_face(at).unwrap().1;
        assert_eq!(body.face_sense(face), Some(false), "{what}");
        assert_eq!(crate::solidcore_side(&body, face).unwrap(), AsSaved, "{what}");
    }
}
