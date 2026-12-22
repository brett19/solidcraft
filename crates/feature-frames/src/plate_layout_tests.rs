//! The plate layout maths' tests ([`super`]): analytic values for each function, and
//! degenerate input (a NaN or zero direction, an empty loop, a zero radius) that returns without
//! panicking.

use std::f64::consts::{PI, TAU};

use super::*;
use solidcraft_values::{Plane, Seg2, Vec2, Vec3};

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

const NAN: Vec2 = Vec2::new(f64::NAN, f64::NAN);

#[test]
fn meet_of_two_lines() {
    assert_eq!(lines_meet(v(0.0, 0.0), v(1.0, 0.0), v(5.0, -3.0), v(0.0, 1.0)), Some(v(5.0, 0.0)));
    assert_eq!(lines_meet(v(0.0, 0.0), v(1.0, 0.0), v(5.0, -3.0), v(-1.0, 0.0)), None);
    assert_eq!(lines_meet(v(0.0, 0.0), NAN, v(5.0, -3.0), v(0.0, 1.0)), None);
    assert_eq!(lines_meet(v(0.0, 0.0), v(0.0, 0.0), v(5.0, -3.0), v(0.0, 1.0)), None);
}

/// The plane through (1, 2, 3) tilted 30° about x: x = (1, 0, 0), y = (0, cos 30°, sin 30°).
fn tilted() -> Plane {
    let (s, c) = (0.5, 0.75f64.sqrt());
    Plane { origin: Vec3::new(1.0, 2.0, 3.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, c, s) }
}

/// The plane z = 50, x = (1, 0, 0), y = (0, 1, 0).
fn at_50() -> Plane {
    Plane { origin: Vec3::new(0.0, 0.0, 50.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 1.0, 0.0) }
}

/// `q` through `m` as a column-major map with the translation in `m[3]`.
fn apply(m: &[[f64; 4]; 4], q: Vec3) -> Vec3 {
    let r = |i: usize| m[0][i] * q.x + m[1][i] * q.y + m[2][i] * q.z + m[3][i];
    Vec3::new(r(0), r(1), r(2))
}

#[test]
fn plane_point_and_to_local_round_trip_on_a_tilted_plane() {
    let p = tilted();
    let (s, c) = (0.5, 0.75f64.sqrt());
    let q = plane_point(&p, v(4.0, 6.0), 0.0);
    assert!(q.distance(Vec3::new(5.0, 2.0 + 6.0 * c, 3.0 + 6.0 * s)) < 1e-12, "{q:?}");
    assert!(p.to_local(q).distance(v(4.0, 6.0)) < 1e-12);
    // 7 along the normal x × y = (0, -sin 30°, cos 30°): the same point in the plane, 7 above it.
    let up = plane_point(&p, v(4.0, 6.0), 7.0);
    assert!((up - q).distance(Vec3::new(0.0, -7.0 * s, 7.0 * c)) < 1e-12, "{up:?}");
    assert!(p.to_local(up).distance(v(4.0, 6.0)) < 1e-12);
    assert!((p.height(up) - 7.0).abs() < 1e-12);
    // Degenerate: a NaN point stays NaN, without panicking.
    assert!(plane_point(&p, v(f64::NAN, 0.0), 0.0).x.is_nan());
}

#[test]
fn plane_is_orthonormal_wants_unit_square_finite_axes() {
    assert!(plane_is_orthonormal(&tilted()));
    assert!(plane_is_orthonormal(&at_50()));
    let skew = Plane { y: Vec3::new(1.0, 0.0, 0.0), ..at_50() };
    let long = Plane { x: Vec3::new(2.0, 0.0, 0.0), ..at_50() };
    let nan = Plane { origin: Vec3::new(f64::NAN, 0.0, 0.0), ..at_50() };
    let zero = Plane { x: Vec3::ZERO, ..at_50() };
    for p in [skew, long, nan, zero] {
        assert!(!plane_is_orthonormal(&p), "{p:?}");
    }
}

#[test]
fn line_in_plane_gives_ends_and_direction() {
    let p = at_50();
    let (a, b, u) = line_in_plane(&p, Vec3::new(0.0, 0.0, 0.0), Vec3::new(300.0, 300.0, 0.0), 1e-6).unwrap();
    let c = std::f64::consts::FRAC_1_SQRT_2;
    assert_eq!((a, b), (v(0.0, 0.0), v(300.0, 300.0)));
    assert!(u.distance(v(c, c)) < 1e-15, "{u:?}");
    // On the tilted plane: the ends' coordinates in it.
    let t = tilted();
    let (pa, pb) = (plane_point(&t, v(-3.0, 1.0), 0.0), plane_point(&t, v(5.0, 1.0), 0.0));
    let (a, b, u) = line_in_plane(&t, pa, pb, 1e-6).unwrap();
    assert!(a.distance(v(-3.0, 1.0)) < 1e-12 && b.distance(v(5.0, 1.0)) < 1e-12);
    assert!(u.distance(v(1.0, 0.0)) < 1e-15, "{u:?}");
    // A vertical line, one rising 1 in 300, no length, and degenerate ends.
    let up = line_in_plane(&p, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 1e-6);
    assert_eq!(up, Err(LineInPlane::NotParallel));
    let rising = line_in_plane(&p, Vec3::ZERO, Vec3::new(300.0, 0.0, 1.0), 1e-6);
    assert_eq!(rising, Err(LineInPlane::NotParallel));
    let dot = Vec3::new(1.0, 2.0, 3.0);
    assert_eq!(line_in_plane(&p, dot, dot, 1e-6), Err(LineInPlane::NoLength));
    let nan = Vec3::new(f64::NAN, 0.0, 0.0);
    assert_eq!(line_in_plane(&p, nan, dot, 1e-6), Err(LineInPlane::NoLength));
}

#[test]
fn line_at_origin_tells_through_from_start_and_end() {
    let x = v(1.0, 0.0);
    assert_eq!(line_at_origin(v(-5.0, 0.0), v(5.0, 0.0), x, 0.5), Some((x, true)));
    assert_eq!(line_at_origin(v(0.2, 0.0), v(5.0, 0.0), x, 0.5), Some((x, false)));
    assert_eq!(line_at_origin(v(-5.0, 0.0), v(-0.2, 0.0), x, 0.5), Some((-x, false)));
    // Through but only 0.3 past one end: an end at it.
    assert_eq!(line_at_origin(v(-0.3, 0.0), v(5.0, 0.0), x, 0.5), Some((x, false)));
    // 1 beside the origin, ending 1 short of it, and degenerate input.
    assert_eq!(line_at_origin(v(-5.0, 1.0), v(5.0, 1.0), x, 0.5), None);
    assert_eq!(line_at_origin(v(1.0, 0.0), v(5.0, 0.0), x, 0.5), None);
    assert_eq!(line_at_origin(v(f64::NAN, 0.0), v(5.0, 0.0), x, 0.5), None);
    assert_eq!(line_at_origin(v(-5.0, 0.0), v(5.0, 0.0), v(f64::NAN, 0.0), 0.5), None);
    // A start at the origin with a far end not finite: none, not a branch.
    assert_eq!(line_at_origin(v(0.0, 0.0), v(f64::NAN, 0.0), x, 0.5), None);
    assert_eq!(line_at_origin(v(0.0, 0.0), v(5.0, 0.0), x, f64::NAN), None);
}

#[test]
fn member_frame_maps_the_world_into_the_member() {
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let m = member_frame(&at_50(), v(c, c));
    let q = apply(&m, Vec3::new(300.0 * c, 300.0 * c, 50.0));
    assert!(q.distance(Vec3::new(300.0, 0.0, 0.0)) < 1e-9, "{q:?}");
    // Its y is the left normal in the plane, its z the plane's normal.
    let q = apply(&m, Vec3::new(-c, c, 51.0));
    assert!(q.distance(Vec3::new(0.0, 1.0, 1.0)) < 1e-12, "{q:?}");
    // Degenerate: a NaN direction gives NaN entries, without panicking.
    assert!(member_frame(&at_50(), v(f64::NAN, 0.0))[0][0].is_nan());
}

#[test]
fn lifted_moves_a_plane_along_its_normal() {
    let up = lifted(&at_50(), 10.0);
    assert_eq!(up.origin, Vec3::new(0.0, 0.0, 60.0));
    assert_eq!((up.x, up.y), (at_50().x, at_50().y));
    // x × y = (0, -1, 0) on this wall.
    let wall = Plane { y: Vec3::new(0.0, 0.0, 1.0), ..at_50() };
    assert!(lifted(&wall, -5.0).origin.distance(Vec3::new(0.0, 5.0, 50.0)) < 1e-12);
    // Degenerate: a NaN height gives a NaN origin, without panicking.
    assert!(lifted(&at_50(), f64::NAN).origin.z.is_nan());
}

#[test]
fn meets_mean_and_lines_pass_near() {
    let x_axis = (v(-5.0, 0.0), v(5.0, 0.0), v(1.0, 0.0));
    let y_axis = (v(0.0, -5.0), v(0.0, 5.0), v(0.0, 1.0));
    assert_eq!(meets_mean(&[x_axis, y_axis]), Some(v(0.0, 0.0)));
    // Three lines meeting pairwise at (0, 0), (0, 3) and (3, 0): the mean of the three.
    let slant = (v(3.0, 0.0), v(0.0, 3.0), v(-1.0, 1.0) / 2f64.sqrt());
    let j = meets_mean(&[x_axis, y_axis, slant]).unwrap();
    assert!(j.distance(v(1.0, 1.0)) < 1e-12, "{j:?}");
    assert!(lines_pass_near(&[x_axis, y_axis], v(0.3, -0.4), 0.5));
    assert!(!lines_pass_near(&[x_axis, y_axis], v(0.6, 0.0), 0.5));
    // Degenerate: parallel lines only, none, and a NaN point.
    let above = (v(-5.0, 1.0), v(5.0, 1.0), v(1.0, 0.0));
    assert_eq!(meets_mean(&[x_axis, above]), None);
    assert_eq!(meets_mean(&[]), None);
    assert!(!lines_pass_near(&[x_axis], v(f64::NAN, 0.0), 0.5));
}

#[test]
fn any_pair_within_checks_every_pair() {
    let ps = [v(0.0, 0.0), v(30.0, 0.0), v(30.0, 22.0)];
    assert!(any_pair_within(&ps, 22.0));
    assert!(!any_pair_within(&ps, 21.9));
    assert!(!any_pair_within(&ps[..1], 1e9));
    // Degenerate: no points, and a NaN one.
    assert!(!any_pair_within(&[], 1.0));
    assert!(!any_pair_within(&[v(f64::NAN, 0.0), v(0.0, 0.0)], 1.0));
}

#[test]
fn circle_loops_are_one_clockwise_arc_each() {
    let ls = circle_loops(&[v(1.0, 2.0), v(-3.0, 4.0)], 11.0);
    assert_eq!(ls.len(), 2);
    for (l, c) in ls.iter().zip([v(1.0, 2.0), v(-3.0, 4.0)]) {
        assert_eq!(l.segs, [Seg2::Arc { center: c, radius: 11.0, start: 0.0, sweep: -TAU }]);
        assert!((l.signed_area() + PI * 121.0).abs() < 1e-9, "{l:?}");
    }
    assert!(circle_loops(&[], 11.0).is_empty());
    // Degenerate: a zero, negative or NaN radius gives no loops.
    for r in [0.0, -1.0, f64::NAN] {
        assert!(circle_loops(&[v(0.0, 0.0)], r).is_empty(), "{r}");
    }
}
