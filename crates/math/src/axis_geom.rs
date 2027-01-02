//! A segment of an axis past what lies along it, turns about an axis, the points of an axis and an
//! edge nearest each other, and the circle a point rides round an axis (main's
//! `cad_geom::axis_geom`).

use solidcraft_values::{Plane, Vec2, Vec3};

use crate::UnitVec3;
use crate::cylinder::towards_axis;
use crate::plane_geom::PlaneGeom as _;
use crate::torus_view::circle_point;
use crate::vec_geom::{Vec2Geom as _, Vec3Geom, span_along};

/// Whether directions `a` and `b` are square to each other: their dot product is within `slack`
/// of zero. For unit directions the dot product is the cosine of the angle between them, so
/// `slack` is about how far from square, in radians, they may be.
#[must_use]
pub fn is_square_to(a: Vec3, b: Vec3, slack: f64) -> bool {
    a.dot(b).abs() <= slack
}

/// Closest points on the infinite axis and the segment from `a` to `b`, in that order.
/// For a parallel segment all its points are equally near, so take the one nearest
/// `on_axis`. A segment of zero length is a point.
#[must_use]
pub fn closest_axis_segment(on_axis: Vec3, axis: UnitVec3, a: Vec3, b: Vec3) -> Option<(Vec3, Vec3)> {
    let edge = b - a;
    let across = edge.cross(axis);
    // Budget one unit roundoff (EPSILON/2) for each endpoint and four for
    // subtraction, axis normalisation and the product. Propagate each coordinate's
    // error separately so a long run along X cannot hide a real step in Y.
    let error = |lo: f64, hi: f64, delta: f64| f64::EPSILON * lo.abs().max(hi.abs()) + 2.0 * f64::EPSILON * delta.abs();
    let x = error(a.x, b.x, edge.x);
    let y = error(a.y, b.y, edge.y);
    let z = error(a.z, b.z, edge.z);
    let parallel = across.x.abs() <= y * axis.z.abs() + z * axis.y.abs()
        && across.y.abs() <= z * axis.x.abs() + x * axis.z.abs()
        && across.z.abs() <= x * axis.y.abs() + y * axis.x.abs();
    let (run, offset) = if parallel {
        (edge, on_axis - a)
    } else {
        // Crossing with the unit axis drops the axial component and turns the
        // rest a quarter turn. Find the nearest point in that view.
        (across, (on_axis - a).cross(axis))
    };
    // The common scale cancels in the ratio. Avoid squaring a very long run.
    let scale = run.x.abs().max(run.y.abs()).max(run.z.abs());
    let direction = if scale == 0.0 { run } else { run / scale };
    let along = offset.dot(direction);
    let span = run.dot(direction);
    if !along.is_finite() || !span.is_finite() {
        return None;
    }
    let q = if along <= 0.0 {
        a
    } else if along >= span {
        b
    } else {
        a.lerp(b, along / span)
    };
    // At an end of a sloping segment the nearest point on the axis moves too.
    let p = on_axis + axis * (q - on_axis).dot(axis);
    (p.is_finite() && q.is_finite()).then_some((p, q))
}

/// The ends of a segment of the axis through `on_axis` along `axis` (any length but zero) that
/// runs past the box `min`..`max` at both ends by the box's diagonal (at least 1). The point of
/// the axis nearest any point of the box lies on it, so whatever is in the box is as near the
/// segment as it is to the whole axis. `None` for an `axis` with no direction.
#[must_use]
pub fn segment_past_box(on_axis: Vec3, axis: Vec3, min: Vec3, max: Vec3) -> Option<(Vec3, Vec3)> {
    let unit = axis.normalized()?;
    let [near, far] = span_along(min, max, on_axis, unit);
    let past = (max - min).len().max(1.0);
    Some((on_axis + unit * (near - past), on_axis + unit * (far + past)))
}

/// Signed turn in radians from one direction to another as viewed along the axis.
/// Reversing the target uses its opposite ray. A direction parallel to the axis
/// has no projection and therefore no turn.
#[must_use]
pub fn projected_turn(axis: Vec3, from: Vec3, to: Vec3, reverse_target: bool) -> Option<f64> {
    let plane = Plane::from_normal(Vec3::ZERO, axis)?;
    let project = |v: Vec3| {
        let v = v.normalized()?;
        Vec2::new(v.dot(plane.x), v.dot(plane.y)).normalized().map(|p| plane.dir_to_world(p))
    };
    let start = project(from)?;
    let end = project(if reverse_target { -to } else { to })?;
    crate::vector::signed_unit_angle(plane.normal().into(), start.into(), end.into())
}

/// The circle a point rides as it turns about an axis: what a handle that sets an angle moves on.
/// `x`, `y` and the axis are square to each other and unit, right-handed in that order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    /// The point of the axis the circle lies round.
    pub centre: Vec3,
    /// The way from the centre to the point.
    pub x: Vec3,
    /// A quarter turn on from `x`.
    pub y: Vec3,
    /// How far from the axis the circle runs.
    pub radius: f64,
}

impl Orbit {
    /// The circle `point` rides about the axis through `on_axis` along `axis` (unit). `None` for a
    /// point on the axis, within [`EPS`](crate::vec_geom::EPS), or one that is not finite.
    #[must_use]
    pub fn of(point: Vec3, on_axis: Vec3, axis: Vec3) -> Option<Orbit> {
        let out = -Vec3::from(towards_axis(point.into(), on_axis.into(), axis.into()));
        let x = out.normalized()?;
        Some(Orbit { centre: point - out, x, y: axis.cross(x), radius: out.len() })
    }

    /// The circle of `radius` about `axis` (unit) round `centre`, from no point in particular.
    #[must_use]
    pub fn round(centre: Vec3, axis: Vec3, radius: f64) -> Option<Orbit> {
        let plane = Plane::from_normal(centre, axis)?;
        Some(Orbit { centre, x: plane.x, y: plane.y, radius })
    }

    /// The point `angle` round the circle, right-handed about the axis.
    #[must_use]
    pub fn at(&self, angle: f64) -> Vec3 {
        circle_point(self.centre, self.x, self.y, self.radius, angle)
    }
}

/// Of the values a whole number of `period`s from `value`, the one nearest `last`. A value read off
/// a circle or a closed curve comes round again each time round; following `last`, it goes on past
/// the point where the round closes instead of jumping back. `value` itself where `period` is not
/// a positive length, or a value is not finite.
#[must_use]
pub fn nearest_turn(value: f64, last: f64, period: f64) -> f64 {
    let near = value + ((last - value) / period).round() * period;
    if period > 0.0 && near.is_finite() { near } else { value }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use std::f64::consts::TAU;

    /// Directions within the slack of square are square; (1, 0, 0) and (1, 1e-6, 0)/|..| are not.
    #[test]
    fn directions_are_square_within_the_slack() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        assert!(is_square_to(x, Vec3::new(0.0, 1.0, 0.0), 0.0));
        assert!(is_square_to(x, Vec3::new(1e-10, 1.0, 0.0), 1e-9));
        assert!(!is_square_to(x, Vec3::new(1e-8, 1.0, 0.0), 1e-9));
        assert!(!is_square_to(x, x, 1e-9));
    }

    #[test]
    fn projected_turn_ignores_axial_components_and_keeps_the_sign() {
        let from = Vec3::new(2.0, 0.0, 3.0);
        let to = Vec3::new(0.0, 4.0, -5.0);
        let quarter = PI / 2.0;
        for (axis, reverse, expected) in [(Vec3::Z, false, quarter), (Vec3::Z, true, -quarter), (-Vec3::Z, false, -quarter)] {
            assert!(projected_turn(axis, from, to, reverse).is_some_and(|a| (a - expected).abs() < 1e-12));
        }
        assert_eq!(projected_turn(Vec3::Z, Vec3::Z, to, false), None);
        assert_eq!(projected_turn(Vec3::Z, from, -Vec3::Z, true), None);
    }

    #[test]
    fn closest_axis_segment_keeps_both_points_level_on_a_slope() {
        // The first edge runs away from the axis, the second passes it halfway.
        let end = Vec3::new(3.0, 4.0, 5.0);
        for (a, b, near) in [(end, Vec3::new(6.0, 8.0, 11.0), end), (Vec3::new(-2.0, 3.0, 1.0), Vec3::new(2.0, 3.0, 9.0), Vec3::new(0.0, 3.0, 5.0))] {
            for (start, stop) in [(a, b), (b, a)] {
                assert_eq!(closest_axis_segment(Vec3::ZERO, UnitVec3::Z, start, stop), Some((Vec3::new(0.0, 0.0, 5.0), near)));
            }
        }
    }

    #[test]
    fn closest_axis_segment_finds_the_middle_of_a_nearly_parallel_edge() {
        let a = Vec3::new(0.0, -1.0, 3.0);
        let b = Vec3::new(1e7, 1.0, 3.0);
        assert_eq!(closest_axis_segment(Vec3::ZERO, UnitVec3::X, a, b), Some((Vec3::new(5e6, 0.0, 0.0), Vec3::new(5e6, 0.0, 3.0))));
    }

    #[test]
    fn closest_axis_segment_keeps_the_foot_when_the_endpoints_round() {
        let axis = UnitVec3::new(Vec3::new(1.0, 2.0, 3.0)).unwrap();
        // (10, -5, 0) is perpendicular to (1, 2, 3). Adding the unit direction
        // to the offset and subtracting it again loses a few bits.
        let foot = Vec3::new(10.0, -5.0, 0.0);
        for step in [axis, -axis] {
            let (p, q) = closest_axis_segment(Vec3::ZERO, axis, foot - step, foot + step).unwrap();
            assert!(p.len() < 1e-9 && q.dist(foot) < 1e-9, "{p:?} {q:?}");
        }
    }

    #[test]
    fn closest_axis_segment_uses_the_nearest_point_on_a_tilted_parallel_edge() {
        let d = Vec3::new(1.0, 2.0, 5.0);
        let axis = UnitVec3::new(d).unwrap();
        // The offset is perpendicular to d. The first segment contains the
        // foot, the second starts beyond it. Crossing 2d with the rounded
        // unit direction leaves a small residue in both orders.
        let offset = Vec3::new(-5.0, 0.0, 1.0);
        let long = d * 1e160;
        for (a, b, on_axis, on_edge) in
            [(offset - d, offset + d, Vec3::ZERO, offset), (offset + d, offset + d * 3.0, d, offset + d), (-long, long, Vec3::ZERO, Vec3::ZERO)]
        {
            for (start, stop) in [(a, b), (b, a)] {
                let (p, q) = closest_axis_segment(Vec3::ZERO, axis, start, stop).unwrap();
                assert!(p.dist(on_axis) < 1e-14 && q.dist(on_edge) < 1e-14, "{p:?} {q:?}");
            }
        }
    }

    #[test]
    fn closest_axis_segment_keeps_a_small_rise_over_a_very_long_run() {
        // Only the midpoint reaches y = 0, even though the angle is below one ulp at 1.
        let a = Vec3::new(0.0, -1.0, 3.0);
        let b = Vec3::new(1e160, 1.0, 3.0);
        for (start, stop) in [(a, b), (b, a)] {
            assert_eq!(closest_axis_segment(Vec3::ZERO, UnitVec3::X, start, stop), Some((Vec3::new(5e159, 0.0, 0.0), Vec3::new(5e159, 0.0, 3.0))));
        }
    }

    #[test]
    fn closest_axis_segment_stays_on_a_parallel_edge() {
        let a = Vec3::new(3.0, 4.0, 5.0);
        let b = Vec3::new(3.0, 4.0, 9.0);
        for (start, stop) in [(a, b), (b, a), (a, a)] {
            assert_eq!(closest_axis_segment(Vec3::ZERO, -UnitVec3::Z, start, stop), Some((Vec3::new(0.0, 0.0, 5.0), a)));
        }
    }

    /// The box (0, 0, 0)..(2, 3, 6), diagonal 7, spans 10..16 along +z from z = -10, so the
    /// segment runs from 3 to 23 along it: z = -7 to 13.
    #[test]
    fn a_segment_runs_past_a_box_by_its_diagonal() {
        let on_axis = Vec3::new(5.0, 5.0, -10.0);
        let max = Vec3::new(2.0, 3.0, 6.0);
        assert_eq!(
            segment_past_box(on_axis, Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, max),
            Some((Vec3::new(5.0, 5.0, -7.0), Vec3::new(5.0, 5.0, 13.0)))
        );
        assert_eq!(segment_past_box(on_axis, Vec3::ZERO, Vec3::ZERO, max), None);
    }

    #[test]
    fn a_point_rides_a_circle_round_an_axis() {
        // Seen along -Y the axis runs up through (2, 3): a point 5 off it, 7 along it.
        let (on, axis) = (Vec3::new(2.0, 0.0, 3.0), Vec3::new(0.0, -1.0, 0.0));
        let point = Vec3::new(5.0, 7.0, 7.0);
        let orbit = Orbit::of(point, on, axis).expect("a circle");
        assert!((orbit.radius - 5.0).abs() < 1e-12);
        assert!(orbit.centre.dist(Vec3::new(2.0, 7.0, 3.0)) < 1e-12);
        assert!(orbit.at(0.0).dist(point) < 1e-12);
        // Right-handed about -Y, x turns towards z.
        assert!(orbit.at(PI / 2.0).dist(Vec3::new(-2.0, 7.0, 6.0)) < 1e-12);
        assert!(orbit.at(TAU).dist(point) < 1e-12);
        assert_eq!(Orbit::of(Vec3::new(2.0, 9.0, 3.0), on, axis), None);
        assert_eq!(Orbit::of(Vec3::new(f64::NAN, 9.0, 3.0), on, axis), None);
        let round = Orbit::round(on, axis, 4.0).expect("a circle");
        assert!((round.at(1.0).dist(on) - 4.0).abs() < 1e-12);
        assert!((round.at(1.0) - on).dot(axis).abs() < 1e-12);
    }

    #[test]
    fn a_value_that_comes_round_again_follows_the_last_one() {
        assert_eq!(nearest_turn(10.0, 355.0, 360.0), 370.0);
        assert_eq!(nearest_turn(190.0, 530.0, 360.0), 550.0);
        assert_eq!(nearest_turn(350.0, 5.0, 360.0), -10.0);
        assert_eq!(nearest_turn(20.0, 25.0, 360.0), 20.0);
        assert_eq!(nearest_turn(20.0, 500.0, 0.0), 20.0, "nothing comes round");
        assert_eq!(nearest_turn(20.0, f64::NAN, 360.0), 20.0);
    }
}
