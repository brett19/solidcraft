//! Where an edge's curve turns back along a direction, for a dimension to the farthest point of a round
//! edge: main's `EdgeCurve::farthest_turn` and `turn_side`, on scx's certified extremes of a curve
//! ([`scx_curve::Curve::ends_along_within`]).

use std::cmp::Ordering;

use scx_curve::Curve;
use scx_num::extent1d::Extent1d;
use scx_nurbs::Approach;
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::body::{EdgeCurve, work};

/// How much farther than its end a curve may run, against its reach over the interval, for that end
/// to be its turn ([`EdgeCurve::farthest_turn`]): an end where a rim is parted lies on the turn but for
/// rounding, and no length read there changes by more.
const END_TURN: f64 = 1e-8;
/// The least reach along a direction, against the curve's own size, that makes one point of it
/// farther than another.
const LEVEL: f64 = 1e-9;
/// Two points as far along a direction, against the curve's own size: rounding, many times over.
const AS_FAR: f64 = 1e-12;
/// A spline lies in a plane with its control points this near it, against its size.
const FLAT: f64 = 1e-6;

fn v3(v: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn p3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

impl EdgeCurve {
    /// The point of the edge that lies farthest along `way`, where its curve turns back along it: a
    /// round pipe's mitred end reaches farthest at such a point of its ellipse. `None` for a straight
    /// edge and where the curve is only cut off at its farthest point (it would run on past it), where
    /// it runs square to `way` all along (every point is as far), for a `way` that is no direction, and
    /// where scx does not know its extremes.
    ///
    /// An end is a turn when the curve, run on past it as it bends there, would reach no more than 1e-8
    /// of its reach farther: how nearly square to `way` it runs there says nothing by itself, since a
    /// curve seen almost along its axis runs so everywhere.
    #[must_use]
    pub fn farthest_turn(&self, way: Vec3) -> Option<Vec3> {
        let (curve, over) = self.curve()?;
        farthest_turn(curve, over, way)
    }

    /// Which of the edge's two turns, the one farthest along `way` or the one farthest against it, is
    /// the one that was farthest along `picked`: `Greater` for the one along `way`, `Less` for the one
    /// against it, `Equal` where the picked one lies as near to both. The turns are compared, not the
    /// directions, whose part square to a flat curve says nothing about its sides.
    ///
    /// Where the edge ends before one of the three, a flat curve's sides are still told apart by the
    /// parts of the two directions in its plane: less than a right angle between them is the same side.
    /// Of a curve that is not flat nothing is known then: `None`, unless `way` is `picked` itself or its
    /// reverse.
    #[must_use]
    pub fn turn_side(&self, way: Vec3, picked: Vec3) -> Option<Ordering> {
        let (curve, over) = self.curve()?;
        turn_side(curve, over, way, picked)
    }
}

/// [`EdgeCurve::farthest_turn`] of `curve` over `over`.
fn farthest_turn(curve: &Curve, over: Extent1d, way: Vec3) -> Option<Vec3> {
    let d = way.normalized()?;
    if curve.as_line().is_some() {
        return None;
    }
    let (mut budget, stop) = work();
    let along = scx_num::vector3d::Vec3::new(d.x, d.y, d.z);
    let [near, far] = curve.ends_along_within(over.min(), over.max(), along, &mut budget, &stop).ok()??.map(p3);
    let ends = [(over.min(), Approach::Above), (over.max(), Approach::Below)].map(|(t, side)| (t, side, p3(curve.point(t))));
    let farthest = ends.iter().fold(far, |best, (_, _, p)| if p.dot(d) > best.dot(d) { *p } else { best });
    if !(farthest.is_finite() && near.is_finite()) {
        return None;
    }
    let reach = (farthest - near).dot(d);
    // The curve's own size, and apart from it the rounding of its coordinates where it lies.
    let size = ends.iter().map(|(_, _, p)| p.dist(farthest)).fold(near.dist(farthest), f64::max);
    let rounding = 16.0 * f64::EPSILON * farthest.len();
    if reach <= LEVEL * size + rounding {
        return None;
    }
    // An end as far as the farthest point is it.
    let mut cut_off = false;
    for (t, side, p) in ends {
        if (farthest - p).dot(d) > AS_FAR * size + rounding {
            continue;
        }
        if turns_back(curve, t, side, d, reach) {
            return Some(p);
        }
        cut_off |= p.dist(farthest) <= LEVEL * size + rounding;
    }
    (!cut_off).then_some(farthest)
}

/// [`EdgeCurve::turn_side`] of `curve` over `over`.
fn turn_side(curve: &Curve, over: Extent1d, way: Vec3, picked: Vec3) -> Option<Ordering> {
    let (way, picked) = (way.normalized()?, picked.normalized()?);
    for (same, side) in [(way, Ordering::Greater), (-way, Ordering::Less)] {
        if same.dist(picked) <= LEVEL {
            return Some(side);
        }
    }
    let turn = |d: Vec3| farthest_turn(curve, over, d);
    // How much nearer the picked turn is to the one along `way`, as a share of what it can be.
    let nearer = if let (Some(ahead), Some(behind), Some(at)) = (turn(way), turn(-way), turn(picked)) {
        (at.dist(behind) - at.dist(ahead)) / ahead.dist(behind)
    } else {
        let normal = flat_normal(curve)?;
        let inside = |d: Vec3| (d - normal * d.dot(normal)).normalized();
        inside(way)?.dot(inside(picked)?)
    };
    if nearer.is_nan() {
        return None;
    }
    Some(if nearer.abs() <= 1e-6 { Ordering::Equal } else { nearer.total_cmp(&0.0) })
}

/// Whether `curve`, farthest along the unit `d` at its end `t`, turns back there but for rounding. Run
/// on past the end as it bends there, it reaches `(T·d)² / (2 |K·d|)` farther, with `T` its unit tangent
/// and `K` its curvature vector: no more than [`END_TURN`] of its `reach` over the interval. One that
/// doesn't bend back runs on.
fn turns_back(curve: &Curve, t: f64, side: Approach, d: Vec3, reach: f64) -> bool {
    let [first, second] = curve.jet::<2>(t, side).d.map(v3);
    let speed = first.len();
    let Some(tangent) = first.normalized() else { return false };
    let curvature = (second - tangent * second.dot(tangent)) * (1.0 / (speed * speed));
    let (along, back) = (tangent.dot(d), -curvature.dot(d));
    back > 0.0 && along * along <= 2.0 * back * END_TURN * reach
}

/// The unit normal of the plane a conic or a spline lies in: a spline's control points all within a
/// millionth of its size of one. `None` for one that is straight or not flat.
fn flat_normal(curve: &Curve) -> Option<Vec3> {
    let c = match curve {
        Curve::Circle(c) => return Some(v3(c.frame().z().as_vec())),
        Curve::Ellipse(c) => return Some(v3(c.frame().z().as_vec())),
        Curve::Parabola(c) => return Some(v3(c.frame().z().as_vec())),
        Curve::Hyperbola(c) => return Some(v3(c.frame().z().as_vec())),
        Curve::Nurbs(c) => c,
        _ => return None,
    };
    let points: Vec<Vec3> = c.points().iter().map(|p| Vec3::from(*p)).collect();
    let first = *points.first()?;
    let farthest = |measure: &dyn Fn(Vec3) -> f64| points.iter().map(|p| *p - first).max_by(|a, b| measure(*a).total_cmp(&measure(*b)));
    let long = farthest(&|v| v.len())?;
    let size = long.len();
    let normal = long.cross(farthest(&|v| long.cross(v).len())?);
    if normal.len() <= FLAT * size * size {
        return None;
    }
    let normal = normal.normalized()?;
    points.iter().all(|p| (*p - first).dot(normal).abs() <= FLAT * size).then_some(normal)
}

#[cfg(test)]
mod tests {
    use scx_num::frame::{Frame, Sense};
    use scx_num::units::Length;
    use scx_num::vector3d::{Point3, Vec3 as XVec3};

    use super::*;

    /// Half the ellipse of 30 by 20 from (30, 0) over (0, 20) to (-30, 0): the ellipse itself, or the
    /// rational spline over [0, 1] that runs along it.
    fn half_ellipse(spline: bool) -> (Curve, Extent1d) {
        if spline {
            let w = std::f64::consts::FRAC_1_SQRT_2;
            let knots = scx_nurbs::KnotVector::new(2, vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0]).unwrap();
            let points = vec![[30.0, 0.0, 0.0], [30.0, 20.0, 0.0], [0.0, 20.0, 0.0], [-30.0, 20.0, 0.0], [-30.0, 0.0, 0.0]];
            let curve = scx_nurbs::NurbsCurve::new(knots, points, Some(vec![1.0, w, 1.0, w, 1.0])).unwrap();
            return (Curve::Nurbs(std::sync::Arc::new(curve)), Extent1d::new(0.0, 1.0).unwrap());
        }
        let frame = Frame::new(Point3::new(0.0, 0.0, 0.0), XVec3::new(0.0, 0.0, 1.0), XVec3::new(1.0, 0.0, 0.0)).unwrap();
        let ellipse = scx_curve::Ellipse::new(frame, Length::from_mm(30.0), Length::from_mm(20.0), Sense::Forward).unwrap();
        (Curve::Ellipse(ellipse), Extent1d::new(0.0, std::f64::consts::PI).unwrap())
    }

    /// A curve's farthest point along a direction counts only where the curve turns back there
    /// (#28319): half an ellipse from (30, 0) over (0, 20) to (-30, 0) turns back at
    /// (0, 20), and at both its ends along x; along -y and at a slant below it is only cut off.
    /// Along its axis every point is as far. It reads the same from the ellipse and from a spline that
    /// runs along it. The side a turn was picked on is told too, though the ellipse's turn along
    /// (1, -0.1) is cut away.
    #[test]
    fn a_curves_farthest_turn_is_where_it_turns_back_and_never_where_it_is_cut_off() {
        for spline in [false, true] {
            let (curve, over) = half_ellipse(spline);
            let turn = |x: f64, y: f64, z: f64| farthest_turn(&curve, over, Vec3::new(x, y, z));
            for (way, at) in [([0.0, 3.0], [0.0, 20.0]), ([1.0, 0.0], [30.0, 0.0]), ([-1.0, 0.0], [-30.0, 0.0])] {
                let found = turn(way[0], way[1], 0.0).unwrap();
                assert!(found.dist(Vec3::new(at[0], at[1], 0.0)) < 1e-6, "{spline} {way:?}: {found:?}");
            }
            assert_eq!([turn(0.0, -1.0, 0.0), turn(1.0, -1.0, 0.0), turn(0.0, 0.0, 1.0), turn(0.0, 0.0, 0.0)], [None; 4], "{spline}");
            let (picked, way) = (Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.0, -0.1, 0.0));
            assert_eq!((turn_side(&curve, over, way, picked), farthest_turn(&curve, over, way)), (Some(Ordering::Greater), None), "{spline}");
            assert_eq!(turn_side(&curve, over, -way, picked), Some(Ordering::Less), "{spline}");
        }
    }

    /// A straight edge turns back nowhere.
    #[test]
    fn a_straight_edge_has_no_turn() {
        let block = crate::box_solid(Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0)).unwrap();
        assert!((0..block.edge_count()).all(|e| block.edge_curve(e).unwrap().farthest_turn(Vec3::new(1.0, 2.0, 3.0)).is_none()));
    }
}
