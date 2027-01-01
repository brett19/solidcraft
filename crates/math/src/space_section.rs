//! Curves in space known by their points (main's `cad_geom::space_section`, whose sections are the
//! kernel's here).

use std::f64::consts::FRAC_PI_3;

use solidcraft_values::{Plane, Seg2, Vec3};

use crate::PlaneGeom as _;
use crate::det::DetMath as _;
use crate::vec::Vec3Geom;

/// Whether `points` (a curve known only as its points) lie on the line through the first and
/// the last of them, each within 1e-9 of their span: then the chords between them are the
/// curve. Two points always do; points all in one place, or not finite, do not.
#[must_use]
pub fn points_on_one_line(points: &[Vec3]) -> bool {
    let (Some(&a), Some(&b)) = (points.first(), points.last()) else {
        return false;
    };
    let len = a.dist(b);
    if !(len > 0.0 && len.is_finite()) {
        return false;
    }
    let along = (b - a) * (1.0 / len);
    points.iter().all(|p| p.dist(a + along * (*p - a).dot(along)) <= 1e-9 * len)
}

/// Points whose hull holds the arc from `start` about `center`, turned by `angle` (radians) about
/// `normal`: its ends, and where the tangents of pieces of at most 60 degrees meet. `None` where
/// the arc has no radius or no direction, or a number is not finite.
#[must_use]
pub fn arc_hull(start: Vec3, center: Vec3, normal: Vec3, angle: f64) -> Option<Vec<Vec3>> {
    let normal = normal.normalized()?;
    let out = start - center;
    let x = out - normal * out.dot(normal);
    let y = normal.cross(x);
    if !(x.len() > 0.0 && x.len().is_finite() && angle.is_finite() && angle.abs() <= 7.0) {
        return None;
    }
    let at = |turn: f64, reach: f64| {
        let (sin, cos) = turn.det_sin_cos();
        center + normal * out.dot(normal) + (x * cos + y * sin) * reach
    };
    let pieces = (angle.abs() / FRAC_PI_3).ceil().max(1.0);
    let half = 0.5 * angle / pieces;
    let apex = 1.0 / half.det_cos();
    let mut hull = vec![at(0.0, 1.0)];
    let mut turn = 0.0;
    while hull.len() < 2 * pieces as usize {
        hull.push(at(turn + half, apex));
        turn += 2.0 * half;
        hull.push(at(turn, 1.0));
    }
    Some(hull)
}

/// Points whose hull holds `seg` drawn in `plane`: a curve's own control points, or an arc's
/// ([`arc_hull`]). `None` for a conic whose weight is not positive, which may leave the hull.
#[must_use]
pub fn segment_hull(plane: &Plane, seg: &Seg2) -> Option<Vec<Vec3>> {
    let all = |points: &[solidcraft_values::Vec2]| Some(points.iter().map(|p| plane.to_world(*p)).collect());
    match seg {
        Seg2::Line { a, b } => all(&[*a, *b]),
        Seg2::Arc { center, sweep, .. } => arc_hull(plane.to_world(crate::Seg2Geom::start(seg)), plane.to_world(*center), plane.normal(), *sweep),
        Seg2::Cubic { p0, p1, p2, p3 } => all(&[*p0, *p1, *p2, *p3]),
        Seg2::Conic { a, apex, b, w } if *w > 0.0 => all(&[*a, *apex, *b]),
        Seg2::Conic { .. } => None,
        Seg2::Bezier { n, p } => all(p.get(..=usize::from(*n))?),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The hull of an arc reaches past it by at most the sagitta's own share, and never cuts it: a
    /// three-quarter circle of radius 2 lies within the lines from each point to the next but one.
    #[test]
    fn an_arcs_hull_holds_it() {
        let (z, start) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(2.0, 0.0, 5.0));
        let hull = arc_hull(start, Vec3::new(0.0, 0.0, 5.0), z, 1.5 * std::f64::consts::PI).unwrap();
        assert_eq!(hull.len(), 11);
        assert!(hull[10].dist(Vec3::new(0.0, -2.0, 5.0)) < 1e-12, "{:?}", hull[10]);
        for (k, p) in hull.iter().enumerate() {
            let r = p.dist(Vec3::new(0.0, 0.0, 5.0));
            // On the circle at the ends of the pieces, and outside it by 1 / cos of half of 54 degrees between.
            let want = if k % 2 == 0 { 2.0 } else { 2.0 / 27.0_f64.to_radians().det_cos() };
            assert!((r - want).abs() < 1e-12, "{k}: {r}");
        }
        assert_eq!(arc_hull(start, start, z, 1.0), None);
    }

    /// A curve known only as points stands for its chords where its points lie on one line (#32026):
    /// a straight run of points and a two-point line do; a bent run, points all in one place, a
    /// point that is not a number, and no points do not.
    #[test]
    fn points_lie_on_one_line_only_where_their_chords_are_it() {
        let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        assert!(points_on_one_line(&[p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), p(2.0, 2.0, 2.0), p(5.0, 5.0, 5.0)]));
        assert!(points_on_one_line(&[p(0.0, 0.0, 0.0), p(3.0, 4.0, 0.0)]));
        assert!(!points_on_one_line(&[p(0.0, 0.0, 0.0), p(1.0, 0.1, 0.0), p(2.0, 0.0, 0.0)]));
        assert!(!points_on_one_line(&[p(1.0, 1.0, 1.0), p(1.0, 1.0, 1.0)]));
        assert!(!points_on_one_line(&[p(0.0, 0.0, 0.0), p(f64::NAN, 0.0, 0.0), p(2.0, 0.0, 0.0)]));
        assert!(!points_on_one_line(&[]));
    }
}
