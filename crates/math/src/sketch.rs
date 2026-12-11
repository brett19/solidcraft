//! Small sketch maths on plain values that several app crates share: a line's direction and how
//! far a vector reaches along it, a segment list's reach, the three-point rectangle's typed width
//! and the far half of a circle for a gap dimension.
//!
//! Main keeps these in `cad_geom::sketch`; they moved here unchanged, so results are the same.

use crate::Vec2Geom;
use solidcraft_values::{Seg2, Vec2};

/// Below this length a vector has no direction (the applications' shared `EPS`, 1e-9 mm).
pub const DIRECTION_EPS: f64 = 1e-9;

fn len2d(v: Vec2) -> f64 {
    crate::det::hypot(v.x, v.y)
}

fn perp(v: Vec2) -> Vec2 {
    Vec2::new(-v.y, v.x)
}

/// A box `(low, high)` round every point [`Seg2Geom::point_at`](crate::Seg2Geom::point_at) gives on the segment for `t` in 0…1,
/// before round-off: a line's ends, an arc's whole circle, the control points of a cubic, of a
/// Bézier (all its slots) and of a conic of weight >= 0 (each point is a mix of them with weights
/// >= 0 that sum to 1). `None` when one of those is not finite, or for a conic of another weight.
pub fn seg_hull(s: &Seg2) -> Option<(Vec2, Vec2)> {
    let mut low = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut high = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: Vec2| {
        if !p.is_finite() {
            return None;
        }
        low = Vec2::new(low.x.min(p.x), low.y.min(p.y));
        high = Vec2::new(high.x.max(p.x), high.y.max(p.y));
        Some(())
    };
    match *s {
        Seg2::Line { a, b } => [a, b].into_iter().try_for_each(&mut add)?,
        Seg2::Arc { center, radius, .. } => {
            let r = Vec2::new(radius.abs(), radius.abs());
            [center - r, center + r]
                .into_iter()
                .try_for_each(&mut add)?;
        }
        Seg2::Cubic { p0, p1, p2, p3 } => [p0, p1, p2, p3].into_iter().try_for_each(&mut add)?,
        Seg2::Conic { a, apex, b, w } if w >= 0.0 && w.is_finite() => {
            [a, apex, b].into_iter().try_for_each(&mut add)?;
        }
        Seg2::Conic { .. } => return None,
        Seg2::Bezier { p, .. } => p.into_iter().try_for_each(&mut add)?,
    }
    Some((low, high))
}

/// The box round the segments' [`seg_hull`]s, grown by `pad` and by 1e-9 of (1 + its largest
/// coordinate) for the round-off of the points: every point [`Seg2Geom::point_at`](crate::Seg2Geom::point_at) computes on them
/// for `t` in 0…1 lies in it at least `pad` from its sides. `None` for no segment, a segment
/// without a hull, or a box that is not finite.
pub fn segs_reach(segs: &[Seg2], pad: f64) -> Option<(Vec2, Vec2)> {
    let mut low = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut high = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for s in segs {
        let (l, h) = seg_hull(s)?;
        low = Vec2::new(low.x.min(l.x), low.y.min(l.y));
        high = Vec2::new(high.x.max(h.x), high.y.max(h.y));
    }
    let extent = [low.x, low.y, high.x, high.y]
        .into_iter()
        .fold(0.0, |m: f64, v| m.max(v.abs()));
    let d = pad + 1e-9 * (1.0 + extent);
    let (low, high) = (low - Vec2::new(d, d), high + Vec2::new(d, d));
    (low.x <= high.x && low.y <= high.y && low.is_finite() && high.is_finite())
        .then_some((low, high))
}



/// The unit direction of a rectangle's first edge, from its first point to its second: the x
/// axis where the two coincide and the edge has no direction yet.
fn edge_dir(first: Vec2, edge: Vec2) -> Vec2 {
    Vec2Geom::normalized(edge - first).unwrap_or(Vec2::X)
}

/// The side of the edge line a value sits on: `-1.0` where it is below, `1.0` on it or above.
fn sign(x: f64) -> f64 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

/// The third corner of a three-point rectangle whose Width box holds a typed value (#29733):
/// the cursor's foot on the line through the rectangle's first point `first` and its second
/// point `edge`, kept at the cursor's place along the edge and moved `width` across the line on
/// the cursor's side.
pub fn corner_at_width(first: Vec2, edge: Vec2, cursor: Vec2, width: f64) -> Vec2 {
    let u = edge_dir(first, edge);
    let n = perp(u);
    let across = Vec2Geom::dot(n, cursor - first);
    first + u * Vec2Geom::dot(u, cursor - first) + n * (width * sign(across))
}

/// How far `p` reaches across the line through a three-point rectangle's first point `first`
/// and its second point `edge` (#29733): the signed width its box shows while the third point
/// is placed, positive on the side the edge's perpendicular points to.
pub fn width_across(first: Vec2, edge: Vec2, p: Vec2) -> f64 {
    let n = perp(edge_dir(first, edge));
    Vec2Geom::dot(n, p - first)
}

/// The unit direction of the line from `a` to `b`, as a sketch's infinite line through them
/// runs; `None` where they coincide.
pub fn line_direction(a: Vec2, b: Vec2) -> Option<Vec2> {
    Vec2Geom::normalized(b - a)
}

/// How far `v` reaches along the unit direction `d` (`v · d`): what moving a point along `d`
/// changes a value whose gradient on the point is `v` by, per unit moved.
pub fn along(v: Vec2, d: Vec2) -> f64 {
    Vec2Geom::dot(v, d)
}

/// `p` slid along the line from `a` to `b` by half the gap between them: a step on the scale of
/// the line's own points, so that what reads a point's slide only to second order changes by a
/// measurable amount. `None` where `a` and `b` coincide.
pub fn slid_along(a: Vec2, b: Vec2, p: Vec2) -> Option<Vec2> {
    let d = line_direction(a, b)?;
    Some(p + d * (0.5 * Vec2Geom::dist(a, b)))
}

/// The sine of how far past the side, square to the other entity, a click on a circle or arc
/// must be to count as on its far half: about 15 degrees. A click on the side itself, rounded
/// either way, stays on the near half.
pub const FAR_HALF_MARGIN: f64 = 0.25;

/// Whether `at`, a click on a circle or arc centred at `centre`, lies clearly on its half that
/// faces away from `toward`, the nearest point of the other entity's reach: more than
/// [`FAR_HALF_MARGIN`] past the side. False when the side cannot be told, where `toward` lies at
/// `centre` within the round-off of their coordinates and a billionth of `scale`, the size of
/// the circle.
fn on_far_half(centre: Vec2, toward: Vec2, at: Vec2, scale: f64) -> bool {
    let to = toward - centre;
    let off = at - centre;
    let reach = len2d(to);
    let roundoff = 8.0 * f64::EPSILON * (len2d(centre) + len2d(toward));
    if !(reach.is_finite() && scale.is_finite()) || reach <= 1e-9 * (1.0 + scale.abs()) + roundoff {
        return false;
    }
    Vec2Geom::dot(to, off) < -FAR_HALF_MARGIN * reach * len2d(off)
}

/// Whether a click at `at` on a circle or arc centred at `centre` with radius `radius` lies on
/// its far half from the line through `a` and `b`: the half facing away from the line. False
/// when the line passes through the centre, or `a` and `b` coincide.
pub fn far_half_from_line(centre: Vec2, radius: f64, a: Vec2, b: Vec2, at: Vec2) -> bool {
    let Some(d) = line_direction(a, b) else {
        return false;
    };
    let foot = a + d * Vec2Geom::dot(centre - a, d);
    on_far_half(centre, foot, at, radius)
}

/// Whether a click at `at` on a circle or arc (centre `centre`, radius `radius`) lies on its
/// far half from another one (centre `other`, radius `other_radius`): the half facing away from
/// the other centre. False when the centres coincide, and when one lies inside the other, where
/// a far edge measures nothing a gap does not.
pub fn far_half_from_circle(
    centre: Vec2,
    radius: f64,
    other: Vec2,
    other_radius: f64,
    at: Vec2,
) -> bool {
    let apart = Vec2Geom::dist(centre, other);
    if apart + radius.min(other_radius) <= radius.max(other_radius) {
        return false;
    }
    on_far_half(centre, other, at, radius.max(other_radius))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Seg2Geom;
    use solidcraft_values::MAX_BEZIER_CTRL;

    /// From a line along y = -10, the far half of the circle of radius 5 at the origin is its
    /// upper half; a click on its side, or a hair past it, is on the near half, and a line
    /// through the centre has no far half.
    #[test]
    fn the_far_half_of_a_circle_from_a_line() {
        let (a, b, o) = (
            Vec2::new(-20.0, -10.0),
            Vec2::new(20.0, -10.0),
            Vec2::new(0.0, 0.0),
        );
        assert!(far_half_from_line(o, 5.0, a, b, Vec2::new(0.0, 5.0)));
        assert!(!far_half_from_line(o, 5.0, a, b, Vec2::new(0.0, -5.0)));
        assert!(!far_half_from_line(o, 5.0, a, b, Vec2::new(5.0, 0.0)));
        assert!(!far_half_from_line(o, 5.0, a, b, Vec2::new(5.0, 0.1)));
        assert!(!far_half_from_line(
            o,
            5.0,
            Vec2::new(-1.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(0.0, 5.0)
        ));
        assert!(!far_half_from_line(o, 5.0, a, a, Vec2::new(0.0, 5.0)));
    }

    /// Far from the origin the side is told by the circle's own size: a centre 0.0005 above the
    /// line at x = 1e6 still has a far half, as it does at x = 0.
    #[test]
    fn the_far_half_does_not_depend_on_where_the_sketch_is() {
        for x in [0.0, 1.0e6] {
            let (a, b) = (Vec2::new(x - 10.0, 0.0), Vec2::new(x + 10.0, 0.0));
            assert!(
                far_half_from_line(Vec2::new(x, 0.0005), 1.0, a, b, Vec2::new(x, 1.0005)),
                "{x}"
            );
        }
    }

    /// Circles of radius 5 at the origin and 3 at (20, 0): each one's far half faces away from
    /// the other. Concentric circles, and one inside the other, have none.
    #[test]
    fn the_far_half_of_a_circle_from_another() {
        let (o, p) = (Vec2::new(0.0, 0.0), Vec2::new(20.0, 0.0));
        assert!(far_half_from_circle(o, 5.0, p, 3.0, Vec2::new(-5.0, 0.0)));
        assert!(!far_half_from_circle(o, 5.0, p, 3.0, Vec2::new(5.0, 0.0)));
        assert!(far_half_from_circle(p, 3.0, o, 5.0, Vec2::new(23.0, 0.0)));
        assert!(!far_half_from_circle(o, 5.0, p, 3.0, Vec2::new(0.0, -5.0)));
        assert!(!far_half_from_circle(o, 5.0, o, 8.0, Vec2::new(-5.0, 0.0)));
        assert!(!far_half_from_circle(
            o,
            1.0,
            Vec2::new(2.0, 0.0),
            10.0,
            Vec2::new(-1.0, 0.0)
        ));
    }

    /// A line from (1, 2) to (4, 6) runs along (0.6, 0.8); (5, 5) reaches 7 along it, and a
    /// gradient across it (-0.8, 0.6) none. Two coinciding points give no direction.
    #[test]
    fn a_lines_direction_and_how_far_a_gradient_reaches_along_it() {
        let d = line_direction(Vec2::new(1.0, 2.0), Vec2::new(4.0, 6.0)).unwrap();
        assert!(
            (d.x - 0.6).abs() < 1e-15 && (d.y - 0.8).abs() < 1e-15,
            "{d:?}"
        );
        assert!((along(Vec2::new(5.0, 5.0), d) - 7.0).abs() < 1e-12);
        assert!(along(Vec2::new(-0.8, 0.6), d).abs() < 1e-15);
        assert!(line_direction(Vec2::new(3.0, 3.0), Vec2::new(3.0, 3.0)).is_none());
        // Half of the gap of 5 between (1, 2) and (4, 6), along (0.6, 0.8).
        let to = slid_along(
            Vec2::new(1.0, 2.0),
            Vec2::new(4.0, 6.0),
            Vec2::new(10.0, 0.0),
        )
        .unwrap();
        assert!(
            (to.x - 11.5).abs() < 1e-12 && (to.y - 2.0).abs() < 1e-12,
            "{to:?}"
        );
        assert!(slid_along(Vec2::new(3.0, 3.0), Vec2::new(3.0, 3.0), Vec2::ZERO).is_none());
    }

    /// Every point `seg_point_at` computes, at 0…1 in 1/1000 steps, lies in `segs_reach` grown by
    /// 0, for each kind of segment, a partial arc of a huge start angle and coordinates near 1e12;
    /// a pad keeps that distance from the sides; no box for a point not finite, a conic of
    /// negative weight, no segment or an overflow.
    #[test]
    fn segs_reach_holds_every_point_of_the_segments() {
        let v = Vec2::new;
        let mut p = [Vec2::ZERO; MAX_BEZIER_CTRL];
        p[..5].copy_from_slice(&[
            v(4.0, 0.0),
            v(5.0, 2.0),
            v(2.0, 4.0),
            v(-1.0, 2.0),
            v(0.0, 0.0),
        ]);
        let o = v(1e12, -3e11);
        let segs = [
            Seg2::Line {
                a: v(0.1, 0.2),
                b: v(4.3, -0.7),
            },
            Seg2::Line {
                a: o,
                b: o + v(0.3, 0.1),
            },
            Seg2::Arc {
                center: v(2.0, 2.0),
                radius: 2.0,
                start: 0.3,
                sweep: 1.0,
            },
            Seg2::Arc {
                center: v(-5.0, 1.0),
                radius: -1.5,
                start: 1e15,
                sweep: -0.4,
            },
            Seg2::Cubic {
                p0: v(4.0, 0.0),
                p1: v(5.0, 3.0),
                p2: v(-1.0, 3.0),
                p3: v(0.0, 0.0),
            },
            Seg2::Conic {
                a: v(4.0, 0.0),
                apex: v(2.0, 3.0),
                b: v(0.0, 0.0),
                w: 0.7,
            },
            Seg2::Conic {
                a: o,
                apex: o + v(1.0, 9.0),
                b: o + v(2.0, 0.0),
                w: 30.0,
            },
            Seg2::Bezier { n: 4, p },
        ];
        for s in &segs {
            let (low, high) = segs_reach(std::slice::from_ref(s), 0.0).unwrap();
            for i in 0..=1000 {
                let q = s.point_at(f64::from(i) / 1000.0);
                assert!(
                    q.x >= low.x && q.y >= low.y && q.x <= high.x && q.y <= high.y,
                    "{s:?} {i}"
                );
            }
        }
        let (low, high) = segs_reach(&segs[..1], 0.5).unwrap();
        assert!(low.x <= 0.1 - 0.5 && high.y >= 0.2 + 0.5);
        let nan = Seg2::Line {
            a: v(f64::NAN, 0.0),
            b: v(1.0, 0.0),
        };
        let negative = Seg2::Conic {
            a: v(4.0, 0.0),
            apex: v(2.0, 3.0),
            b: v(0.0, 0.0),
            w: -0.5,
        };
        let huge = Seg2::Line {
            a: v(f64::MAX, 0.0),
            b: v(1.0, 0.0),
        };
        assert_eq!(segs_reach(&[segs[0], nan], 0.0), None);
        assert_eq!(segs_reach(&[negative], 0.0), None);
        assert_eq!(segs_reach(&[], 0.0), None);
        assert_eq!(segs_reach(&[huge], 0.0), None);
        assert_eq!(segs_reach(&segs[..1], f64::NAN), None);
    }

    /// A typed width of 5 on an edge along the x axis lifts the cursor's foot at x = 4 to
    /// y = 5 above the edge and to y = -5 below it; a coinciding edge falls back to the x
    /// axis, so the cursor at (5, 4) seen from (2, 2) corners at (5, 7). The width reads the
    /// same signed distance across: 4 above an edge along the x axis, -3 right of one running
    /// up from (1, 2) to (1, 6).
    #[test]
    fn a_typed_width_corners_and_reads_across_the_first_edge() {
        let v = Vec2::new;
        assert_eq!(
            corner_at_width(v(0.0, 0.0), v(10.0, 0.0), v(4.0, 3.0), 5.0),
            v(4.0, 5.0)
        );
        assert_eq!(
            corner_at_width(v(0.0, 0.0), v(10.0, 0.0), v(4.0, -3.0), 5.0),
            v(4.0, -5.0)
        );
        assert_eq!(
            corner_at_width(v(2.0, 2.0), v(2.0, 2.0), v(5.0, 4.0), 5.0),
            v(5.0, 7.0)
        );
        assert_eq!(width_across(v(0.0, 0.0), v(10.0, 0.0), v(3.0, 4.0)), 4.0);
        assert_eq!(width_across(v(1.0, 2.0), v(1.0, 6.0), v(4.0, 2.0)), -3.0);
    }
}
