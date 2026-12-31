//! Where two guide rails of a loft pass each other round its sections.
//!
//! A loft sized by two rails turns and scales each section so that the two points the rails guide
//! land on the rails. Between two sections those points run along the section from the one the rail
//! meets below to the one it meets above. Where they meet, the line between them has no length, so
//! the section has no scale there, and past that height it would be turned over: such a loft is wrong,
//! unless the rails themselves cross at that height too (SolidCraft main's 6b85c1cdf5d).

use crate::prelude::*;
use solidcraft_values::Vec3;

/// Where two rails' guided points meet between two sections, as fractions of the way from the first
/// to the second; none where they keep their order.
///
/// `ends[r]` is rail `r`'s place on the first and on the second section, each with `curves` matched
/// curves: the curve's number plus the fraction of it. A place runs evenly from the one to the other,
/// round a `closed` section the shorter way. Both rails' places change evenly, so they meet between the
/// sections exactly when one is ahead at the first and the other at the second, counted in whole laps
/// so that no rounding of a lap decides it. `None` for a place that is not on its section.
#[must_use]
pub fn guided_points_meet(ends: [[f64; 2]; 2], curves: usize, closed: bool) -> Option<Vec<f64>> {
    let n = f64::from(u32::try_from(curves).ok().filter(|n| *n > 0)?);
    if !ends.iter().flatten().all(|g| (0.0..=n).contains(g)) {
        return None;
    }
    let [[a0, a1], [b0, b1]] = ends;
    let lap = |from: f64, to: f64| match to - from {
        d if closed && d > n / 2.0 => -1,
        d if closed && d < -n / 2.0 => 1,
        _ => 0,
    };
    // A place as whole laps and the rest, the end of the last curve being the start of the first.
    let lift = |g: f64, lap: i32| if g >= n { (lap + 1, 0.0) } else { (lap, g.max(0.0)) };
    let compare = |a: (i32, f64), b: (i32, f64)| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1));
    let apart = |a: (i32, f64), b: (i32, f64)| (f64::from(a.0 - b.0) * n + (a.1 - b.1)).abs();
    let (a_lap, b_lap) = (lap(a0, a1), lap(b0, b1));
    let mut meet = Vec::new();
    // Each place moves by half a lap at most, so their difference stays within two laps.
    for offset in if closed { -2..=2 } else { 0..=0 } {
        let (a_first, b_first) = (lift(a0, 0), lift(b0, offset));
        let (a_second, b_second) = (lift(a1, a_lap), lift(b1, b_lap + offset));
        let (first, second) = (compare(a_first, b_first), compare(a_second, b_second));
        if first.is_eq() {
            meet.push(0.0);
        } else if second.is_eq() {
            meet.push(1.0);
        } else if first != second {
            let (before, after) = (apart(a_first, b_first), apart(a_second, b_second));
            let whole = before + after;
            meet.push(if whole > 0.0 { before / whole } else { 0.5 });
        }
    }
    Some(meet)
}

/// The place on a closed section of `curves` curves a fraction `f` of the way from place `from` to
/// place `to`, the shorter way round.
#[must_use]
pub fn guided_place(from: f64, to: f64, f: f64, curves: usize) -> f64 {
    let n = curves as f64;
    let way = match to - from {
        d if d > n / 2.0 => d - n,
        d if d < -n / 2.0 => d + n,
        d => d,
    };
    (from + f * way).rem_euclid(n)
}

/// Where the polyline `points` crosses the plane through `at` square to `normal`, nearest to `at`:
/// the place along it (the segment's number plus the fraction of it) and the point. `None` where it
/// does not reach the plane.
#[must_use]
pub fn crossing_near(points: &[Vec3], at: Vec3, normal: Vec3) -> Option<(f64, Vec3)> {
    let height = |p: Vec3| (p - at).dot(normal);
    let crossings = points.windows(2).enumerate().filter_map(|(i, w)| {
        let [a, b] = w else { return None };
        let (h, k) = (height(*a), height(*b));
        if h * k > 0.0 || !(h * k).is_finite() {
            return None;
        }
        let part = if h == k { 0.0 } else { h / (h - k) };
        Some((i as f64 + part, *a + (*b - *a) * part))
    });
    crossings.min_by(|(_, p), (_, q)| p.dist(at).total_cmp(&q.dist(at)))
}

/// The part of the polyline `points` between two places along it, in whichever order they are given.
#[must_use]
pub fn between_places(points: &[Vec3], from: f64, to: f64) -> Vec<Vec3> {
    let (low, high) = (from.min(to), from.max(to));
    let mut part = Vec::new();
    for (i, w) in points.windows(2).enumerate() {
        let [a, b] = w else { continue };
        let (start, end) = ((low - i as f64).max(0.0), (high - i as f64).min(1.0));
        if start <= end {
            part.extend([*a + (*b - *a) * start, *a + (*b - *a) * end]);
        }
    }
    part
}

/// The least distance between the segments from `a` to `b` and from `c` to `d`.
fn segments_apart([a, b]: [Vec3; 2], [c, d]: [Vec3; 2]) -> f64 {
    // At an end of one of them, or else inside both, at the common perpendicular's feet.
    let ends = a.dist_to_segment(c, d).min(b.dist_to_segment(c, d)).min(c.dist_to_segment(a, b)).min(d.dist_to_segment(a, b));
    let (u, v, w) = (b - a, d - c, a - c);
    let square = u.cross(v);
    let long = square.dot(square);
    if !(long > 0.0) {
        return ends;
    }
    let (s, t) = (v.cross(w).dot(square) / long, u.cross(w).dot(square) / long);
    if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) { ends.min((a + u * s).dist(c + v * t)) } else { ends }
}

/// The least distance between two polylines; infinite where one has no segment.
#[must_use]
pub fn polylines_apart(first: &[Vec3], second: &[Vec3]) -> f64 {
    let mut least = f64::INFINITY;
    for a in first.windows(2) {
        let [a, b] = a else { continue };
        for c in second.windows(2) {
            let [c, d] = c else { continue };
            least = least.min(segments_apart([*a, *b], [*c, *d]));
        }
    }
    least
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// Round a square, four curves. One place runs from 0 to 1.5 and the other stays at 1, so they meet
    /// at 1 / 1.5. A gap as small as a double tells apart is no meeting, nor are two places that run
    /// together.
    #[test]
    fn places_meet_where_they_change_order() {
        for closed in [false, true] {
            let at = guided_points_meet([[0.0, 1.5], [1.0, 1.0]], 4, closed).unwrap();
            assert!(matches!(at.as_slice(), [f] if (f - 2.0 / 3.0).abs() < 1e-15), "{at:?}");
            assert!(guided_points_meet([[0.0, 1.0 - f64::EPSILON], [1.0, 1.0]], 4, closed).unwrap().is_empty());
            assert!(guided_points_meet([[0.0, 1.0], [1.0, 2.0]], 4, closed).unwrap().is_empty());
        }
        // Across the seam: both by one curve, against each other, then side by side.
        assert_eq!(guided_points_meet([[3.5, 0.5], [0.5, 3.5]], 4, true).unwrap(), [0.5]);
        assert!(guided_points_meet([[3.5, 0.5], [3.75, 0.75]], 4, true).unwrap().is_empty());
        assert!((guided_place(3.5, 0.5, 0.75, 4) - 0.25).abs() < 1e-15);
        assert_eq!(guided_points_meet([[0.0, f64::NAN], [1.0, 1.0]], 4, true), None);
        assert_eq!(guided_points_meet([[0.0, 0.0], [1.0, 1.0]], 0, true), None);
    }

    /// Two lines 3 apart that cross seen from above, one of them bent; and the crossing of a plane
    /// nearest a point, of the two a bent line makes.
    #[test]
    fn polylines_are_as_far_apart_as_their_nearest_points() {
        let (along, over) = ([v(-5.0, 0.0, 0.0), v(5.0, 0.0, 0.0)], [v(1.0, -4.0, 3.0), v(1.0, 0.0, 3.0), v(1.0, 6.0, 3.0)]);
        assert!((polylines_apart(&along, &over) - 3.0).abs() < 1e-15);
        // the same line further on: 2 past the end of the first
        assert!((polylines_apart(&along, &[v(7.0, 0.0, 0.0), v(9.0, 0.0, 0.0)]) - 2.0).abs() < 1e-15);
        let bent = [v(0.0, 0.0, 0.0), v(0.0, 0.0, 10.0), v(8.0, 0.0, 0.0)];
        let (place, at) = crossing_near(&bent, v(4.0, 0.0, 5.0), Vec3::Z).unwrap();
        assert!((place - 1.5).abs() < 1e-15 && at.dist(v(4.0, 0.0, 5.0)) < 1e-15);
        assert_eq!(crossing_near(&bent, v(0.0, 0.0, 11.0), Vec3::Z), None);
        assert_eq!(between_places(&bent, 0.5, 1.5), [v(0.0, 0.0, 5.0), v(0.0, 0.0, 10.0), v(0.0, 0.0, 10.0), v(4.0, 0.0, 5.0)]);
    }
}
