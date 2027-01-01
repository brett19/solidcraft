//! A point against a segment in the plane, and the stretches of a polyline between its corners
//! ([`smooth_runs`]), and the points along a polyline by length ([`polyline_point_at`]): main's
//! `cad_geom::polyline`.

use solidcraft_values::{Vec2, Vec3};

use crate::det::DetMath;
use crate::vec::{Vec2Geom, Vec3Geom};
use crate::vector::{distance_along, length_and_unit};

/// The polyline's pieces, each from one point to the next.
fn pieces(line: &[Vec3]) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
    line.iter().copied().zip(line.iter().skip(1).copied())
}

fn is_finite(p: Vec3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

enum Segment {
    Zero,
    Finite(f64, Vec3),
    Overflow,
}

/// Segment length and unit direction, scaled so large finite segments do not overflow `l * l`.
fn segment_length_and_unit(a: Vec3, b: Vec3) -> Segment {
    let d = b - a;
    if !is_finite(d) {
        return Segment::Overflow;
    }
    match length_and_unit(d.into()) {
        Some((l, u)) if l.is_finite() => Segment::Finite(l, Vec3::from(u)),
        Some(_) => Segment::Overflow,
        None => Segment::Zero,
    }
}

fn total_length(line: &[Vec3]) -> Option<f64> {
    if !line.iter().all(|&p| is_finite(p)) {
        return None;
    }
    let mut total = 0.0;
    for (a, b) in pieces(line) {
        match segment_length_and_unit(a, b) {
            Segment::Finite(l, _) => total += l,
            Segment::Zero => {}
            Segment::Overflow => return None,
        }
    }
    (total > 0.0 && total.is_finite()).then_some(total)
}

fn scaled_dist(a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    if !is_finite(d) {
        return f64::INFINITY;
    }
    length_and_unit(d.into()).map_or(0.0, |(l, _)| l)
}

/// The point `t` of the way along polyline `line` (0 its first point, 1 its last), by length; `None`
/// for a line of no length, infinite length, or non-finite inputs.
#[must_use]
pub fn polyline_point_at(line: &[Vec3], t: f64) -> Option<Vec3> {
    if !t.is_finite() {
        return None;
    }
    let total = total_length(line)?;
    let goal = total * t.clamp(0.0, 1.0);
    let mut acc = 0.0;
    for (a, b) in pieces(line) {
        let Segment::Finite(l, _) = segment_length_and_unit(a, b) else {
            continue;
        };
        if acc + l >= goal {
            let frac = ((goal - acc) / l).clamp(0.0, 1.0);
            let p = a + (b - a) * frac;
            return is_finite(p).then_some(p);
        }
        acc += l;
    }
    line.last().copied()
}

/// How far along polyline `line` its point nearest `at` lies, as a part of its length (0 to 1);
/// `None` when the polyline has no length, infinite length, or non-finite inputs. A drawing leader
/// picked on an edge keeps this fraction so it follows the edge when the model changes.
#[must_use]
pub fn polyline_fraction_at(line: &[Vec3], at: Vec3) -> Option<f64> {
    if !is_finite(at) {
        return None;
    }
    let total = total_length(line)?;
    let (mut acc, mut best) = (0.0, None::<(f64, f64)>);
    for (a, b) in pieces(line) {
        let Segment::Finite(l, u) = segment_length_and_unit(a, b) else {
            continue;
        };
        let d = b - a;
        // Project onto the unit direction before dividing by `l` so large finite segments do not
        // overflow `l * l`.
        let raw_s = distance_along(at.into(), a.into(), u.into()) / l;
        if raw_s.is_nan() {
            acc += l;
            continue;
        }
        let s = raw_s.clamp(0.0, 1.0);
        let gap = scaled_dist(a + d * s, at);
        let frac = (acc + s * l) / total;
        if gap.is_finite() && frac.is_finite() && best.is_none_or(|(g, _)| gap < g) {
            best = Some((gap, frac));
        }
        acc += l;
    }
    best.map(|(_, f)| f.clamp(0.0, 1.0))
}

/// The stretches of `line` between its corners: where it turns by more than `turn` (radians) from
/// one piece to the next, one stretch ends and the next starts at that point. Points on top of the
/// one before them are left out, and so is a stretch of fewer than two points. A curve known only
/// as points is smooth between its corners, and a spline through all of them would round those off.
#[must_use]
pub fn smooth_runs(line: &[Vec3], turn: f64) -> Vec<Vec<Vec3>> {
    let least = turn.det_cos();
    let mut runs: Vec<Vec<Vec3>> = Vec::new();
    let mut run: Vec<Vec3> = Vec::new();
    let mut way: Option<Vec3> = None;
    for &p in line {
        let Some(&last) = run.last() else {
            run.push(p);
            continue;
        };
        let Some(next) = (p - last).normalized() else {
            continue;
        };
        if way.is_some_and(|way| way.dot(next) < least) {
            runs.push(std::mem::replace(&mut run, vec![last]));
        }
        run.push(p);
        way = Some(next);
    }
    if run.len() > 1 {
        runs.push(run);
    }
    runs
}

/// The distance from `p` to the segment from `a` to `b`.
#[must_use]
pub fn point_segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b - a;
    let l2 = ab.len2();
    let t = if l2 > 0.0 { ((p - a).dot(ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p - (a + ab * t)).len()
}

/// 1 when `p` is on the left of the segment from `a` to `b` or in line with it, else -1.
#[must_use]
pub fn segment_side(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    if (b - a).cross(p - a) >= 0.0 { 1.0 } else { -1.0 }
}

/// Whether `line`'s last point lies nearer to `at` than its first: the line runs toward `at`. `false`
/// for an empty line, for ends as far as each other, and for a NaN.
#[must_use]
pub fn ends_nearer(line: &[Vec3], at: Vec3) -> bool {
    match line {
        [first, .., last] => last.dist(at) < first.dist(at),
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::{ends_nearer, smooth_runs};
    use crate::det::DetMath;
    use solidcraft_values::Vec3;

    #[test]
    fn a_line_that_runs_toward_a_point_ends_nearer_to_it() {
        let p = |x: f64| Vec3::new(x, 1.0, 0.0);
        assert!(ends_nearer(&[p(9.0), p(20.0), p(2.0)], p(0.0)));
        assert!(!ends_nearer(&[p(2.0), p(20.0), p(9.0)], p(0.0)));
        assert!(!ends_nearer(&[p(2.0), p(-2.0)], p(0.0)));
        assert!(!ends_nearer(&[p(9.0), p(f64::NAN)], p(0.0)));
        assert!(!ends_nearer(&[p(9.0)], p(0.0)) && !ends_nearer(&[], p(0.0)));
    }

    /// #40200: a polyline of samples along an arc is one stretch, and one that turns a square
    /// corner is two that meet there. A point given twice is no corner, and points in one place are
    /// no stretch.
    #[test]
    fn a_polyline_breaks_at_its_corners_only() {
        let arc: Vec<Vec3> = (0..=18)
            .map(|i| {
                let t = f64::from(i) * 5.0_f64.to_radians();
                Vec3::new(10.0 * t.det_cos(), 10.0 * t.det_sin(), 0.0)
            })
            .collect();
        let turn = 30.0_f64.to_radians();
        assert_eq!(smooth_runs(&arc, turn), std::slice::from_ref(&arc));
        let corner = arc.last().copied().unwrap();
        let end = corner + Vec3::Z * 5.0;
        let mut bent = arc.clone();
        bent.extend([corner, end]);
        assert_eq!(smooth_runs(&bent, turn), [arc, vec![corner, end]]);
        assert!(smooth_runs(&[end, end], turn).is_empty());
    }
}
