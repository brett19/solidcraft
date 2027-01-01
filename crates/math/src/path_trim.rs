//! Moving the two ends of an open sketch path by a length along it: a rib's or web's path cut back
//! or run on ([`trim_open_path`]), and the way it leaves its ends ([`path_end_ray`]). Main has it in
//! cad-geom's `profile`.

use solidcraft_values::{Seg2, Vec2};

use crate::{PlaneGeom as _, Seg2Geom as _, Vec2Geom as _};

/// The outward tangent at an open path end, in space. The segments run in
/// traversal order. The second item of each pair identifies the source curve.
pub fn path_end_ray(
    plane: &solidcraft_values::Plane,
    path: &[(Seg2, usize)],
    start: bool,
) -> Option<(solidcraft_values::Vec3, solidcraft_values::Vec3)> {
    let (point, direction) = if start {
        let segment = path.first()?.0;
        (segment.start(), -segment.start_tangent())
    } else {
        let segment = path.last()?.0;
        (segment.end(), segment.end_tangent())
    };
    Some((plane.to_world(point), plane.dir_to_world(direction)))
}

// The generic splitter guards its parameter against the endpoints. A physical
// trim instead guards the retained length, which can span a much smaller parameter.
fn split_conic(a: Vec2, apex: Vec2, b: Vec2, w: f64, t: f64) -> (Seg2, Seg2) {
    // Homogeneous de Casteljau: (a, 1), (w·apex, w), (b, 1).
    let h = |p: Vec2, wt: f64| (p * wt, wt);
    let lerp = |x: (Vec2, f64), y: (Vec2, f64)| (x.0 * (1.0 - t) + y.0 * t, x.1 * (1.0 - t) + y.1 * t);
    let (p0, p1, p2) = (h(a, 1.0), h(apex, w), h(b, 1.0));
    let (q0, q1) = (lerp(p0, p1), lerp(p1, p2));
    let r = lerp(q0, q1);
    let pt = |x: (Vec2, f64)| x.0 / x.1.max(1e-300);
    let m = pt(r);
    (Seg2::Conic { a, apex: pt(q0), b: m, w: q0.1 / r.1.max(1e-300).sqrt() }, Seg2::Conic { a: m, apex: pt(q1), b, w: q1.1 / r.1.max(1e-300).sqrt() })
}

/// A large weight concentrates motion near the ends, and a tight turn can
/// nearly stop between quadrature nodes. Bound the quadrature error before
/// accepting each span. Two successive estimates can miss the same turn.
fn trim_length(segment: &Seg2) -> Option<f64> {
    fn refine(s: &Seg2, depth: u8, budget: &mut usize) -> Option<f64> {
        let Seg2::Conic { a, apex, b, w } = *s else {
            return Some(s.length());
        };
        let (p, q) = (apex - a, b - apex);
        let chord = a.dist(b);
        let polygon = p.len() + q.len();
        if !(w.is_finite() && w > 0. && polygon.is_finite() && chord.is_finite()) {
            return None;
        }
        // The chord and the control polygon enclose the length for positive weights.
        if polygon - chord <= 1e-13 {
            return Some((polygon + chord) * 0.5);
        }
        // u = 2t-1, d = (1+w)/2. The velocity is
        // [d(p+q) + w(q-p)u + (w-1)(p+q)u²/2] / [d - (w-1)u²/2]².
        // On |u| <= 4, limit each perturbation to 1/3 of the constant term.
        // The squared numerator then varies by at most 2/3 + 1/9, so speed
        // has an analytic square root branch and magnitude <= 3 chord/d.
        // In integrate(), each GL5 panel has half-width 1/16 in u and is
        // exact to degree 9. Cauchy's bound on the disk of radius 3 about
        // its centre gives total truncation error <= 6 chord/d / (48^10 * (1-1/48)).
        // Rebase each span so small controls keep their precision far from the origin.
        let local = Seg2::Conic { a: Vec2::ZERO, apex: p, b: b - a, w };
        let d = (1. + w) * 0.5;
        if 4. * w * (q - p).len() + 8. * (w - 1.).abs() * chord <= d * chord / 3. {
            return Some(local.length().clamp(chord, polygon.max(chord)));
        }
        let next = depth.checked_sub(1)?;
        *budget = budget.checked_sub(1)?;
        let (left, right) = local.split_at(0.5);
        Some(refine(&left, next, budget)? + refine(&right, next, budget)?)
    }
    refine(segment, 40, &mut 2048)
}

/// Invert from the nearer end in parameter space. On an asymmetric conic
/// half the length can be very close to t = 1, where bisection loses digits.
fn trim_conic_start(s: &Seg2, length: f64, distance: f64) -> Option<Seg2> {
    if distance <= 0. {
        return Some(*s);
    }
    let from_end = distance > trim_length(&s.split_at(0.5).0)?;
    let target = if from_end { length - distance } else { distance };
    let oriented = if from_end { s.reversed() } else { *s };
    let Seg2::Conic { a, apex, b, w } = oriented else {
        return None;
    };
    let (mut lo, mut hi) = (0., 0.5);
    for _ in 0..96 {
        let mid = 0.5 * (lo + hi);
        let prefix = split_conic(Vec2::ZERO, apex - a, b - a, w, mid).0;
        let measured = trim_length(&prefix)?;
        if (measured - target).abs() <= 1e-12 || mid == lo || mid == hi {
            let (left, right) = split_conic(a, apex, b, w, mid);
            return Some(if from_end { left.reversed() } else { right });
        }
        if measured < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    None
}

/// Trim an open path by arc length at its two ends. A negative distance adds
/// a straight tangent. The retained pieces keep their curve index. No path
/// remains when the two inward trims consume its length.
pub fn trim_open_path(path: &[(Seg2, usize)], [start, end]: [f64; 2]) -> Option<Vec<(Seg2, usize)>> {
    // Speed is constant along a line or an arc. For the other spans invert the
    // integral of the speed by bisection, retaining the curve itself via part().
    let parameter = |s: &Seg2, length: f64, distance: f64| {
        if distance <= 0. {
            return 0.;
        }
        if distance >= length {
            return 1.;
        }
        if matches!(s, Seg2::Line { .. } | Seg2::Arc { .. }) {
            return distance / length;
        }
        let (mut lo, mut hi) = (0., 1.);
        for _ in 0..52 {
            let mid = 0.5 * (lo + hi);
            if s.part(0., mid).length() < distance {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    };
    let &(first, first_id) = path.first()?;
    let &(last, last_id) = path.last()?;
    let (a, b) = (first.start(), last.end());
    if !start.is_finite() || !end.is_finite() || a.dist(b) <= 1e-6 {
        return None;
    }
    let lengths = path.iter().map(|(seg, _)| trim_length(seg)).collect::<Option<Vec<_>>>()?;
    let total: f64 = lengths.iter().sum();
    let (from, to) = (start.max(0.), total - end.max(0.));
    if !total.is_finite() || to - from <= crate::sketch::DIRECTION_EPS {
        return None;
    }
    let mut kept = Vec::new();
    let mut at = 0.;
    for ((segment, id), length) in path.iter().zip(lengths) {
        let next = at + length;
        if next.min(to) > at.max(from) && matches!(segment, Seg2::Conic { .. }) {
            let left = (from - at).max(0.);
            let right = (next - to).max(0.);
            let part = trim_conic_start(segment, length, left)?;
            let kept_part = trim_conic_start(&part.reversed(), length - left, right)?.reversed();
            kept.push((kept_part, *id));
        } else if next.min(to) > at.max(from) {
            let lo = if from <= at { 0. } else { parameter(segment, length, from - at) };
            let hi = if to >= next { 1. } else { parameter(segment, length, to - at) };
            kept.push((segment.part(lo, hi), *id));
        }
        at = next;
    }
    // Lengthen an existing straight span directly, leaving one face along its side.
    // A curved end gets a separate straight tangent.
    if start < 0. {
        let tip = a + first.start_tangent() * start;
        if let Some((Seg2::Line { a, .. }, _)) = kept.first_mut() {
            *a = tip;
        } else {
            kept.insert(0, (Seg2::Line { a: tip, b: a }, first_id));
        }
    }
    if end < 0. {
        let tip = b - last.end_tangent() * end;
        if let Some((Seg2::Line { b, .. }, _)) = kept.last_mut() {
            *b = tip;
        } else {
            kept.push((Seg2::Line { a: b, b: tip }, last_id));
        }
    }
    Some(kept)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    #[test]
    fn trim_open_path_inverts_a_translated_asymmetric_conic() {
        // A straight run with a highly nonuniform parameter. Even at a
        // quarter of its length the parameter is almost 1.
        let run = Seg2::Conic { a: Vec2::new(1e6, 0.), apex: Vec2::new(1e6 + 1., 0.), b: Vec2::new(1e6 + 1001., 0.), w: 1e8 };
        let kept = trim_open_path(&[(run, 0)], [251., 0.]).unwrap();
        let at = kept[0].0.start();
        assert!((at.x - (1e6 + 251.)).abs() < 1e-9, "{at:?}");
    }

    #[test]
    fn trim_open_path_preserves_a_short_conic_remainder() {
        let quarter =
            Seg2::Conic { a: Vec2::new(1000., 0.), apex: Vec2::new(1000., 1000.), b: Vec2::new(0., 1000.), w: std::f64::consts::FRAC_1_SQRT_2 };
        let path = [(quarter, 0)];
        let length = 1000. * FRAC_PI_2;
        // The last 1e-7 mm of the circle lies inside the
        // generic split's parameter guard, but exceeds the geometric cutoff.
        let rem = 1e-7;
        for cuts in [[length - rem, 0.], [0., length - rem]] {
            let kept = trim_open_path(&path, cuts).unwrap();
            let chord = kept[0].0.start().dist(kept[0].0.end());
            assert!((chord - rem).abs() < 1e-9, "{chord}");
        }
        assert!(trim_open_path(&path, [length, 0.]).is_none());
    }

    #[test]
    fn trim_open_path_preserves_a_nearly_stationary_turn() {
        let turn = Seg2::Conic { a: Vec2::ZERO, apex: Vec2::new(10., 1e-6), b: Vec2::new(1., 0.), w: 1. };
        // x(t) = 20 t - 19 t². Its total variation is a strict lower bound.
        // |y'| <= 2e-6, so the excess speed is <= min(2e-6, 2e-12 / |x'|).
        // Integrating on either side of |x'| = 1e-6 gives less than 2e-12.
        let lower = 200. / 19. - 1.;
        let kept = trim_open_path(&[(turn, 0)], [lower - 1e-8, 0.]).unwrap();
        let rem = kept[0].0.start().dist(kept[0].0.end());
        assert!((rem - 1e-8).abs() < 1e-9, "{rem}");
    }

    #[test]
    fn trim_open_path_resolves_a_heavily_weighted_conic() {
        let curve = Seg2::Conic { a: Vec2::ZERO, apex: Vec2::new(0., 10.), b: Vec2::new(10., 10.), w: 1000. };
        let path = [(curve, 0)];
        // Each coordinate increases. Up to the midpoint (d, 10-d) the length
        // lies between its vertical rise 10-d and its Manhattan distance 10.
        // After 10 mm we have passed that point by at most d.
        let d = 5. / 1001.;
        let kept = trim_open_path(&path, [10., 0.]).unwrap();
        let p = kept[0].0.start();
        assert!((d..=2. * d).contains(&p.x) && p.y >= 10. - d, "{p:?}");
        assert!(trim_open_path(&path, [9.99, 9.99]).is_some());
        assert!(trim_open_path(&path, [10., 10.]).is_none());
    }

    #[test]
    fn trim_open_path_crosses_spans_and_keeps_the_arc() {
        let path = [
            (Seg2::Line { a: Vec2::new(10., -4.), b: Vec2::new(10., 0.) }, 7),
            (Seg2::Arc { center: Vec2::ZERO, radius: 10., start: 0., sweep: FRAC_PI_2 }, 9),
        ];
        let kept = trim_open_path(&path, [6., 3.]).unwrap();
        assert!(matches!(kept.as_slice(), [(Seg2::Arc { .. }, 9)]));
        assert!((kept[0].0.length() - (10. * FRAC_PI_2 - 5.)).abs() < 1e-10);
        assert!(trim_open_path(&path, [10., 10.]).is_none());
        let extended = trim_open_path(&path, [-2., 0.]).unwrap();
        assert_eq!(extended.len(), 2);
        assert_eq!(extended[0].0.start(), Vec2::new(10., -6.));

        // The same quarter circle as a rational quadratic has nonuniform speed.
        // Both distances are arc lengths even when they trim the same span.
        let quarter = Seg2::Conic { a: Vec2::new(10., 0.), apex: Vec2::new(10., 10.), b: Vec2::new(0., 10.), w: std::f64::consts::FRAC_1_SQRT_2 };
        let conic = trim_open_path(&[(quarter, 9)], [2., 3.]).unwrap();
        assert!(conic[0].0.start().dist(kept[0].0.start()) < 1e-10);
        assert!(conic[0].0.end().dist(kept[0].0.end()) < 1e-10);
    }
}
