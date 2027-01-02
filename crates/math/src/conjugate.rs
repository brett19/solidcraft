//! The axes of an ellipse given by two conjugate semi-diameters, as any affine map of a circle or an
//! ellipse gives it.
use std::f64::consts::TAU;

use solidcraft_values::Vec3;

use crate::{Vec3Geom, det};

/// An ellipse's semi-axes, and where its own angle starts on the curve it was made from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SemiAxes {
    /// The unit direction of the longer semi-axis.
    pub major: Vec3,
    /// The unit direction of the shorter one, square to `major`: the way the angle turns to.
    pub minor: Vec3,
    /// The lengths of the two.
    pub radii: [f64; 2],
    /// The angle from `major` is the given curve's angle less this (radians).
    pub ahead: f64,
}

/// The semi-axes of the ellipse `cos t u + sin t w` about its centre. `None` where `u` and `w` span no
/// plane: the shorter semi-axis is under 64 ε of the longer.
///
/// With `t = s + q` the curve is `cos s P + sin s Q`, where `P = cos q u + sin q w` and
/// `Q = cos q w - sin q u`, and `P·Q = 0` when `tan 2q = 2 u·w / (u·u - w·w)`: `P` and `Q` are then
/// its semi-axes, `P` the longer for the `q` of `atan2`.
#[must_use]
pub fn semi_axes(u: Vec3, w: Vec3) -> Option<SemiAxes> {
    // Over the longer of the two, so that no square overflows or vanishes.
    let size = u.len().max(w.len());
    if !(size > 0.0 && size.is_finite()) {
        return None;
    }
    let (u, w) = (u * (1.0 / size), w * (1.0 / size));
    let ahead = 0.5 * det::atan2(2.0 * u.dot(w), u.dot(u) - w.dot(w));
    let (sin, cos) = det::sin_cos(ahead);
    let (p, q) = (u * cos + w * sin, w * cos - u * sin);
    let long = p.len();
    let major = p * (1.0 / long);
    // Square to the major axis again: what rounding leaves along it is small beside the major axis, but
    // not beside a minor axis much shorter than it.
    let square = q - major * q.dot(major);
    let short = square.len();
    if !(short > 64.0 * f64::EPSILON * long) {
        return None;
    }
    let y = square * (1.0 / short);
    let y = y - major * y.dot(major);
    Some(SemiAxes { major, minor: y * (1.0 / y.len()), radii: [size * long, size * short], ahead })
}

/// The interval `[start, end]` of angles less `ahead`, moved by whole turns to start in [0, 2π). A start
/// that is a whole number of turns but for the rounding of these sums is 0, whichever side of it the
/// rounding puts it.
#[must_use]
pub fn first_turn([start, end]: [f64; 2], ahead: f64) -> [f64; 2] {
    let rounding = 4.0 * f64::EPSILON * (start.abs() + ahead.abs() + TAU);
    let from = start - ahead;
    let turns = ((from + rounding) / TAU).floor() * TAU;
    let first = from - turns;
    [if first <= rounding { 0.0 } else { first }, end - ahead - turns]
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    /// Two conjugate semi-diameters of the ellipse 5 by 2 in a tilted plane, taken at several angles:
    /// the axes come back, and every point of the curve is where its angle less `ahead` puts it.
    #[test]
    fn conjugate_semi_diameters_give_the_axes_and_the_angle() {
        let (x, y) = (Vec3::new(0.6, 0.0, 0.8), Vec3::new(0.0, 1.0, 0.0));
        let at = |t: f64| x * (5.0 * det::cos(t)) + y * (2.0 * det::sin(t));
        for start in [0.0, 0.3, 1.2, PI / 2.0, 2.5, 4.0] {
            let found = semi_axes(at(start), at(start + PI / 2.0)).unwrap();
            assert!((found.radii[0] - 5.0).abs() < 1e-12 && (found.radii[1] - 2.0).abs() < 1e-12, "{start}: {found:?}");
            assert!(found.major.dot(found.minor).abs() < 1e-15, "{start}: {found:?}");
            for t in [0.0, 0.7, 2.0, 5.0] {
                let s = t - found.ahead;
                let p = found.major * (found.radii[0] * det::cos(s)) + found.minor * (found.radii[1] * det::sin(s));
                assert!((p - at(start + t)).len() < 1e-12, "{start}, {t}: {p:?}");
            }
        }
    }

    #[test]
    fn a_flattened_curve_has_no_axes() {
        assert_eq!(semi_axes(Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)), None);
        assert_eq!(semi_axes(Vec3::ZERO, Vec3::ZERO), None);
    }

    /// 2.0 to 3.5 less π wraps to the end of the turn, a start a rounding either side of a whole turn
    /// is 0, and one within the turn stays; the length is kept.
    #[test]
    fn an_interval_starts_in_the_first_turn() {
        for (interval, ahead, want) in [
            ([2.0, 3.5], PI, [2.0 + PI, 3.5 + PI]),
            ([0.0, 1.5], 2.0, [TAU - 2.0, TAU - 0.5]),
            ([3.0, 4.0], 1.0, [2.0, 3.0]),
            ([20.0, 21.0], 1.0, [19.0 - 3.0 * TAU, 20.0 - 3.0 * TAU]),
            ([1.0, 2.0], 1f64.next_up(), [0.0, 1.0]),
            ([1f64.next_up(), 2.0], 1.0, [0.0, 1.0]),
            ([TAU.next_down(), 7.0], 0.0, [0.0, 7.0 - TAU]),
        ] {
            let got = first_turn(interval, ahead);
            assert!((0.0..TAU).contains(&got[0]), "{interval:?}: {got:?}");
            assert!(want[0] != 0.0 || got[0] == 0.0, "{interval:?}: {got:?}");
            for (got, want) in got.iter().zip(want) {
                assert!((got - want).abs() < 1e-14, "{interval:?}: {got} vs {want}");
            }
        }
    }
}
