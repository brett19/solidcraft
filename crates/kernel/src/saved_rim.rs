//! The points SolidCraft 0.69.0 put along the rim of a flat face, for the joints it saved at the
//! face's centre (#39653). It read that centre off the face's mesh, whose corners are these points,
//! so a joint it saved stays where it was only on the same ones.
//!
//! The rule: an edge is halved at the middle of its parameter until each chord is within the
//! tolerance of it at its quarter points, is no longer than asked and spans no more than a quarter
//! turn. A circle's and an ellipse's parameter is that of the rational quarter arcs they were held as
//! ([`quarter_param`]), so half a chord's parameter is not quite half its angle.

use std::f64::consts::FRAC_PI_2;

use solidcraft_math::det;
use solidcraft_math::vec_geom::Vec3Geom;
use solidcraft_values::Vec3;

/// The most of its curve's turn one chord may span: a quarter turn, with rounding room.
const QUARTER_TURN: f64 = FRAC_PI_2 * (1.0 + 1e-9);
/// Deepest halving of one chord.
const MAX_DEPTH: u32 = 24;
/// The most points on one edge. An edge that asks for more gives none.
const MAX_POINTS: usize = 20_000;
/// Rounding room on a quarter's end, in quarters.
const SLACK: f64 = 1e-12;

/// The parameter of angle `theta` (radians from the axis the quarters start at): its quarter's
/// number, and the parameter in 0..1 of the rational quadratic arc over that quarter.
#[must_use]
pub(crate) fn quarter_param(theta: f64) -> f64 {
    let quarter = (theta / FRAC_PI_2 + SLACK).floor();
    let (sin, cos) = det::sin_cos((theta - quarter * FRAC_PI_2).clamp(0.0, FRAC_PI_2));
    // The arc's point is along (1 - u)² + √2 u (1 - u), √2 u (1 - u) + u²: a quadratic in u.
    let rise = std::f64::consts::FRAC_1_SQRT_2 * (1.0 - cos + sin);
    quarter + rise / (cos + rise)
}

/// The angle (radians) at parameter `s` of the quarter arcs: the inverse of [`quarter_param`].
#[must_use]
pub(crate) fn quarter_angle(s: f64) -> f64 {
    let quarter = s.floor();
    let u = s - quarter;
    let middle = std::f64::consts::SQRT_2 * u * (1.0 - u);
    quarter * FRAC_PI_2 + det::atan2(middle + u * u, middle + (1.0 - u) * (1.0 - u))
}

/// What the points along one edge keep to.
pub(crate) struct RimRules<'a> {
    /// The farthest a chord may lie from the edge (mm).
    pub(crate) tolerance: f64,
    /// The longest chord (mm); infinite for none.
    pub(crate) longest: f64,
    /// Whether the edge starts and ends at one point: it is then halved from four chords, not one.
    pub(crate) closed: bool,
    /// Whether the edge between two parameters leaves the chord between their two points where its
    /// quarter points do not show it (a narrow bump of a spline).
    pub(crate) strays: &'a dyn Fn([f64; 2], [Vec3; 2]) -> bool,
}

/// The points 0.69.0 put along the edge `at` runs over `span`, its two ends included. `None` where
/// the edge has no point at a parameter, or for more points than it took.
#[must_use]
pub(crate) fn rim_points(at: &dyn Fn(f64) -> Option<Vec3>, span: [f64; 2], rules: &RimRules<'_>) -> Option<Vec<Vec3>> {
    let [t0, t1] = span;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0 && rules.tolerance > 0.0) {
        return None;
    }
    let first: u32 = if rules.closed { 4 } else { 1 };
    let start = |i: u32| t0 + (t1 - t0) * f64::from(i) / f64::from(first);
    let mut points = vec![at(t0)?];
    // The chords still to look at, the next one last.
    let mut open: Vec<([f64; 2], u32)> = (0..first).rev().map(|i| ([start(i), start(i + 1)], 0)).collect();
    while let Some(([a, b], depth)) = open.pop() {
        let (from, to) = (*points.last()?, at(b)?);
        let middle = 0.5 * (a + b);
        let quarters = [at(a + 0.25 * (b - a))?, at(middle)?, at(a + 0.75 * (b - a))?];
        let sag = quarters.iter().map(|q| q.dist_to_segment(from, to)).fold(0.0, f64::max);
        let [_, half, _] = quarters;
        let (one, two) = (half - from, to - half);
        // The two half chords of an arc differ in direction by half its turn.
        let turn = 2.0 * det::atan2(one.cross(two).len(), one.dot(two));
        let fits = sag <= rules.tolerance && from.dist(to) <= rules.longest * (1.0 + 1e-9) && turn <= QUARTER_TURN;
        if depth >= MAX_DEPTH || (fits && !(rules.strays)([a, b], [from, to])) {
            points.push(to);
            if points.len() > MAX_POINTS {
                return None;
            }
        } else {
            open.push(([middle, b], depth + 1));
            open.push(([a, middle], depth + 1));
        }
    }
    Some(points)
}

/// The longest chord 0.69.0 put beside a face whose normal turns `curvature` (1/mm) at most, on a
/// body `extent` mm across at a chord tolerance (mm).
#[must_use]
pub(crate) fn longest_chord(curvature: f64, extent: f64, tolerance: f64) -> f64 {
    let most = (extent * 0.2).max(tolerance);
    if !(curvature.is_finite() && curvature > 0.0) {
        return most;
    }
    let across = (8.0 * tolerance / curvature).sqrt();
    most.min((2.0 * across).max(0.25 * most)).max(tolerance)
}

/// The centre of the area the closed `loops` enclose in the plane square to `normal`: a loop round
/// a hole runs the other way than the one round the face. `None` for no area.
#[must_use]
pub(crate) fn loops_centre(loops: &[Vec<Vec3>], normal: Vec3) -> Option<Vec3> {
    let origin = *loops.first()?.first()?;
    let (mut twice, mut sum) = (0.0, Vec3::ZERO);
    for points in loops {
        for (a, b) in points.iter().zip(points.iter().cycle().skip(1)) {
            let (a, b) = (*a - origin, *b - origin);
            let area = a.cross(b).dot(normal);
            twice += area;
            sum += (a + b) * area;
        }
    }
    let centre = origin + sum * (1.0 / (3.0 * twice));
    (twice != 0.0 && centre.is_finite()).then_some(centre)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    #[test]
    fn a_quarter_arcs_parameter_and_angle_are_inverse() {
        for i in -40..80 {
            let theta = f64::from(i) * 0.1;
            assert!((quarter_angle(quarter_param(theta)) - theta).abs() < 1e-12, "{theta}");
        }
        // The arc's ends and its middle by symmetry; its point at u = 1/4 by its definition:
        // (9 + 3√2, 1 + 3√2) / 16 from the centre, up to its length.
        assert!((quarter_param(FRAC_PI_2 * 2.5) - 2.5).abs() < 1e-14);
        let r = 3.0 * std::f64::consts::SQRT_2;
        assert!((quarter_angle(0.25) - det::atan2(1.0 + r, 9.0 + r)).abs() < 1e-14);
    }

    /// The half disc of #39653: radius 500, its rim cut at the circle's start, 0.6131 rad round, and
    /// a 5 mm thick plate's tolerance of 0.2 % of its diagonal. 0.69.0 measured the centre at
    /// (0.034279667, 211.771690495).
    #[test]
    fn the_half_disc_of_radius_500_has_the_centre_0_69_0_measured() {
        let seam = det::atan2(0.5754056122601738, 0.8178681931579774);
        let pi = std::f64::consts::PI;
        let at = |s: f64| {
            let (sin, cos) = det::sin_cos(quarter_angle(s) + seam);
            Some(Vec3::new(500.0 * cos, 500.0 * sin, 0.0))
        };
        let rules = RimRules { tolerance: 2.236, longest: f64::INFINITY, closed: false, strays: &|_, _| false };
        let rim =
            [[2.0 * pi - seam, 2.0 * pi], [0.0, pi - seam]].map(|[a, b]| rim_points(&at, [quarter_param(a), quarter_param(b)], &rules).unwrap());
        let points: Vec<Vec3> = rim.concat();
        assert_eq!(points.len(), 22, "4 chords and 16, each edge with both its ends");
        let centre = loops_centre(&[points], Vec3::Z).unwrap();
        assert!((centre - Vec3::new(0.034_279_667, 211.771_690_495, 0.0)).len() < 2e-9, "{centre:?}");
    }

    #[test]
    fn a_hole_moves_the_centre_away_from_it() {
        let square =
            |x: f64, y: f64, s: f64| vec![Vec3::new(x, y, 1.0), Vec3::new(x + s, y, 1.0), Vec3::new(x + s, y + s, 1.0), Vec3::new(x, y + s, 1.0)];
        let mut hole = square(1.0, 1.0, 2.0);
        hole.reverse();
        // 100 mm² about (5, 5) less 4 mm² about (2, 2).
        let centre = loops_centre(&[square(0.0, 0.0, 10.0), hole], Vec3::Z).unwrap();
        assert!((centre - Vec3::new(492.0 / 96.0, 492.0 / 96.0, 1.0)).len() < 1e-12, "{centre:?}");
    }
}
