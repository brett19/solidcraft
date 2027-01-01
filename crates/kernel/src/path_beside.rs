//! Whether one path runs beside another at a constant distance (main's `cad_geom::path`, #12106).

use solidcraft_math::Vec3Geom as _;
use solidcraft_values::Vec3;

use crate::PathSeg;
use crate::build::rotate_about;

/// Whether `rail` runs beside `path` at one distance all along it, within `tol`, from either of its
/// ends: segment for segment a parallel line, or an arc about the same axis turning by the same
/// angle, each starting and ending square across from the path's. A section carried along the path
/// square to it then keeps its place against the rail. The rail's first and last lines may run on
/// past the path's ends. `false` for free-form segments.
#[must_use]
pub fn runs_beside(path: &[PathSeg], rail: &[PathSeg], tol: f64) -> bool {
    let turned: Vec<PathSeg> = rail.iter().rev().map(PathSeg::reversed).collect();
    runs_beside_from(path, rail, tol) || runs_beside_from(path, &turned, tol)
}

fn runs_beside_from(path: &[PathSeg], rail: &[PathSeg], tol: f64) -> bool {
    let last = path.len().saturating_sub(1);
    // The rail's place beside the path where the path starts, carried along it: every end is held to
    // this one, so what is within `tol` on each of many spans can't add up along them.
    let mut place: Option<Vec3> = None;
    let joined = |r: &[PathSeg]| match r {
        [one, next] => (next.start() - one.end()).len() <= tol,
        _ => false,
    };
    // (written so that a NaN is no match)
    let mut beside = |i: usize, p: &PathSeg, q: &PathSeg| -> Option<bool> {
        let plain = |s: &PathSeg| match *s {
            PathSeg::Curve { plane, seg } => PathSeg::of_sketch(&plane, &seg),
            other => other,
        };
        let (p, q) = (plain(p), plain(q));
        let (t0, t1) = p.tangents()?;
        let (from, to) = (q.start() - p.start(), q.end() - p.end());
        let (behind, past) = (from.dot(t0), to.dot(t1));
        let (from, to) = (from - t0 * behind, to - t1 * past);
        let before = *place.get_or_insert(from);
        let after = match p {
            PathSeg::Arc { axis, angle, .. } => rotate_about(before, Vec3::ZERO, axis.normalized()?, angle),
            _ => before,
        };
        place = Some(after);
        let held = (from - before).len() <= tol && (to - after).len() <= tol;
        let runs = match (p, q) {
            (PathSeg::Line { .. }, PathSeg::Line { .. }) => {
                let starts = behind.abs() <= tol || (i == 0 && behind < 0.0);
                let ends = past.abs() <= tol || (i == last && past > 0.0);
                starts && ends
            }
            (PathSeg::Arc { center, axis, angle, .. }, PathSeg::Arc { center: other, axis: about, angle: turn, a }) => {
                let (k, about) = (axis.normalized()?, about.normalized()?);
                let same_way = k.dot(about);
                let turn = if same_way < 0.0 { -turn } else { turn };
                let radius = k.cross(a - center).len();
                k.cross(about).len() * radius <= tol
                    && k.cross(other - center).len() <= tol
                    && (turn - angle).abs() * radius <= tol
                    && behind.abs() <= tol
                    && past.abs() <= tol
            }
            _ => false,
        };
        Some(held && runs)
    };
    !path.is_empty()
        && path.len() == rail.len()
        && rail.windows(2).all(joined)
        && path.iter().zip(rail).enumerate().all(|(i, (p, q))| beside(i, p, q) == Some(true))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Along x to (40, 0), a quarter turn of radius 20 about (40, 20) and on along y to (60, 40): the
    /// outline 8 inside it, a radius of 12, runs beside it from either end, and so does one 3 above.
    /// Its first line may start before the path. A turn of radius 13 about the same centre doesn't
    /// meet the lines, a last line that stops 1 short ends too early, and a rail that leaves the path
    /// by 0.1 over a line, or comes in more pieces, is not beside it.
    #[test]
    fn an_outline_inside_a_path_runs_beside_it() {
        let outline = |inside: f64, up: f64, before: f64, end: f64, out: f64| {
            let p = |x: f64, y: f64| Vec3::new(x, y, up);
            let bend = p(40.0, inside);
            vec![
                PathSeg::Line { a: p(-before, inside + out), b: bend },
                PathSeg::Arc { a: bend, center: p(40.0, 20.0), axis: Vec3::new(0.0, 0.0, 1.0), angle: std::f64::consts::FRAC_PI_2 },
                PathSeg::Line { a: p(60.0 - inside, 20.0), b: p(60.0 - inside, end) },
            ]
        };
        let path = outline(0.0, 0.0, 0.0, 40.0, 0.0);
        let back = |rail: &[PathSeg]| -> Vec<PathSeg> { rail.iter().rev().map(PathSeg::reversed).collect() };
        for rail in [outline(8.0, 0.0, 0.0, 40.0, 0.0), outline(8.0, 3.0, 5.0, 40.0, 0.0), outline(-8.0, 0.0, 0.0, 41.0, 0.0)] {
            assert!(runs_beside(&path, &rail, 1e-6), "{rail:?}");
            assert!(runs_beside(&path, &back(&rail), 1e-6), "{rail:?}");
            assert!(runs_beside(&back(&path), &rail, 1e-6), "{rail:?}");
        }
        let mut tight = outline(8.0, 0.0, 0.0, 40.0, 0.0);
        if let Some(PathSeg::Arc { a, .. }) = tight.get_mut(1) {
            a.y -= 1.0;
        }
        let whole = outline(8.0, 0.0, 0.0, 40.0, 0.0);
        for rail in [
            tight,
            outline(8.0, 0.0, 0.0, 39.0, 0.0),
            outline(8.0, 0.0, 0.0, 40.0, 0.1),
            outline(f64::NAN, 0.0, 0.0, 40.0, 0.0),
            whole.get(..2).unwrap().to_vec(),
            Vec::new(),
        ] {
            assert!(!runs_beside(&path, &rail, 1e-6), "{rail:?}");
        }
        assert!(!runs_beside(&[], &[], 1e-6));
    }

    /// A rail that leaves the path by less than the tolerance on each of 1,000 lines is 0.005 off at
    /// the end: not beside it. One a constant distance away is, over as many lines.
    #[test]
    fn small_drifts_along_a_rail_add_up() {
        let chain = |away: f64, drift: f64| -> Vec<PathSeg> {
            let p = |i: u32| Vec3::new(f64::from(i), away + drift * f64::from(i), 0.0);
            (0..1000).map(|i| PathSeg::Line { a: p(i), b: p(i + 1) }).collect()
        };
        let path = chain(0.0, 0.0);
        assert!(runs_beside(&path, &chain(1.0, 0.0), 1e-5));
        assert!(!runs_beside(&path, &chain(1.0, 5e-6), 1e-5));
        assert!(!runs_beside(&path, &chain(1.0, -5e-6), 1e-5));
    }

    /// The same round twenty quarter turns: a rail whose turns are each 5e-6 wider than the one
    /// before ends 1e-4 off.
    #[test]
    fn small_drifts_along_a_coil_add_up() {
        let coil = |radius: f64, drift: f64| -> Vec<PathSeg> {
            let mut at = Vec3::new(radius, 0.0, 0.0);
            let mut center = Vec3::ZERO;
            let axis = Vec3::new(0.0, 0.0, 1.0);
            (0..20)
                .map(|_| {
                    let turn = PathSeg::Arc { a: at, center, axis, angle: std::f64::consts::FRAC_PI_2 };
                    at = turn.end();
                    // the next turn's centre moves back from its start, which makes it wider
                    center = center + (center - at) * (drift / (center - at).len());
                    turn
                })
                .collect()
        };
        let path = coil(20.0, 0.0);
        assert!(runs_beside(&path, &coil(12.0, 0.0), 1e-5));
        assert!(!runs_beside(&path, &coil(12.0, 5e-6), 1e-5));
    }
}
