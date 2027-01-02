//! Sketch intervals of weighted splines that have no exact Bézier or conic representation.

use std::sync::Arc;

use scx_curve::Curve;
use scx_nurbs::{KnotVector, NurbsCurve};
use solidcraft_geom::bspline::{HPoint, segment};
use solidcraft_sketch::{CurveKind, Nurbs, Sketch};
use solidcraft_values::Vec2;

use crate::Result;
use crate::params::bad;

/// Use a unit knot domain so a native query and a sketch interval use the same parameter.
/// A weighted spline with no exact `Seg2` form, as a rational curve on the sketch plane; a
/// common weight scale keeps the shape and the homogeneous coordinates finite.
pub(super) fn record(sk: &Sketch, ci: usize) -> Option<Curve> {
    let CurveKind::Spline { pts, control: true, degree, periodic: false, nurbs: Some(nurbs), .. } = &sk.curves.get(ci)?.kind else { return None };
    let points = pts.iter().map(|p| sk.point(*p)).collect::<Option<Vec<_>>>()?;
    if *degree == 2 || !nurbs.weights.windows(2).any(|pair| pair[0] != pair[1]) {
        return None;
    }
    nurbs.check(points.len(), *degree).ok()?;
    let d = usize::from(*degree);
    let (lo, hi) = (*nurbs.knots.get(d)?, *nurbs.knots.get(points.len())?);
    let knots: Vec<f64> = nurbs.knots.iter().map(|t| (t - lo) / (hi - lo)).collect();
    let scale = nurbs.weights.iter().copied().fold(0.0, f64::max);
    let homogeneous: Vec<[f64; 4]> = points
        .iter()
        .zip(&nurbs.weights)
        .map(|(p, w)| {
            let w = w / scale;
            [p.x * w, p.y * w, 0.0, w]
        })
        .collect();
    of_homogeneous(d, knots, &homogeneous).ok()
}

/// A rational curve of `degree` on `knots` with homogeneous control points `[wx, wy, wz, w]`.
fn of_homogeneous(degree: usize, knots: Vec<f64>, homogeneous: &[[f64; 4]]) -> std::result::Result<Curve, String> {
    let kv = KnotVector::new(degree, knots).map_err(|e| e.to_string())?;
    let weighted = homogeneous.iter().map(|&[x, y, z, _]| [x, y, z]).collect();
    let weights = homogeneous.iter().map(|h| h[3]).collect();
    Ok(Curve::Nurbs(Arc::new(NurbsCurve::from_homogeneous(kv, weighted, weights).map_err(|e| e.to_string())?)))
}

/// A rational curve's degree, knots and homogeneous control points; `None` for any other curve.
fn homogeneous_of(curve: &Curve) -> Option<(usize, Vec<f64>, Vec<[f64; 4]>)> {
    let Curve::Nurbs(n) = curve else { return None };
    let (weighted, weights) = (n.weighted_points()?, n.weights()?);
    let h = weighted.iter().zip(weights).map(|(&[x, y, z], &w)| [x, y, z, w]).collect();
    Some((n.degree(), n.knots().to_vec(), h))
}

/// [`record`] where it lies in space: the curve on the sketch's `plane`.
pub(super) fn record_in_space(sk: &Sketch, ci: usize, plane: &solidcraft_values::Plane) -> Option<Curve> {
    let (degree, knots, homogeneous) = homogeneous_of(&record(sk, ci)?)?;
    let placed = |[x, y, _, w]: [f64; 4]| solidcraft_math::sketch::plane_to_world_weighted(plane, Vec2::new(x / w, y / w), w);
    let homogeneous: Vec<[f64; 4]> = homogeneous.into_iter().map(placed).collect();
    of_homogeneous(degree, knots, &homogeneous).ok()
}

/// Keep the actual boundary parameter, including one very near an interior knot.
fn subcurve(curve: &Curve, a: f64, b: f64, cmd: &str) -> Result<Curve> {
    let Some((degree, knots, homogeneous)) = homogeneous_of(curve) else { return Err(bad(cmd, "expected a rational sketch spline")) };
    let controls: Vec<_> = homogeneous.iter().map(|&[x, y, z, w]| HPoint { x, y, z, w }).collect();
    let (knots, points) = segment(degree, &knots, &controls, a, b).map_err(|e| bad(cmd, e.to_string()))?;
    let h: Vec<[f64; 4]> = points.iter().map(|p| [p.x, p.y, p.z, p.w]).collect();
    of_homogeneous(degree, knots, &h).map_err(|e| bad(cmd, e))
}

/// A wrapped piece of a closed spline consists of the tail joined to the head at the old seam.
fn interval(curve: &Curve, [a, b]: [f64; 2], cmd: &str) -> Result<(Vec<Vec2>, u8, Nurbs)> {
    let piece = if b <= 1.0 {
        subcurve(curve, a, b, cmd)?
    } else if a == 1.0 {
        subcurve(curve, 0.0, b - 1.0, cmd)?
    } else {
        let tail = subcurve(curve, a, 1.0, cmd)?;
        let head = subcurve(curve, 0.0, b - 1.0, cmd)?;
        solidcraft_kernel::curves::join_curves(&tail, &head, 1e-7).map_err(|e| bad(cmd, e.to_string()))?
    };
    let Some((degree, knots, homogeneous)) = homogeneous_of(&piece) else { return Err(bad(cmd, "expected a rational sketch spline interval")) };
    let degree = u8::try_from(degree).map_err(|_| bad(cmd, "invalid spline degree"))?;
    let (points, weights): (Vec<_>, Vec<_>) = homogeneous.into_iter().map(|[x, y, _, w]| (Vec2::new(x / w, y / w), w)).unzip();
    let nurbs = Nurbs { knots, weights };
    nurbs.check(points.len(), degree)?;
    Ok((points, degree, nurbs))
}

pub(super) fn preview(curve: &Curve, range: [f64; 2], cmd: &str) -> Result<Vec<Vec2>> {
    let (points, degree, nurbs) = interval(curve, range, cmd)?;
    Ok(nurbs.polyline(&points, degree))
}

pub(super) fn add_interval(
    sk: &mut Sketch,
    curve: &Curve,
    range: [f64; 2],
    start: Option<usize>,
    end: Option<usize>,
    construction: bool,
    cmd: &str,
) -> Result<usize> {
    let (points, degree, nurbs) = interval(curve, range, cmd)?;
    let mut pts = Vec::with_capacity(points.len());
    for (i, &p) in points.iter().enumerate() {
        let shared = if i == 0 {
            start
        } else if i + 1 == points.len() {
            end
        } else {
            None
        };
        pts.push(match shared {
            Some(point) => point,
            None => sk.add_point(p, None)?,
        });
    }
    let kind = CurveKind::Spline { pts, control: true, degree, periodic: false, nurbs: Some(nurbs), handles: Vec::new() };
    let ci = sk.add_curve(kind, None)?;
    if let Some(curve) = sk.curves.get_mut(ci) {
        curve.construction = construction;
    }
    Ok(ci)
}
