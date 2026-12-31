//! Patch on a closed loop of 3D sketch curves that lies in no plane (main's #34059): scx's fill of
//! a loop of edges ([`super`]), run on the loop's own curves instead of a body's edges.
//!
//! Each piece of the path (one sketch curve) becomes one edge: a line, a circle's arc, or its exact
//! spans joined into the one B-spline they are. Neighbouring pieces' ends are snapped to the corner
//! they share (their midpoint), which moves the curves by half the gap; a gap over twice the fill's
//! tolerance is refused, since the face is held to its edges only that closely. The edges are the
//! wire edges of a body with no faces, and `scx_repair::patch_loop` fills them as it fills a rim of
//! a solid: the patch alone, on those edges. The face and its edges are all new: the result carries
//! no history.

use scx_brep::{Draft, EdgeGeom, EdgeShape, RegionId, ShellRecord, VertexRecord};
use solidcraft_geom::Vec3Geom;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::point_path::{PathPiece, PointPath};
use crate::{KernelError, PathSeg, Result};

/// Most curves a loop may have: as many as a loop of a body's edges may have picks.
const MAX_LOOP_EDGES: usize = scx_surfacing::fill::MAX_PICKS;

/// One face (or several patches) filling the closed `path` of 3D sketch curves, its edges the
/// curves themselves, one per piece (module docs).
///
/// # Errors
/// The path is empty or does not close within the fill's tolerance, a curve cannot be made
/// exact, the crown is out of range, or the fill's own refusal. `crown` fills the middle of a
/// fitted face as [`crate::patch_edges_crowned`]'s does; a loop lying in a plane is its plane
/// whatever the crown.
pub fn patch_path(path: &PointPath, crown: f64) -> Result<Body> {
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    if path.pieces.is_empty() || path.pieces.len() > MAX_LOOP_EDGES {
        return Err(KernelError::Invalid(format!("a patch on curves needs a closed loop of 1 to {MAX_LOOP_EDGES} curves")));
    }
    let corners = corners(path)?;
    let points: Vec<Vec3> = path.pieces.iter().flat_map(PathPiece::points).collect();
    let tol = solidcraft_geom::Ball::enclosing(&points).map_or(0.0, |b| b.diameter() * 1e-6).max(scx_num::units::Resolution::DEFAULT.zone().mm());
    let gap = corners.iter().map(|(_, g)| *g).fold(0.0, f64::max);
    if gap > 2.0 * tol {
        return Err(KernelError::Invalid(format!(
            "the loop's curves do not meet end to end: a gap of {gap:.6} mm at a corner (at most {:.6} mm)",
            2.0 * tol
        )));
    }
    let mut runs: Vec<Vec<PathSeg>> = vec![Vec::new(); path.pieces.len()];
    for (seg, k) in path.segs_by_piece()? {
        if let Some(run) = runs.get_mut(k) {
            run.push(seg);
        }
    }
    let failed = |e: &dyn std::fmt::Display| KernelError::Failed(format!("patch: the loop's curves: {e}"));
    let mut draft = Draft::new();
    let mut vertices = Vec::with_capacity(corners.len());
    for &(c, _) in &corners {
        vertices.push(draft.add_vertex(VertexRecord::new(scx_num::vector3d::Point3::new(c.x, c.y, c.z))).map_err(|e| failed(&e))?);
    }
    let mut shell = ShellRecord::new(RegionId::OUTSIDE);
    let mut edges = Vec::with_capacity(runs.len());
    for (k, run) in runs.iter().enumerate() {
        let next = (k + 1) % runs.len();
        let (Some(&(from, _)), Some(&(to, _)), Some(&a), Some(&b)) = (corners.get(k), corners.get(next), vertices.get(k), vertices.get(next)) else {
            return Err(KernelError::Internal("patch: a loop without corners".into()));
        };
        let edge = draft.add_edge(EdgeGeom::new(piece_edge(run, [from, to])?, [a, b])).map_err(|e| failed(&e))?;
        shell.wires.push(edge);
        edges.push(edge);
    }
    draft.add_shell(shell).map_err(|e| failed(&e))?;
    let done = crate::scx::with_cx(|cx| -> Result<scx_repair::Patched> {
        let (wire, _) = draft.finish(cx.doc).map_err(|e| failed(&e))?;
        scx_repair::patch_loop(&wire, &edges, scx_repair::Continuity::G0, &[], crown, cx)
            .map_err(|e| KernelError::Invalid(format!("cannot patch the loop: {}", super::refused_words(&e))))
    })?;
    let warnings = super::one_crease(&done.done.report.warnings);
    let made = Body::of_brep(done.done.body);
    crate::scx::warned::say_all("patch", Some(&made), &warnings);
    Ok(made)
}

/// The corner before each piece: the middle of the ends meeting there, and how far apart they are,
/// read off the pieces as drawn (the segments snap a polyline onto the piece before it).
fn corners(path: &PointPath) -> Result<Vec<(Vec3, f64)>> {
    let ends = |p: &PathPiece| {
        let points = p.points();
        points.first().copied().zip(points.last().copied()).filter(|(a, z)| a.is_finite() && z.is_finite())
    };
    let mut before = path.pieces.last().and_then(ends).map(|(_, z)| z);
    path.pieces
        .iter()
        .map(|piece| {
            let (Some(end), Some((start, last))) = (before, ends(piece)) else {
                return Err(KernelError::Invalid("a loop curve has no points or one that is not finite".into()));
            };
            before = Some(last);
            Ok(((end + start) * 0.5, end.dist(start)))
        })
        .collect()
}

/// The edge of one piece's segments from the corner `from` to the corner `to`: a line, one
/// segment's own curve where it ends on the corners, or the segments' curves joined into the one
/// B-spline they are (`scx_nurbs`'s join, raised to one degree), its ends moved to the corners.
fn piece_edge(run: &[PathSeg], [from, to]: [Vec3; 2]) -> Result<EdgeShape> {
    let bad = |e: &dyn std::fmt::Display| KernelError::Invalid(format!("a loop curve's pieces do not join into one curve: {e}"));
    let shape = |curve: scx_curve::Curve, [t0, t1]: [f64; 2]| {
        let interval = scx_num::extent1d::Extent1d::new(t0, t1).ok_or_else(|| bad(&"it has no length"))?;
        Ok(EdgeShape::Curve { curve, interval })
    };
    let first = match run {
        [] => return Err(KernelError::Invalid("a loop curve has no length".into())),
        [PathSeg::Line { .. }] => {
            let (curve, over) = crate::scx::ops::sweeps::path_curve(&PathSeg::Line { a: from, b: to })?;
            return shape(curve, over);
        }
        [one] if one.start() == from && one.end() == to => {
            let (curve, over) = crate::scx::ops::sweeps::path_curve(one)?;
            return shape(curve, over);
        }
        [first, ..] => first,
    };
    let exact = |s: &PathSeg| crate::loft_rails::loft_curve(&crate::loft_rails::path_seg_nurbs(s)?);
    let mut joined = exact(first)?;
    for s in run.iter().skip(1) {
        joined = joined.joined(&exact(s)?, NO_GAP).map_err(|e| bad(&format!("{e:?}")))?;
    }
    let mut points = joined.points().to_vec();
    if let Some(p) = points.first_mut() {
        *p = [from.x, from.y, from.z];
    }
    if let Some(p) = points.last_mut() {
        *p = [to.x, to.y, to.z];
    }
    let c = scx_nurbs::NurbsCurve::new(joined.knot_vector().clone(), points, joined.weights().map(<[f64]>::to_vec))
        .map_err(|e| bad(&format!("{e:?}")))?;
    let over = [joined.domain().min(), joined.domain().max()];
    shape(scx_curve::Curve::Nurbs(std::sync::Arc::new(c)), over)
}

/// How far apart (mm) two neighbouring segments of one drawn curve may end: rounding alone.
const NO_GAP: f64 = 1e-9;

#[cfg(test)]
#[path = "path_tests.rs"]
mod tests;
