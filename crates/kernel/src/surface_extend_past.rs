//! What is said of the end of a surface extended up to a whole body smaller than the extension, or
//! beside it: there it stops on the surfaces of the body's faces, extended, and its end stays free
//! (main's [`ExtendNote::EndsPastBody`]).

use solidcraft_values::Vec3;

use crate::body::Body;
use crate::distance::{Members, point_closest};
use crate::splitface::{SplitTool, ToolSide};
use crate::surface_extend::{ExtendNote, halts, on_tolerance};
use crate::surfaces::use_faces;
use crate::{KernelError, Result};

/// Places along each free edge that are measured, its ends among them.
const PLACES: u32 = 32;

/// What to say of the end of `out`, `body` extended up to `target` and cut by the surfaces,
/// extended, of the target's faces `faces` (none: it stops on the target as it is, and nothing is
/// said). The end is the free edges of `out` that lie on one of those surfaces and not on `body`,
/// each measured at [`PLACES`] places and its end: a slot of the target narrower than they stand
/// apart can go unseen.
///
/// # Errors
/// Only work stopped. An end that can't be measured is said ([`ExtendNote::EndUnchecked`]).
pub(crate) fn said_of_the_end(body: &Body, out: &Body, faces: &[usize], target: &Body) -> Result<Option<ExtendNote>> {
    if faces.is_empty() || target.is_mesh() {
        return Ok(None);
    }
    let tol = on_tolerance(out, target);
    let mut past: Option<(Vec3, f64, usize)> = None;
    let mut unread: Option<KernelError> = None;
    match far_end(body, out, faces, target, tol) {
        Ok(ends) => {
            for points in ends {
                match off(&points, target, tol) {
                    Ok(off) => {
                        let Some(&(middle, _)) = off.get(off.len() / 2) else { continue };
                        let seen = past.get_or_insert((middle, 0.0, 0));
                        seen.1 = off.iter().fold(seen.1, |far, (_, d)| far.max(*d));
                        seen.2 += 1;
                    }
                    Err(e) => unread = unread.or(Some(e)),
                }
            }
        }
        Err(e) => unread = Some(e),
    }
    if let Some(e) = unread.take_if(|e| matches!(e, KernelError::Stopped(_)) || halts(e) && !matches!(e, KernelError::Internal(_))) {
        return Err(e);
    }
    let why = unread.map(|e| e.to_string());
    Ok(match (past, why) {
        (Some((at, farthest, edges)), unchecked) => Some(ExtendNote::EndsPastBody { at, farthest, edges, unchecked }),
        (None, Some(why)) => Some(ExtendNote::EndUnchecked { why }),
        (None, None) => None,
    })
}

/// The points along each free edge of `out` that lies on the surface, extended, of one of `faces`
/// of `target`, those on `body` left out (an end can start at a corner of it).
fn far_end(body: &Body, out: &Body, faces: &[usize], target: &Body, tol: f64) -> Result<Vec<Vec<Vec3>>> {
    let sides = faces.iter().map(|&face| ToolSide::of(&SplitTool::Face { body: target, face }, out)).collect::<Result<Vec<_>>>()?;
    let was: Vec<usize> = (0..body.face_count()).collect();
    let mut ends = Vec::new();
    for e in (0..out.edge_count()).filter(|&e| use_faces(out, e).len() == 1) {
        let (curve, [t0, t1]) = crate::bridge::edge_curve(out, e)?;
        let points: Vec<Vec3> =
            (0..=PLACES).filter_map(|k| crate::bridge::curve_point(&curve, t0 + (t1 - t0) * (f64::from(k) / f64::from(PLACES)))).collect();
        if points.is_empty() || !sides.iter().any(|s| points.iter().all(|p| s.holds(*p, tol))) {
            continue;
        }
        let mut new = Vec::new();
        for p in points {
            if point_closest(p, body, Members::Faces(&was))?.is_none_or(|c| c.distance > tol) {
                new.push(p);
            }
        }
        if !new.is_empty() {
            ends.push(new);
        }
    }
    Ok(ends)
}

/// Those of `points` farther than `tol` from every face of `target`, each with its distance.
fn off(points: &[Vec3], target: &Body, tol: f64) -> Result<Vec<(Vec3, f64)>> {
    let all: Vec<usize> = (0..target.face_count()).collect();
    let mut off = Vec::new();
    for &p in points {
        let near = point_closest(p, target, Members::Faces(&all))?
            .ok_or_else(|| KernelError::Failed(format!("the kernel found no point of the body nearest {p}")))?;
        if near.distance > tol {
            off.push((p, near.distance));
        }
    }
    Ok(off)
}
