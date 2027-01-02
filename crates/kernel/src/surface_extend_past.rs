//! What is said of the end of a surface extended up to a whole body smaller than the extension, or
//! beside it: there it stops on the surfaces of the body's faces, extended, and its end stays free
//! (main's [`ExtendNote::EndsPastBody`]).

use solidcraft_values::Vec3;

use crate::body::Body;
use crate::distance::{Members, edges_closest, point_closest};
use crate::scx::{point, with_cx};
use crate::splitface::{SplitTool, ToolSide};
use crate::surface_extend::{ExtendNote, halts, on_tolerance};
use crate::surfaces::use_faces;
use crate::{KernelError, Result};

/// The equal parts each free edge is measured at the ends of, as main measures it.
const PARTS: u32 = 8;

/// What to say of the end of `out`, `body` extended up to `target` and cut by the surfaces,
/// extended, of the target's faces `faces` (none: it stops on the target as it is, and nothing is
/// said). The end is the free edges of `out` that lie on one of those surfaces and not on `body`,
/// each measured at its ends, at 7 points between them and by the target's own free edges there
/// ([`places_between`]), where a slot narrower than those points stand apart shows. The place named
/// is the middle one of the first such edge's even points off the target or, where those all lie on
/// it, the place farthest from it.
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
            let border: Vec<usize> = (0..target.edge_count()).filter(|&e| use_faces(target, e).len() == 1).collect();
            for (edge, points) in ends {
                let between = places_between(out, edge, target, &border, tol).and_then(|at| off_body(body, at, tol));
                let mut read = |points: Result<Vec<Vec3>>| {
                    points.and_then(|p| off(&p, target, tol)).unwrap_or_else(|e| {
                        unread.get_or_insert(e);
                        Vec::new()
                    })
                };
                let (evenly, between) = (read(Ok(points)), read(between));
                let middle = evenly.get(evenly.len() / 2).or_else(|| between.iter().max_by(|a, b| a.1.total_cmp(&b.1)));
                let Some(&(middle, _)) = middle else { continue };
                let seen = past.get_or_insert((middle, 0.0, 0));
                seen.1 = evenly.iter().chain(&between).fold(seen.1, |far, (_, d)| far.max(*d));
                seen.2 += 1;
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

/// The even points along each free edge of `out`, with that edge, that lies on the surface, extended, of one of `faces`
/// of `target`, those on `body` left out (an end can start at a corner of it).
fn far_end(body: &Body, out: &Body, faces: &[usize], target: &Body, tol: f64) -> Result<Vec<(usize, Vec<Vec3>)>> {
    let sides = faces.iter().map(|&face| ToolSide::of(&SplitTool::Face { body: target, face }, out)).collect::<Result<Vec<_>>>()?;
    let mut ends = Vec::new();
    for e in (0..out.edge_count()).filter(|&e| use_faces(out, e).len() == 1) {
        let (curve, [t0, t1]) = crate::bridge::edge_curve(out, e)?;
        let points: Vec<Vec3> =
            (0..=PARTS).filter_map(|k| crate::bridge::curve_point(&curve, t0 + (t1 - t0) * (f64::from(k) / f64::from(PARTS)))).collect();
        if points.is_empty() || !sides.iter().any(|s| points.iter().all(|p| s.holds(*p, tol))) {
            continue;
        }
        let new = off_body(body, points, tol)?;
        if !new.is_empty() {
            ends.push((e, new));
        }
    }
    Ok(ends)
}

/// Those of `points` farther than `tol` from every face of `body`.
fn off_body(body: &Body, points: Vec<Vec3>, tol: f64) -> Result<Vec<Vec3>> {
    let was: Vec<usize> = (0..body.face_count()).collect();
    let mut new = Vec::new();
    for p in points {
        if point_closest(p, body, Members::Faces(&was))?.is_none_or(|c| c.distance > tol) {
            new.push(p);
        }
    }
    Ok(new)
}

/// Places along edge `edge` of `out` by those of the free edges `border` of `target` that touch or
/// cross it: where each comes nearest it, the places nearest its ends and its middle, the edge's own
/// ends, and the middle between each two neighbours of all these (main's `places_between`). So a slot
/// that even points step over has a place inside it. One free edge that crosses it twice is met once
/// only, where the two places nearest its ends and middle do not tell.
fn places_between(out: &Body, edge: usize, target: &Body, border: &[usize], tol: f64) -> Result<Vec<Vec3>> {
    let (curve, [t0, t1]) = crate::bridge::edge_curve(out, edge)?;
    let over = scx_num::extent1d::Extent1d::new(t0, t1).ok_or_else(|| KernelError::Failed("the end of the extension has no span".into()))?;
    let at = |p: Vec3| {
        let p = point([p.x, p.y, p.z]);
        with_cx(|cx| {
            let found = curve.invert_within(p, Some(&over), &mut cx.budget(), cx.stop).ok()?;
            Some(curve.foot_within(&over, p, found).at)
        })
    };
    let mut places = vec![t0, t1];
    for &free in border {
        let Some(near) = edges_closest(out, &[edge], target, Members::Edges(&[free]))?.filter(|c| c.distance <= 2.0 * tol) else { continue };
        places.extend(at(near.from));
        let (line, [a, b]) = crate::bridge::edge_curve(target, free)?;
        places.extend([a, 0.5 * (a + b), b].into_iter().filter_map(|t| crate::bridge::curve_point(&line, t)).filter_map(at));
    }
    places.sort_by(f64::total_cmp);
    let middles: Vec<f64> = places.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
    Ok(places.into_iter().chain(middles).filter_map(|t| crate::bridge::curve_point(&curve, t)).collect())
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
