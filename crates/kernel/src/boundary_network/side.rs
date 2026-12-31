//! Which way a boundary surface faces, said by the curves it was made from rather than by the
//! kernel that made it (#2640 of scx, decision 287). scx's network takes its side from how the
//! curves are drawn, solidcore's from the order they come in, and a body's edge runs whichever way
//! the kernel stored it. A feature that saves a [`NetworkSide`] keeps its sheet's side through all
//! of that: the sheet is built, asked for its side ([`network_side`]) and turned over where the
//! two differ.

use solidcraft_geom::prelude::*;
use solidcraft_values::{Plane, Seg2, Vec3};

use super::{BoundaryCurve, CurveSource, MAX_STRAY, edge_chain};
use crate::Result;
use crate::body::Body;

/// What the side of a boundary surface is measured against.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SideOf {
    /// Curves that cross: the turn from the first `u` curve's way (from the first `v` curve to the
    /// last) to the way from the first `u` curve to the last. No curve's own direction counts.
    Crossing,
    /// Curves in one direction, or rings: the turn from the way the first curve that is no point
    /// runs to the way toward the other curves. `runs` is that way (from the curve's start to its
    /// end) for a body's edges, whose direction is the kernel's own; `None` for a drawn curve.
    Along { runs: Option<Vec3> },
}

/// The side of a boundary surface: with the turn `of` says (the right hand's rule), or against it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkSide {
    pub of: SideOf,
    pub with: bool,
}

impl NetworkSide {
    /// The other side.
    #[must_use]
    pub fn turned(self) -> NetworkSide {
        NetworkSide { with: !self.with, ..self }
    }

    /// Whether a sheet that faces `self` faces the way `saved` says: `None` where the two are not
    /// measured against the same thing, as when a curve that was open closed. An edge that now
    /// runs the other way changes what `with` means, not the side.
    #[must_use]
    pub fn faces_as(&self, saved: &NetworkSide) -> Option<bool> {
        let same_way = match (self.of, saved.of) {
            (SideOf::Crossing, SideOf::Crossing) | (SideOf::Along { runs: None }, SideOf::Along { runs: None }) => true,
            (SideOf::Along { runs: Some(now) }, SideOf::Along { runs: Some(was) }) => {
                let along = now.normalized()?.dot(was.normalized()?);
                if along.abs() < UNCLEAR {
                    return None;
                }
                along > 0.0
            }
            _ => return None,
        };
        Some((self.with == saved.with) == same_way)
    }
}

impl NetworkSide {
    /// Whether `saved` says this side as well as this one does: the same words, and an edge that
    /// runs within 45° of the way saved.
    #[must_use]
    pub fn says_as_much(&self, saved: &NetworkSide) -> bool {
        let near = match (self.of, saved.of) {
            (SideOf::Along { runs: Some(now) }, SideOf::Along { runs: Some(was) }) => {
                now.normalized().zip(was.normalized()).is_some_and(|(a, b)| a.dot(b).abs() > std::f64::consts::FRAC_1_SQRT_2)
            }
            (now, was) => now == was,
        };
        near && self.faces_as(saved) == Some(true)
    }
}

/// Two directions whose cosine is under this (they are within 6° of square to each other) don't
/// say which of two ways a curve runs.
const UNCLEAR: f64 = 0.1;

/// How far, as a share of a curve's length, the edge made from it may lie from it and still be
/// taken for it. Never further than [`MAX_STRAY`].
const REACH: f64 = 0.02;

/// A curve as points in the order it runs, close enough to tell directions by.
struct Trace {
    points: Vec<Vec3>,
    of_edges: bool,
}

/// The polyline tolerance for a curve about `size` long.
fn coarse(size: f64) -> f64 {
    (size * 1e-3).max(1e-6)
}

fn sketch_points(plane: &Plane, segs: &[Seg2]) -> Vec<Vec3> {
    let tol = coarse(segs.iter().map(solidcraft_geom::Seg2Geom::length).sum());
    let mut points: Vec<Vec3> = Vec::new();
    for seg in segs {
        points.extend(seg.polyline(tol).into_iter().skip(usize::from(!points.is_empty())).map(|q| plane.to_world(q)));
    }
    points
}

fn edge_points(body: &Body, at: &[Vec3]) -> Result<Vec<Vec3>> {
    let (chain, _) = edge_chain(body, at)?;
    let mut points: Vec<Vec3> = Vec::new();
    for (edge, forward) in chain {
        let mut piece = body.edge_run(edge, coarse(body.size()))?.unwrap_or_default();
        if !forward {
            piece.reverse();
        }
        points.extend(piece.into_iter().skip(usize::from(!points.is_empty())));
    }
    Ok(points)
}

impl Trace {
    /// `None` for a side that is a point.
    fn of(c: &BoundaryCurve) -> Result<Option<Trace>> {
        let (points, of_edges) = match &c.source {
            CurveSource::Point(_) => return Ok(None),
            CurveSource::Sketch { plane, segs } => (sketch_points(plane, segs), false),
            CurveSource::Points(points) => (points.clone(), false),
            CurveSource::Path(path) => (path.points(), false),
            CurveSource::Edges { body, at } => (edge_points(body, at)?, true),
        };
        Ok((points.len() > 1).then_some(Trace { points, of_edges }))
    }

    fn length(&self) -> f64 {
        self.points.windows(2).map(|w| w[0].dist(w[1])).sum()
    }

    /// From its start to its end; nothing for a ring.
    fn run(&self) -> Option<(Vec3, Vec3)> {
        let (a, b) = (*self.points.first()?, *self.points.last()?);
        (a.dist(b) > self.length() * 1e-6).then_some((a, b))
    }

    /// The point halfway along it, and its direction there.
    fn middle(&self) -> Option<(Vec3, Vec3)> {
        let mut left = self.length() / 2.0;
        for w in self.points.windows(2) {
            let step = w[0].dist(w[1]);
            if step >= left && step > 0.0 {
                let way = (w[1] - w[0]) * step.recip();
                return Some((w[0] + way * left, way));
            }
            left -= step;
        }
        None
    }

    /// The nearest place of it to `p`: how far away, and its direction there.
    fn nearest(&self, p: Vec3) -> Option<(f64, Vec3)> {
        let spans = self.points.windows(2).filter_map(|w| {
            let along = w[1] - w[0];
            let share = ((p - w[0]).dot(along) / along.dot(along)).clamp(0.0, 1.0);
            Some((p.dist(w[0] + along * share), along.normalized()?))
        });
        spans.min_by(|a, b| a.0.total_cmp(&b.0))
    }
}

/// How far `p` is from the curve `c`, a point included.
fn away(c: &BoundaryCurve, trace: Option<&Trace>, p: Vec3) -> Option<f64> {
    match (&c.source, trace) {
        (CurveSource::Point(q), _) => Some(q.dist(p)),
        (_, trace) => trace?.nearest(p).map(|(d, _)| d),
    }
}

/// Whether the rim of the one face of `made` runs along `trace` the way it does (`true`) or the
/// other way, with the face's outside up. `None` where no edge of the rim lies on the curve.
fn rim_runs_with(made: &Body, trace: &Trace) -> Result<Option<bool>> {
    let Some((at, way)) = trace.middle() else { return Ok(None) };
    let topology = made.topology();
    let mut best: Option<(f64, Vec3)> = None;
    for (edge, forward) in topology.face_edge_loops(0).into_iter().flatten().flatten() {
        let edge = edge as usize;
        // A seam bounds the face from both sides, and is no rim.
        if topology.edge_uses(edge).is_none_or(|uses| uses.len() != 1) {
            continue;
        }
        let points = made.edge_run(edge, coarse(made.size()))?.unwrap_or_default();
        let Some((d, along)) = (Trace { points, of_edges: false }).nearest(at) else { continue };
        if best.is_none_or(|(least, _)| d < least) {
            best = Some((d, if forward { along } else { along * -1.0 }));
        }
    }
    let reach = (trace.length() * REACH).min(MAX_STRAY);
    Ok(best.filter(|(d, along)| *d <= reach && along.dot(way).abs() > UNCLEAR).map(|(_, along)| along.dot(way) > 0.0))
}

/// The side `made`, the boundary surface through `u` and `v`, faces. `None` where its curves don't
/// tell: a surface of several faces, or one with no rim along its first or last curves.
pub fn network_side(made: &Body, u: &[BoundaryCurve], v: &[BoundaryCurve]) -> Result<Option<NetworkSide>> {
    if !made.is_surface() || made.face_count() != 1 {
        return Ok(None);
    }
    let traces = |list: &[BoundaryCurve]| list.iter().map(Trace::of).collect::<Result<Vec<_>>>();
    let (us, vs) = (traces(u)?, traces(v)?);
    // The rim, with the outside up, runs along the first `u` curve from the first `v` curve to the
    // last, along the last one back, and along the `v` curves the other way round. For each curve
    // that may lie on the rim: itself, the ones it runs between, and whether it runs back.
    let ends = |n: usize| if n > 1 { vec![0, n - 1] } else { vec![0; n] };
    let sides =
        ends(u.len()).into_iter().map(|k| (us[k].as_ref(), k > 0, true)).chain(ends(v.len()).into_iter().map(|k| (vs[k].as_ref(), k == 0, false)));
    for (trace, back, in_u) in sides {
        let Some(trace) = trace else { continue };
        let with = rim_runs_with(made, trace)?;
        let (others, other_traces) = if in_u { (v, &vs) } else { (u, &us) };
        let (Some((a, b)), [first, .., last]) = (trace.run(), others) else {
            // No crossing curves to run between: its own direction, and no other curve stands for
            // it, or the side would be measured against another curve another time.
            let Some(with) = with else { return Ok(None) };
            let runs = trace.run().filter(|_| trace.of_edges).map(|(a, b)| b - a);
            let back = if in_u { back } else { !back };
            return Ok(Some(NetworkSide { of: SideOf::Along { runs }, with: with != back }));
        };
        let Some(with) = with else { continue };
        let from = |c: &BoundaryCurve, t: Option<&Trace>, p: Vec3| away(c, t, p);
        let (t0, t1) = (other_traces.first().and_then(Option::as_ref), other_traces.last().and_then(Option::as_ref));
        let (Some(a0), Some(b1), Some(a1), Some(b0)) = (from(first, t0, a), from(last, t1, b), from(last, t1, a), from(first, t0, b)) else {
            continue;
        };
        let (onward, backward) = (a0 + b1, a1 + b0);
        // Both ways alike: it does not say which end is which.
        if (onward - backward).abs() <= trace.length() * REACH {
            continue;
        }
        return Ok(Some(NetworkSide { of: SideOf::Crossing, with: (with == (onward < backward)) != back }));
    }
    Ok(None)
}

/// The sheet `made` turned over, as if it had been made so: like a boundary surface's own, its
/// history has no operands.
pub fn network_turned_over(made: &Body) -> Result<Body> {
    let turned = crate::reverse_faces(made, &[])?;
    Ok(Body::of_scx(crate::scx::ScxBody::hold(turned.scx()?.clone())))
}

/// How two builds of one boundary surface face against each other ([`sheets_face`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SheetsFace {
    Alike,
    Opposite,
    /// They lie too far apart somewhere, or face neither way for certain.
    Unclear,
}

/// How far two kernels' builds of one boundary surface may lie apart, mm, and still be compared: as
/// far as solidcore lets the curves of a network miss each other where they cross
/// (`CROSS_TOLERANCE` of its adapter). Each kernel bridges such a gap its own way. Its fit to the
/// curves is closer (`FIT_TOLERANCE`, 1e-4).
const APART: f64 = 1e-2;

/// Places compared in each direction of the surface.
const PLACES: usize = 8;

/// Whether the one-face sheets `was` and `now`, two builds of one surface, face the same way:
/// said only where they lie together and face one way against each other all over.
pub fn sheets_face(was: &Body, now: &Body) -> Result<SheetsFace> {
    if !was.is_surface() || !now.is_surface() || was.face_count() != 1 || now.face_count() != 1 {
        return Ok(SheetsFace::Unclear);
    }
    let (surface, [[u0, u1], [v0, v1]]) = crate::bridge::SurfaceEval::of(was, 0)?;
    let along = |from: f64, to: f64, i: usize| from + (to - from) * (i as f64 + 0.5) / PLACES as f64;
    let mut same = None;
    for place in 0..PLACES * PLACES {
        let Some(middle) = surface.point([along(u0, u1, place % PLACES), along(v0, v1, place / PLACES)]) else { return Ok(SheetsFace::Unclear) };
        let Some(on_was) = was.closest_to_point(&[0], &[], middle.into())? else { return Ok(SheetsFace::Unclear) };
        let Some(on_now) = now.closest_to_point(&[0], &[], on_was.to)? else { return Ok(SheetsFace::Unclear) };
        let (Some(a), Some(b)) = (was.face_normal_at(0, on_was.to.into())?, now.face_normal_at(0, on_now.to.into())?) else {
            return Ok(SheetsFace::Unclear);
        };
        let along = a.dot(b);
        // Within 60 degrees of each other, or of opposite.
        if on_now.distance > APART || along.abs() < 0.5 || same.is_some_and(|same| same != (along > 0.0)) {
            return Ok(SheetsFace::Unclear);
        }
        same = Some(along > 0.0);
    }
    Ok(match same {
        Some(true) => SheetsFace::Alike,
        Some(false) => SheetsFace::Opposite,
        None => SheetsFace::Unclear,
    })
}

#[cfg(test)]
#[path = "side_tests.rs"]
mod tests;
