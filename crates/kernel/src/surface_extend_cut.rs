//! An extension cut back to its target (Surface › Extend up to a plane, a face or curves), where
//! the target also crosses the sheet as it was (main's #38413, #43244).
//!
//! The sheet itself never gets shorter: a target that crosses it is taken where it meets the
//! extension again, past the picked edge, and only that strip is cut. Where the target crosses the
//! picked edge itself, the sheet ends on it there, longer on one side and trimmed on the other;
//! that needs a plain edge ([`grows_one_plain_edge`]), and is refused at any other.

use std::collections::{BTreeMap, BTreeSet};

use scx_boolean::Cut;
use scx_brep::EdgeShape;
use solidcraft_math::Vec3Geom as _;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::failure::location::Site;
use crate::record::{after, counts};
use crate::scx::{made, with_cx};
use crate::seam_ends::{leaving, seam_direction};
use crate::splitface::{CutFailed, ToolSide, inner_points, split_if_crossed};
use crate::surface_extend::{edge_middle, failed, on_tolerance, open_edges, pieces_of};
use crate::{KernelError, Result, SplitTool};

/// Why an extension is refused up to a target that crosses the edge it grows past, where that edge
/// doesn't tell which part of the surface ends on the target ([`grows_one_plain_edge`]).
pub(crate) const CUTS_ANOTHER_PART: &str = "the target also cuts through another part of the surface, which would be cut off with the extension";

/// What [`cut_back`] makes of an extension.
pub(crate) enum CutBack {
    /// The extension cut at the target, its history over the extension, and the face of the sheet
    /// the target crosses clear of the picked edges, if any.
    Cut(Box<Body>, Option<usize>),
    /// The target misses the extension and the sheet.
    Missed,
    /// The target crosses this face of the sheet, and nothing of what grew past its picked edge.
    Crosses(usize),
    /// The target crosses a picked edge that is not plain ([`CUTS_ANOTHER_PART`]).
    CutsAnother,
}

/// An extension being cut back.
pub(crate) struct Trial<'a> {
    /// The sheet as it was.
    pub(crate) body: &'a Body,
    /// It with its faces continued past the picked edges, its history over `[body]`.
    pub(crate) long: &'a Body,
    /// The faces of `body` that were continued, and a point inside each.
    pub(crate) faces: &'a [(usize, Vec3)],
    /// The picked edges, each with its face.
    pub(crate) picked: &'a [(usize, usize)],
    /// The target.
    pub(crate) tool: &'a SplitTool<'a>,
}

/// A continued face as it was ([`Trial::parts_of_the_sheet`]).
struct Held {
    /// The face of the sheet.
    was: usize,
    /// A point inside it.
    inside: Vec3,
    /// A point inside every part the target parts it into, and whether that part goes with a picked
    /// edge past the target ([`edges_past`]); none where the target doesn't part it.
    parts: Vec<(Vec3, bool)>,
    /// Whether the target crosses a picked edge of it: more than one part has a piece of it.
    edge_crossed: bool,
}

impl Trial<'_> {
    /// The extension cut where the target meets it: see the module's notes.
    pub(crate) fn cut_back(&self) -> Result<CutBack> {
        let held = self.parts_of_the_sheet()?;
        let on_an_edge = |h: &&Held| h.edge_crossed || h.parts.iter().any(|(_, past)| *past);
        let mut edge_crossed = false;
        for h in held.iter().filter(on_an_edge) {
            if !grows_one_plain_edge(self.body, h.was, self.picked)? {
                return Ok(CutBack::CutsAnother);
            }
            edge_crossed = true;
        }
        if !edge_crossed && held.iter().any(|h| h.parts.len() > 1) {
            return self.strip_cut(&held);
        }
        self.regions_kept(&held)
    }

    /// The edges picked on face `was`.
    fn picked_on(&self, was: usize) -> Vec<usize> {
        self.picked.iter().filter(|(_, f)| *f == was).map(|(e, _)| *e).collect()
    }

    /// The faces as they were, each with a point in every part the target parts it into. A part with
    /// its inside on the target itself (a sliver where the target runs along the face's own edge) is
    /// no part of its own. A tool of several curves has no one side, so no part is past it.
    fn parts_of_the_sheet(&self) -> Result<Vec<Held>> {
        let body = self.body;
        let mut out: Vec<Held> =
            self.faces.iter().map(|(was, inside)| Held { was: *was, inside: *inside, parts: Vec::new(), edge_crossed: false }).collect();
        let were: Vec<usize> = self.faces.iter().map(|(f, _)| *f).collect();
        let (parts, of) = match split_if_crossed(body, &were, self.tool) {
            Ok(Some(split)) => split,
            // A target that ends inside the sheet parts nothing of it.
            Ok(None) | Err(CutFailed::Where(_)) => return Ok(out),
            Err(CutFailed::Otherwise(e)) => return Err(e),
        };
        let target = if crate::splitface::field_count(self.tool)? == 1 { Some(ToolSide::of(self.tool, self.long)?) } else { None };
        let tol = on_tolerance(body, &parts);
        let insides = inner_points(&parts)?;
        let mut numbers = vec![Vec::new(); out.len()];
        for (held, numbers) in out.iter_mut().zip(&mut numbers) {
            let own: Vec<usize> = of.iter().enumerate().filter(|(_, o)| **o == held.was).map(|(i, _)| i).collect();
            if own.len() < 2 {
                continue;
            }
            let edges = self.picked_on(held.was);
            let mut along = 0;
            for part in own {
                let p = insides.get(part).copied().flatten().ok_or_else(|| failed("cut back", format!("no point inside part {part}")))?;
                if target.as_ref().is_some_and(|t| t.at(p).abs() <= tol) {
                    continue;
                }
                held.parts.push((p, false));
                numbers.push(part);
                along += usize::from(has_part_of(body, &edges, &parts, part, tol)?);
            }
            held.edge_crossed = along > 1;
        }
        let Some(target) = target else { return Ok(out) };
        let past = edges_past(body, self.picked, &out, &target, tol)?;
        for (held, numbers) in out.iter_mut().zip(&numbers) {
            let edges: Vec<usize> = self.picked_on(held.was).into_iter().filter(|e| past.contains(e)).collect();
            if edges.is_empty() || held.edge_crossed {
                continue;
            }
            let along = numbers.iter().map(|part| has_part_of(body, &edges, &parts, *part, tol)).collect::<Result<Vec<bool>>>()?;
            // A face with nothing left short of the target stays whole, and its extension is refused.
            if along.iter().all(|a| *a) {
                continue;
            }
            for ((_, past), along) in held.parts.iter_mut().zip(along) {
                *past = along;
            }
        }
        Ok(out)
    }

    /// The extension cut by the whole of the target, keeping the regions the sheet's faces lie in.
    /// A face whose picked edge the target crosses ends on it there, by the side its inside is on;
    /// of one whose picked edge lies past the target, on a rim the target crosses, the part along
    /// that edge goes; every other part of a face stays, with no line across it.
    fn regions_kept(&self, held: &[Held]) -> Result<CutBack> {
        let were: Vec<usize> = held.iter().map(|h| h.was).collect();
        let grown = pieces_of(self.long, &were)?;
        let Some((split, map)) = split_if_crossed(self.long, &grown, self.tool)? else { return Ok(CutBack::Missed) };
        let (region, count) = crate::splitface::regions(&split, self.tool)?;
        let mut wanted = vec![false; count];
        let mut across = None;
        for h in held {
            let of = pieces_of(self.long, &[h.was])?;
            let stay: Vec<Vec3> = if h.edge_crossed || h.parts.is_empty() {
                vec![h.inside]
            } else {
                h.parts.iter().filter(|(_, past)| !*past).map(|(p, _)| *p).collect()
            };
            if stay.len() > 1 {
                across.get_or_insert(h.was);
            }
            for p in stay {
                let piece = piece_holding(&split, &map, &of, p)?;
                if let Some(w) = region.get(piece).and_then(|r| wanted.get_mut(*r)) {
                    *w = true;
                }
            }
        }
        let kept: Vec<bool> = region.iter().zip(&map).map(|(r, f)| !grown.contains(f) || wanted.get(*r).copied().unwrap_or(false)).collect();
        let cut = if across.is_some() { cut_outside(self.long, &split, &map, &kept)? } else { less(self.long, &split, &dropped(&kept))? };
        Ok(CutBack::Cut(Box::new(cut), across))
    }

    /// The extension with only the strips past the picked edges cut by the target, for one that
    /// crosses the sheet as it was but none of those edges. It is parted along the sheet's own edges
    /// first, so that what the target does to the sheet and to the strips is told apart. The sheet's
    /// pieces all stay, and of a strip those that lie along a picked edge; then it is cut afresh
    /// along the lines between those and the rest, so that no line is left across the sheet.
    fn strip_cut(&self, held: &[Held]) -> Result<CutBack> {
        let Self { body, long, tool, .. } = *self;
        let crossed = held.iter().find(|h| h.parts.len() > 1).map(|h| h.was).ok_or_else(|| failed("cut back", "the target parts no face"))?;
        let mut lines = Vec::new();
        for h in held {
            for f in pieces_of(long, &[h.was])? {
                lines.extend(own_edges_inside(body, h.was, long, f)?.into_iter().map(|e| (f, e)));
            }
        }
        if lines.is_empty() {
            return Ok(CutBack::Crosses(crossed));
        }
        let parted = match parted_along(long, body, &lines) {
            Ok(parted) => parted,
            // scx does not part every curved face along an edge of its own: refused as a target whose
            // crossing past the edge isn't reached, never cut another way.
            Err(KernelError::Unsupported(why)) => {
                log::debug!("extend: face {crossed} not parted along its own edges: {why}");
                return Ok(CutBack::Crosses(crossed));
            }
            Err(e) => return Err(e),
        };
        let all = |f: &usize| pieces_of(&parted, &[*f]);
        let were: Vec<usize> = held.iter().map(|h| h.was).collect();
        let grown = pieces_of(long, &were)?;
        let Some((split, map)) = split_if_crossed(&parted, &pieces_of(&parted, &grown)?, tool)? else { return Ok(CutBack::Crosses(crossed)) };
        // Of each piece of the extension parted: the face of the extension it is of, and, where that
        // is a strip, the face of the sheet it grew from.
        let mut of: BTreeMap<usize, (usize, Option<usize>)> = BTreeMap::new();
        for f in 0..long.face_count() {
            for q in all(&f)? {
                of.insert(q, (f, None));
            }
        }
        let alone: Vec<usize> = (0..parted.face_count()).collect();
        for h in held {
            let mine = pieces_of(long, &[h.was])?.iter().map(all).collect::<Result<Vec<_>>>()?.concat();
            let sheet = piece_holding(&parted, &alone, &mine, h.inside)?;
            for q in mine.into_iter().filter(|q| *q != sheet) {
                if let Some((_, strip)) = of.get_mut(&q) {
                    *strip = Some(h.was);
                }
            }
        }
        let pieces: Vec<(usize, Option<usize>)> = map
            .iter()
            .map(|q| of.get(q).copied().ok_or_else(|| failed("cut back", format!("face {q} comes from no face"))))
            .collect::<Result<_>>()?;
        let mut kept: Vec<bool> = pieces.iter().map(|(_, strip)| strip.is_none()).collect();
        let on = on_tolerance(&split, body);
        for (e, a, b) in inner_edges(&split) {
            let strip = match (pieces.get(a), pieces.get(b)) {
                (Some((f, None)), Some((g, Some(was)))) if f == g => (b, *was),
                (Some((f, Some(was))), Some((g, None))) if f == g => (a, *was),
                _ => continue,
            };
            let near = body.closest_to_point(&[], &self.picked_on(strip.1), edge_middle(&split, e)?.into())?;
            if let Some(k) = kept.get_mut(strip.0) {
                *k |= near.is_some_and(|c| c.distance <= on);
            }
        }
        // A face nothing is cut off still has all it grew.
        for h in held {
            if !pieces.iter().zip(&kept).any(|((_, strip), kept)| *strip == Some(h.was) && !kept) {
                return Ok(CutBack::Crosses(h.was));
            }
        }
        let map: Vec<usize> = pieces.iter().map(|(f, _)| *f).collect();
        Ok(CutBack::Cut(Box::new(cut_outside(long, &split, &map, &kept)?), Some(crossed)))
    }
}

/// The edges of `b` that two different faces share, each with the two.
fn inner_edges(b: &Body) -> Vec<(usize, usize, usize)> {
    let pair = |e: usize| match b.topology().edge_faces(e).as_slice() {
        [f, g] if f != g => Some((e, *f, *g)),
        _ => None,
    };
    (0..b.edge_count()).filter_map(pair).collect()
}

/// The faces not `kept`.
fn dropped(kept: &[bool]) -> Vec<usize> {
    kept.iter().enumerate().filter(|(_, k)| !**k).map(|(i, _)| i).collect()
}

/// `split`, `long` cut with its history over `[long]`, less its faces `dropped`; the history stays
/// over `[long]`. The split's lines are the cut back, which the pieces kept do not keep.
fn less(long: &Body, split: &Body, dropped: &[usize]) -> Result<Body> {
    if dropped.is_empty() {
        return Ok(split.clone());
    }
    Ok(after(crate::surfaces::faces_taken_away(split, dropped)?, split, &counts(&[long])))
}

/// The piece nearest `p` of the faces `of`: of the faces of `split`, each a piece of the face `map`
/// names, by their exact distances.
fn piece_holding(split: &Body, map: &[usize], of: &[usize], p: Vec3) -> Result<usize> {
    let reach = split.size().max(1e-6) * 1e-3;
    let near = split.faces_within(p, reach)?.into_iter().filter(|(piece, _)| map.get(*piece).is_some_and(|f| of.contains(f)));
    near.min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(piece, _)| piece)
        .ok_or_else(|| failed("cut back", format!("no piece holds the inside of the face at ({}, {}, {})", p.x, p.y, p.z)).at(Site::point(p)))
}

/// The edges of face `was` of `body` that run inside face `f` of `long`, the face it was continued
/// to: those not on its boundary all along. One with no curve (at a pole) is none.
fn own_edges_inside(body: &Body, was: usize, long: &Body, f: usize) -> Result<Vec<usize>> {
    let of = |b: &Body, f: usize| -> Vec<usize> { (0..b.edge_count()).filter(|e| b.topology().edge_faces(*e).contains(&f)).collect() };
    let rim = of(long, f);
    let on = on_tolerance(long, body);
    let mut out = Vec::new();
    for e in of(body, was) {
        let Some(curve) = body.edge_curve(e) else { continue };
        let [lo, hi] = curve.interval();
        for fraction in [0.001, 0.5, 0.999] {
            let p = curve.point(lo + (hi - lo) * fraction).ok_or_else(|| failed("cut back", format!("cannot evaluate edge {e}")))?;
            if long.closest_to_point(&[], &rim, p.into())?.is_none_or(|c| c.distance > on) {
                out.push(e);
                break;
            }
        }
    }
    Ok(out)
}

/// `long` with its faces parted along edges of `from`, `lines` naming for each the face and the
/// edge (`scx_boolean::imprint_curves`). The history is over `[long]`.
fn parted_along(long: &Body, from: &Body, lines: &[(usize, usize)]) -> Result<Body> {
    const WHAT: &str = "extend: cutting the extension where it ends";
    let mut on: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (f, e) in lines {
        on.entry(*f).or_default().insert(*e);
    }
    let held = from.scx()?;
    let mut out: Option<Body> = None;
    for (f, edges) in on {
        let mut cuts = Vec::with_capacity(edges.len());
        for e in edges {
            let edge = held.edge(from.edge_id(e)?).ok_or_else(|| failed("cut back", format!("no edge {e}")))?;
            if let EdgeShape::Curve { curve, interval } = edge.shape() {
                cuts.push(Cut::over(curve.clone(), *interval));
            }
        }
        let now = out.as_ref().unwrap_or(long);
        let face = match &out {
            None => f,
            Some(now) => match pieces_of(now, &[f])?.as_slice() {
                [one] => *one,
                _ => return Err(failed("cut back", format!("face {f} was parted before its turn"))),
            },
        };
        let done = with_cx(|cx| {
            scx_boolean::imprint_curves(now.scx()?, now.face_id(face)?, &cuts, cx).map_err(|e| crate::scx::ops::boolean::boolean_error(WHAT, &e))
        })?;
        crate::scx::warned::say_all("extend", Some(long), &done.done.report.warnings);
        let next = Body::held(made(done.done.body, &done.done.changes, &[now.scx_held()?])?).with_color(long.color());
        out = Some(match &out {
            None => next,
            Some(now) => after(next, now, &counts(&[long])),
        });
    }
    out.ok_or_else(|| failed("cut back", "no line to cut along"))
}

/// `long` cut only where a piece of a face that `split` keeps (`kept`) meets one it doesn't, the
/// pieces not kept taken away: `split` is `long` cut by the target, `map` the face of `long` each
/// of its faces is a piece of, and pieces kept that meet along a line of that cut stay one face, as
/// they were. `long` is cut afresh along just those lines, so a face of any surface comes out with
/// no line across it. The history is over `[long]`.
fn cut_outside(long: &Body, split: &Body, map: &[usize], kept: &[bool]) -> Result<Body> {
    let mut lines = Vec::new();
    for (e, a, b) in inner_edges(split) {
        let (Some(f), Some(g)) = (map.get(a), map.get(b)) else { continue };
        if f == g && kept.get(a) != kept.get(b) {
            lines.push((*f, e));
        }
    }
    if lines.is_empty() {
        return Ok(long.clone());
    }
    let parted = parted_along(long, split, &lines)?;
    // The pieces to drop, by a point inside each piece of the first cut that was dropped.
    let insides = inner_points(split)?;
    let alone: Vec<usize> = (0..parted.face_count()).collect();
    let mut gone = BTreeSet::new();
    for piece in dropped(kept) {
        let (Some(p), Some(f)) = (insides.get(piece).copied().flatten(), map.get(piece)) else {
            return Err(failed("cut back", format!("no point inside part {piece}")));
        };
        gone.insert(piece_holding(&parted, &alone, &pieces_of(&parted, &[*f])?, p)?);
    }
    less(long, &parted, &gone.into_iter().collect::<Vec<_>>())
}

/// Whether face `f` of `parts` (`body` with faces split) runs along any part of the edges `edges`
/// of `body`: the middle of one of its own boundary edges lies on one of them within `tol`.
fn has_part_of(body: &Body, edges: &[usize], parts: &Body, f: usize, tol: f64) -> Result<bool> {
    if edges.is_empty() {
        return Ok(false);
    }
    for e in open_edges(parts)?.into_iter().filter(|e| parts.topology().edge_faces(*e).contains(&f)) {
        if parts.edge_curve(e).is_none() {
            continue;
        }
        if body.closest_to_point(&[], edges, edge_middle(parts, e)?.into())?.is_some_and(|c| c.distance <= tol) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The edges of `picked` that lie past the target on a rim the target crosses. The picked edges that
/// share a vertex are one rim. The side its sheet is kept on is that of the inside of a face whose
/// own picked edge the target crosses, or, with none (the target passes through a corner of the rim),
/// that of an edge whose face the target doesn't part. An edge on the other side lies past it. A rim
/// that lies wholly past the target has neither, so none of its edges is told.
fn edges_past(body: &Body, picked: &[(usize, usize)], held: &[Held], target: &ToolSide, tol: f64) -> Result<BTreeSet<usize>> {
    let ends = |e: usize| body.topology().edge_vertices(e).ok_or_else(|| failed("cut back", format!("no edge {e}")));
    let of = |face: usize| held.iter().find(|h| h.was == face);
    let mut left: Vec<(usize, usize)> = picked.to_vec();
    let mut out = BTreeSet::new();
    while let Some(first) = left.pop() {
        let mut rim = vec![first];
        let mut corners = BTreeSet::from(ends(first.0)?);
        loop {
            let mut apart = Vec::new();
            let before = rim.len();
            for (e, f) in left {
                let own = ends(e)?;
                if own.iter().any(|v| corners.contains(v)) {
                    corners.extend(own);
                    rim.push((e, f));
                } else {
                    apart.push((e, f));
                }
            }
            left = apart;
            if rim.len() == before {
                break;
            }
        }
        if rim.len() < 2 {
            continue;
        }
        let mut sides = Vec::with_capacity(rim.len());
        for (e, f) in &rim {
            sides.push((*e, *f, target.at(edge_middle(body, *e)?)));
        }
        let crossed = rim.iter().filter_map(|(_, f)| of(*f)).filter(|h| h.edge_crossed).map(|h| target.at(h.inside)).find(|s| s.abs() > tol);
        let whole = || sides.iter().filter(|(_, f, _)| of(*f).is_none_or(|h| h.parts.len() < 2)).map(|(_, _, s)| *s).find(|s| s.abs() > tol);
        let Some(kept) = crossed.or_else(whole) else { continue };
        out.extend(sides.iter().filter(|(_, _, s)| s.abs() > tol && (*s > 0.0) != (kept > 0.0)).map(|(e, _, _)| *e));
    }
    Ok(out)
}

/// Whether one edge of face `was` of `body` is picked, and it is plain: closed, or at each of its
/// ends the next side of the face leaves the corner into the face by more than the angle that counts
/// as smooth. So not at an inside corner, nor beside a round or another edge that runs on along it.
/// False too where any of this cannot be read.
fn grows_one_plain_edge(body: &Body, was: usize, picked: &[(usize, usize)]) -> Result<bool> {
    let edges: BTreeSet<usize> = picked.iter().filter(|(_, f)| *f == was).map(|(e, _)| *e).collect();
    let (Some(&e), 1) = (edges.first(), edges.len()) else { return Ok(false) };
    let Some([start, end]) = body.topology().edge_vertices(e) else { return Ok(false) };
    if start == end {
        return Ok(true);
    }
    let (Some(curve), Some(loops)) = (body.edge_curve(e), body.topology().face_edge_loops(was)) else { return Ok(false) };
    let [lo, hi] = curve.interval();
    // Square to the edge in the face, at `fraction` of it, always to the same side of the edge.
    let across = |fraction: f64| -> Option<Vec3> {
        let t = lo + (hi - lo) * fraction;
        seam_direction(body.face_normal_at(was, curve.point(t)?).ok()??, curve.tangent(t)?)
    };
    let (Some(middle), Ok(inward)) = (across(0.5), body.edge_inward(e, was)) else { return Ok(false) };
    let way = if middle.dot(Vec3::from(inward)) < 0.0 { -1.0 } else { 1.0 };
    let Some(ring) = loops.iter().find(|l| l.iter().any(|(x, _)| *x as usize == e)) else { return Ok(false) };
    let Some(at) = ring.iter().position(|(x, _)| *x as usize == e) else { return Ok(false) };
    let beside = [ring.get((at + ring.len() - 1) % ring.len()), ring.get((at + 1) % ring.len())];
    for (v, fraction) in [(start, 0.0), (end, 1.0)] {
        // The side next to the edge at this end: of two that both end there, the two are one corner.
        let sides: Vec<usize> = beside
            .iter()
            .flatten()
            .map(|(x, _)| *x as usize)
            .filter(|x| *x != e && body.topology().edge_vertices(*x).is_some_and(|ends| ends.contains(&v)))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let &[side] = sides.as_slice() else { return Ok(false) };
        let (Some(into), Some(leaves)) = (across(fraction), leaving(body, side, v)) else { return Ok(false) };
        if leaves.dot(into) * way <= crate::smooth_edges::ANGLE {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The refusal of a target that crosses face `face` of the sheet and nothing past its picked edge.
pub(crate) fn crosses_the_sheet(face: usize) -> KernelError {
    KernelError::Invalid(format!(
        "the target crosses the sheet itself: the extension of face {} doesn't reach a crossing past the picked edge",
        solidcraft_values::numbering::shown(face)
    ))
}
