//! Surface Extend back to the bounds on a sheet of several faces (#34039): each picked face goes
//! back on its surface's box and is sewn back where it shared edges, or it is left apart from the
//! faces beside it and the caller is told why ([`BoundsApart`]).

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_math::Vec3Geom as _;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::distance::{Members, point_closest};
use crate::history::FaceOrigin;
use crate::surface_extend::{ExtendNote, halts, on_tolerance};
use crate::surfaces::{taken, use_faces};
use crate::{KernelError, Result};

/// Why faces of a sheet back on their surfaces' bounds are not sewn as they were
/// ([`ExtendNote::BoundsLeftApart`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoundsApart {
    /// Their bounds no longer meet the faces beside them along the edges they shared.
    Parted,
    /// A face would lie along an edge of another face that is not where the two were sewn, nor
    /// runs on from there.
    LiesAlong,
    /// A face of the sheet is held to the others by a corner alone, and sewing the faces back
    /// along their edges would let it go.
    HeldByACorner,
    /// The kernel failed sewing them.
    NotSewn {
        /// Why, in the kernel's words.
        why: String,
    },
}

/// Places along an edge at which it is compared with another, its ends among them.
const PLACES: u32 = 8;

/// The faces `faces` of `body` (each once) back on their surfaces' bounds, their holes kept. A
/// sheet of one face is untrimmed in place. On one of several each picked face is untrimmed alone
/// and sewn back where it shared edges ([`sewn_back`]). One face that can't be sewn back is
/// untrimmed in place, and `notes` says when and why that left it apart; several are refused with
/// the reason. Work stopped is passed on.
pub(crate) fn back_to_bounds(body: &Body, faces: &[usize], notes: &mut Vec<ExtendNote>) -> Result<Body> {
    if body.face_count() == 1 {
        let [face] = faces else { return Err(KernelError::Invalid("pick edges of the sheet's one face".into())) };
        return in_place(body, *face);
    }
    let mut alone = each_alone(body, faces);
    if faces.len() > 1 {
        // One of several that can't go back is refused in its own words: it is not the sewing.
        alone = Ok(alone?);
    }
    let why = match alone.as_ref().map_err(Clone::clone).and_then(|alone| sewn_back(body, alone)) {
        Ok(Ok(out)) => return Ok(out),
        Ok(Err(why)) => why,
        Err(e) if halts(&e) && !matches!(e, KernelError::Internal(_)) => return Err(e),
        Err(KernelError::Stopped(why)) => return Err(KernelError::Stopped(why)),
        Err(e) => BoundsApart::NotSewn { why: e.to_string() },
    };
    let [face] = faces else { return Err(not_sewn_back(why)) };
    // scx does not untrim a face in place whose own border others share, so the face that went back
    // alone is put beside the rest.
    let out = match alone {
        Ok(alone) => set_apart(body, &alone)?,
        Err(_) => in_place(body, *face)?,
    };
    // A face that shared no edge and no corner has none to lose, and is not said to be left apart.
    if shared_edges(&out) < shared_edges(body) || out.shell_count() > body.shell_count() {
        notes.push(ExtendNote::BoundsLeftApart { why });
    }
    Ok(out)
}

/// The refusal of several faces that can't be sewn back on their bounds, for the reason `why`.
fn not_sewn_back(why: BoundsApart) -> KernelError {
    const ALONE: &str = "(a face picked alone goes back, left apart from the others)";
    KernelError::Invalid(match why {
        BoundsApart::Parted => {
            format!("the faces' bounds don't meet again along the edges they shared: back on their bounds the faces would part {ALONE}")
        }
        BoundsApart::LiesAlong => {
            format!("back on their bounds a face would lie along an edge of another face that it was not sewn to there {ALONE}")
        }
        BoundsApart::HeldByACorner => {
            format!("a face of the sheet is held to the others by a corner alone, and sewing the faces back would let it go {ALONE}")
        }
        BoundsApart::NotSewn { why } => format!("the faces could not be sewn back on their bounds: {why}"),
    })
}

/// Face `face` of `body` untrimmed in place; one already on its bounds is refused.
fn in_place(body: &Body, face: usize) -> Result<Body> {
    let before = crate::measure(body)?.area;
    let back = crate::untrim(body, face, crate::UntrimHoles::At(&[]), true, true)?;
    let after = crate::measure(&back)?.area;
    if (after - before).abs() <= 1e-9 * before.abs().max(1e-12) {
        return Err(KernelError::Invalid("the edge already lies on its surface's bounds".into()));
    }
    Ok(back)
}

/// The faces `faces` of `body` each taken out of it and untrimmed alone, each history over
/// `[body]`.
fn each_alone(body: &Body, faces: &[usize]) -> Result<BTreeMap<usize, Body>> {
    let counts = crate::record::counts(&[body]);
    faces
        .iter()
        .map(|&f| {
            let face = taken(body, &[(f, false)])?;
            Ok((f, crate::record::after(in_place(&face, 0)?, &face, &counts)))
        })
        .collect()
}

/// `body` with the faces of `alone` as they are there, each apart from every other face.
fn set_apart(body: &Body, alone: &BTreeMap<usize, Body>) -> Result<Body> {
    let untold = || KernelError::Failed("bounds: the faces left apart can't be told from the others".into());
    let parts: Vec<Body> = alone.values().cloned().chain(the_rest(body, alone)?).collect();
    let out = crate::join_apart(&parts)?.ok_or_else(untold)?;
    let inner: Vec<_> = parts.iter().map(|p| p.history()).collect::<Option<_>>().ok_or_else(untold)?;
    let history = out.history().ok_or_else(untold)?.clone().over(&inner)?;
    Ok(out.with_checked_history(Some(history), &crate::record::counts(&[body])))
}

/// The faces of `body` that are not of `alone`, its history over `[body]`; `None` where there are none.
fn the_rest(body: &Body, alone: &BTreeMap<usize, Body>) -> Result<Option<Body>> {
    let kept: Vec<(usize, bool)> = (0..body.face_count()).filter(|f| !alone.contains_key(f)).map(|f| (f, false)).collect();
    if kept.is_empty() { Ok(None) } else { taken(body, &kept).map(Some) }
}

/// How many edges of `body` two faces share.
fn shared_edges(body: &Body) -> usize {
    (0..body.edge_count()).filter(|&e| use_faces(body, e).len() == 2).count()
}

/// `body` with the faces of `alone` as they are there, sewn back to the faces beside them: a seam
/// is sewn as far as both faces reach, the longer side running on free past it, and is one edge
/// again where both do. Or why they are not sewn as they were; nothing is left apart here.
fn sewn_back(body: &Body, alone: &BTreeMap<usize, Body>) -> Result<std::result::Result<Body, BoundsApart>> {
    if parted(body, alone)? {
        return Ok(Err(BoundsApart::Parted));
    }
    let rest = the_rest(body, alone)?;
    let parts: Vec<&Body> = alone.values().chain(&rest).collect();
    let sewn = match crate::surfaces::stitch(&parts, 0.0) {
        Ok(sewn) => sewn,
        // scx may not sew faces that lie over each other: the reason is then asked of the faces themselves.
        Err(e) if !halts(&e) && comes_along(body, alone)? => return Ok(Err(BoundsApart::LiesAlong)),
        Err(e) => return Err(e),
    };
    if sewn.face_count() != body.face_count() {
        return Err(KernelError::Failed("bounds: a face was lost sewing the faces back".into()));
    }
    let untold = || KernelError::Failed("bounds: the faces sewn back can't be told apart".into());
    let inner: Vec<_> = parts.iter().map(|p| p.history()).collect::<Option<_>>().ok_or_else(untold)?;
    let history = sewn.history().ok_or_else(untold)?.clone().over(&inner)?;
    let sewn = whole_seams(body, sewn.with_checked_history(Some(history), &crate::record::counts(&[body])), alone)?;
    let was = faces_before(&sewn).ok_or_else(untold)?;
    Ok(match not_as_before(body, &sewn, &was, alone)? {
        Some(why) => Err(why),
        // Said last: a face that would part all the same is told that.
        None if held_by_a_corner(body, alone) => Err(BoundsApart::HeldByACorner),
        None => Ok(sewn),
    })
}

/// Whether an edge that a face of `alone` shared with another in `body` lies on no edge of it any more.
fn parted(body: &Body, alone: &BTreeMap<usize, Body>) -> Result<bool> {
    let tol = on_tolerance(body, body);
    for ((f, g), edges) in seams(body, Some) {
        for back in [f, g].iter().filter_map(|f| alone.get(f)) {
            let sides: Vec<usize> = (0..back.edge_count()).collect();
            for &e in &edges {
                if !lie_on(&along(body, e)?, back, &sides, tol)? {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// Whether a face of `alone`, back as it is there, has a side along an edge of another face of `body`
/// that it shared no edge with.
fn comes_along(body: &Body, alone: &BTreeMap<usize, Body>) -> Result<bool> {
    let tol = on_tolerance(body, body);
    let shared = seams(body, Some);
    for (f, back) in alone {
        for e in 0..body.edge_count() {
            let strange = |g: &usize| g != f && !shared.contains_key(&((*f).min(*g), (*f).max(*g)));
            if !use_faces(body, e).iter().any(strange) {
                continue;
            }
            let edge = along(body, e)?;
            for side in 0..back.edge_count() {
                if lie_on(&edge, back, &[side], tol)? || lie_on(&along(back, side)?, body, &[e], tol)? {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// The one face of the operand each face of `sewn` is.
fn faces_before(sewn: &Body) -> Option<Vec<usize>> {
    let of = |p: &crate::history::FaceProv| match p.origins.as_slice() {
        [FaceOrigin::Face { operand: 0, face }] => Some(*face),
        _ => None,
    };
    sewn.history()?.faces.iter().map(of).collect()
}

/// The edges two different faces of `body` share, by the pair, each face named by `name`.
fn seams(body: &Body, name: impl Fn(usize) -> Option<usize>) -> BTreeMap<(usize, usize), Vec<usize>> {
    let mut seams: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for e in 0..body.edge_count() {
        if let [f, g] = use_faces(body, e).as_slice()
            && let (Some(f), Some(g)) = (name(*f), name(*g))
            && f != g
        {
            seams.entry((f.min(g), f.max(g))).or_default().push(e);
        }
    }
    seams
}

/// `sewn` with each seam of a face of `alone` that is split at a vertex only its two edges end at
/// made one edge: the corner a trimmed face had on the side of the face beside it, once both reach
/// past it. A split `body` had there already stays, and so does one the kernel won't join.
fn whole_seams(body: &Body, sewn: Body, alone: &BTreeMap<usize, Body>) -> Result<Body> {
    let Some(was) = faces_before(&sewn) else { return Ok(sewn) };
    let splits = |b: &Body, name: &dyn Fn(usize) -> Option<usize>| -> Vec<u32> {
        let mut seam_of: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        for (pair, edges) in seams(b, name) {
            if alone.contains_key(&pair.0) || alone.contains_key(&pair.1) {
                seam_of.extend(edges.into_iter().map(|e| (e, pair)));
            }
        }
        let same_seam =
            |edges: &Vec<usize>| matches!(edges.as_slice(), [a, b] if a != b && seam_of.contains_key(a) && seam_of.get(a) == seam_of.get(b));
        ending(b).into_iter().filter(|(_, edges)| same_seam(edges)).map(|(v, _)| v).collect()
    };
    let tol = on_tolerance(body, body);
    let before: Vec<Vec3> = splits(body, &|f| Some(f)).into_iter().filter_map(|v| body.vertex_point(v as usize)).collect();
    let new: Vec<u32> = splits(&sewn, &|f| was.get(f).copied())
        .into_iter()
        .filter(|v| sewn.vertex_point(*v as usize).is_some_and(|p| before.iter().all(|q| p.dist(*q) > tol)))
        .collect();
    if new.is_empty() {
        return Ok(sewn);
    }
    let doc = scx_brep::Document::default();
    let held = sewn.scx_held()?;
    let mut draft = held.brep().edit();
    let mut joined = false;
    for v in new {
        let v = sewn.vertex_id(v as usize)?;
        // Two edges that run against each other, or on curves of their own, are joined by the second.
        // The third writes a curve on a face that needs a fit, where the fit is proved.
        joined |= draft.join_edges_at(v, &BTreeSet::new(), &doc).is_ok()
            || draft.join_curves_at(v, &doc).is_ok()
            || draft.join_curves_at_fitting(v, &doc, scx_brep::op::Proofs::Prove, &mut crate::scx::budget(), &crate::scx::call_stop()).is_ok();
    }
    if !joined {
        return Ok(sewn);
    }
    let (out, changes) = draft.finish(&doc).map_err(|e| KernelError::Failed(format!("bounds: making a seam one edge again: {e:?}")))?;
    let made = Body::held(crate::scx::made(out, &changes, &[held])?);
    let Some(history) = made.kernel_history(Some(&[&sewn])) else { return Ok(sewn) };
    let made = made.with_history(history?, &[&sewn])?;
    let of = faces_before(&made);
    let out = crate::record::after(made, &sewn, &crate::record::counts(&[body]));
    // A face beside the seam is as it was: only its edges there are one again.
    let (Some(of), Some(before), Some(mut history)) = (of, sewn.history(), out.history().cloned()) else { return Ok(out) };
    for (face, old) in history.faces.iter_mut().zip(of) {
        if let Some(old) = before.faces.get(old) {
            face.change = old.change;
        }
    }
    out.with_history(history, &[body])
}

/// The edges that end at each vertex of `body`.
fn ending(body: &Body) -> BTreeMap<u32, Vec<usize>> {
    let mut at: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for e in 0..body.edge_count() {
        for v in body.topology().edge_vertices(e).into_iter().flatten() {
            at.entry(v).or_default().push(e);
        }
    }
    at
}

/// Points along edge `e` of `body`, its ends among them.
fn along(body: &Body, e: usize) -> Result<Vec<Vec3>> {
    let (curve, [t0, t1]) = crate::bridge::edge_curve(body, e)?;
    (0..=PLACES)
        .map(|k| {
            crate::bridge::curve_point(&curve, t0 + (t1 - t0) * (f64::from(k) / f64::from(PLACES)))
                .ok_or_else(|| KernelError::Failed("bounds: a point of an edge can't be read".into()))
        })
        .collect()
}

/// Whether each of `points` lies within `tol` of one of `edges` of `b`.
fn lie_on(points: &[Vec3], b: &Body, edges: &[usize], tol: f64) -> Result<bool> {
    if edges.is_empty() {
        return Ok(false);
    }
    for p in points {
        if point_closest(*p, b, Members::Edges(edges))?.is_none_or(|c| c.distance > tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Why `out`, `body` with the faces of `alone` sewn back, its faces the faces `was` of `body`, is
/// not sewn as `body` was; `None` where it is:
/// - the whole of each edge two faces shared is shared by them again; else their bounds part there;
/// - each edge two faces share now lies on those they shared, or on a side of one that went back
///   which holds such an edge (the seam runs on past where it ended); else a face came to lie along
///   another's edge, as it did where a third face's open edge lies on a seam of two others, or is
///   sewn to that seam as well.
///
/// Edges are compared at [`PLACES`] places and the end.
fn not_as_before(body: &Body, out: &Body, was: &[usize], alone: &BTreeMap<usize, Body>) -> Result<Option<BoundsApart>> {
    let (before, now) = (seams(body, Some), seams(out, |f| was.get(f).copied()));
    let tol = on_tolerance(body, out);
    let none = Vec::new();
    let went_back = |(a, b): &(usize, usize)| alone.contains_key(a) || alone.contains_key(b);
    let as_it_was = |pair: &(usize, usize), old: &[usize], new: &[usize]| !went_back(pair) && old.len() == new.len();
    // Three faces sewn on one edge: one came to lie along the seam of two others.
    let crowded = |b: &Body| (0..b.edge_count()).filter(|&e| use_faces(b, e).len() > 2).collect::<Vec<_>>();
    let crowded_before = crowded(body);
    for e in crowded(out) {
        let back = use_faces(out, e).iter().filter_map(|f| was.get(*f)).any(|f| alone.contains_key(f));
        if back && !lie_on(&along(out, e)?, body, &crowded_before, tol)? {
            return Ok(Some(BoundsApart::LiesAlong));
        }
    }
    for (pair, old) in &before {
        let new = now.get(pair).unwrap_or(&none);
        if as_it_was(pair, old, new) {
            continue;
        }
        for &e in old {
            if !lie_on(&along(body, e)?, out, new, tol)? {
                return Ok(Some(BoundsApart::Parted));
            }
        }
    }
    for (pair, new) in &now {
        let old = before.get(pair).unwrap_or(&none);
        if as_it_was(pair, old, new) {
            continue;
        }
        for &e in new {
            let points = along(out, e)?;
            if lie_on(&points, body, old, tol)? || runs_on(&points, body, old, pair, alone, tol)? {
                continue;
            }
            return Ok(Some(BoundsApart::LiesAlong));
        }
    }
    // An edge left open on a seam of two others, where its face had none before.
    let open = |b: &Body| (0..b.edge_count()).filter(|&e| use_faces(b, e).len() == 1).collect::<Vec<_>>();
    let open_before = open(body);
    for e in open(out) {
        let Some(&face) = use_faces(out, e).first().and_then(|f| was.get(*f)) else { continue };
        let others: Vec<usize> = now
            .iter()
            .filter(|(pair, _)| pair.0 != face && pair.1 != face && (alone.contains_key(&face) || went_back(pair)))
            .flat_map(|(_, edges)| edges.iter().copied())
            .collect();
        let points = along(out, e)?;
        if lie_on(&points, out, &others, tol)? {
            let its: Vec<usize> = open_before.iter().copied().filter(|&b| use_faces(body, b) == [face]).collect();
            if !lie_on(&points, body, &its, tol)? {
                return Ok(Some(BoundsApart::LiesAlong));
            }
        }
    }
    Ok(None)
}

/// Whether the edge through `points` lies on a side of a face of `pair` that went back (`alone`)
/// which holds one of the edges `old` of `body` the two shared.
fn runs_on(points: &[Vec3], body: &Body, old: &[usize], pair: &(usize, usize), alone: &BTreeMap<usize, Body>, tol: f64) -> Result<bool> {
    for back in [pair.0, pair.1].iter().filter_map(|f| alone.get(f)) {
        for side in 0..back.edge_count() {
            if !lie_on(points, back, &[side], tol)? {
                continue;
            }
            for &e in old {
                if lie_on(&along(body, e)?, back, &[side], tol)? {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// Whether faces of `body` are held to each other at a vertex by the vertex alone, so that sewing
/// it back along edges, the faces of `alone` apart and the rest in the pieces their edges join,
/// would let one go: the faces round a vertex stay on it only where the edges that end there and
/// those pieces connect them all.
fn held_by_a_corner(body: &Body, alone: &BTreeMap<usize, Body>) -> bool {
    let mut pieces: Vec<BTreeSet<usize>> = Vec::new();
    for e in 0..body.edge_count() {
        let faces: BTreeSet<usize> = use_faces(body, e).into_iter().filter(|f| !alone.contains_key(f)).collect();
        let (touching, mut apart): (Vec<_>, Vec<_>) = pieces.into_iter().partition(|p| !p.is_disjoint(&faces));
        apart.push(touching.into_iter().flatten().chain(faces).collect());
        pieces = apart;
    }
    ending(body).values().any(|edges| {
        let sets: Vec<BTreeSet<usize>> = edges.iter().map(|&e| use_faces(body, e).into_iter().collect()).collect();
        let round: BTreeSet<usize> = sets.iter().flatten().copied().collect();
        let mut reached: BTreeSet<usize> = round.first().copied().into_iter().collect();
        loop {
            let before = reached.len();
            for set in sets.iter().chain(&pieces) {
                if !set.is_disjoint(&reached) {
                    reached.extend(set.intersection(&round));
                }
            }
            if reached.len() == before {
                return reached.len() < round.len();
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use solidcraft_geom::prelude::*;
    use solidcraft_math::det::DetMath as _;
    use solidcraft_values::{Plane, Seg2, Vec2};

    use super::*;
    use crate::{ExtendLimit, ExtendMode, ExtendOptions, SplitTool, extend_surface_noted};

    const BOUNDS: ExtendOptions<'static> = ExtendOptions { mode: ExtendMode::Natural, limit: ExtendLimit::Bounds, neighbours: true, angle: 0.0 };

    fn area(b: &Body) -> f64 {
        crate::measure(b).unwrap().area
    }

    fn counts(b: &Body) -> (usize, usize, usize) {
        (b.face_count(), b.shell_count(), b.edge_count())
    }

    fn cut(b: &Body, z: f64, keep: Vec3) -> Body {
        crate::trim(b, &SplitTool::Plane(Plane::from_normal(Vec3::new(0.0, 0.0, z), Vec3::Z).unwrap()), keep).unwrap()
    }

    /// The parabola y = x (24 - x) / 48 over 0..24 as a cubic, and the same arc turned a quarter
    /// about (24, 0).
    fn arcs() -> [Seg2; 2] {
        let v = Vec2::new;
        let c = |p0, p1, p2, p3| Seg2::Cubic { p0, p1, p2, p3 };
        [c(v(0.0, 0.0), v(8.0, 4.0), v(16.0, 4.0), v(24.0, 0.0)), c(v(24.0, 0.0), v(28.0, 8.0), v(28.0, 16.0), v(24.0, 24.0))]
    }

    /// The length of each of [`arcs`]: 48 times the integral of sqrt(1 + t^2) over 0..1/2.
    fn long() -> f64 {
        6.0 * 5f64.sqrt() + 24.0 * 0.5f64.det_asinh()
    }

    fn up(segs: &[Seg2]) -> Body {
        crate::extrude_sheet(&Plane::XY, &[segs.to_vec()], 0.0, 20.0).unwrap()
    }

    const LOW: [Vec3; 2] = [Vec3 { x: 12.0, y: 3.0, z: 10.0 }, Vec3 { x: 27.0, y: 12.0, z: 10.0 }];

    /// Both arcs 20 high, cut at z = 10: the two faces go back together as one sheet of 7 edges,
    /// one alone stays sewn up to z = 10 (8 edges), and one after the other, in either order, they
    /// are the sheet both make at once. Nothing is said of any.
    #[test]
    fn faces_back_on_their_bounds_are_sewn_as_they_were() {
        let half = cut(&up(&arcs()), 10.0, Vec3::new(12.0, 3.0, 5.0));
        let check = |b: &Body, at: &[Vec3], want: (usize, usize, usize), height: f64| {
            let (out, said) = extend_surface_noted(b, at, &BOUNDS).unwrap();
            assert_eq!((counts(&out), &said), (want, &vec![]), "{at:?}");
            assert!((area(&out) - height * long()).abs() < 1e-6 * height, "{} vs {}", area(&out), height * long());
            assert!(out.history().is_some());
            out
        };
        let both = check(&half, &LOW, (2, 1, 7), 40.0);
        for [first, second] in [[0, 1], [1, 0]] {
            let one = check(&half, &[LOW[first]], (2, 1, 8), 30.0);
            check(&one, &[LOW[second]], (2, 1, 7), 40.0);
        }
        let again = extend_surface_noted(&both, &[Vec3::new(12.0, 3.0, 20.0), Vec3::new(27.0, 12.0, 20.0)], &BOUNDS).unwrap_err();
        assert!(again.to_string().contains("already lies on its surface's bounds"), "{again}");
    }

    /// One arc's wall cut at z = 10 and its halves sewn: the low one on its bounds lies over the
    /// high one, so it is left apart and said to be; both at once are refused.
    #[test]
    fn a_face_whose_bounds_part_is_left_apart_and_said_to_be() {
        let wall = up(&arcs()[..1]);
        let halves = [5.0, 15.0].map(|z| cut(&wall, 10.0, Vec3::new(12.0, 3.0, z)));
        let sewn = crate::surfaces::stitch(&[&halves[0], &halves[1]], 0.0).unwrap();
        assert_eq!(counts(&sewn), (2, 1, 7));
        let low = Vec3::new(12.0, 3.0, 0.0);
        let (out, said) = extend_surface_noted(&sewn, &[low], &BOUNDS).unwrap();
        assert_eq!((counts(&out), said), ((2, 2, 8), vec![ExtendNote::BoundsLeftApart { why: BoundsApart::Parted }]));
        assert!((area(&out) - 30.0 * long()).abs() < 1e-5);
        let both = extend_surface_noted(&sewn, &[low, Vec3::new(12.0, 3.0, 20.0)], &BOUNDS).unwrap_err();
        assert!(both.to_string().contains("don't meet again along the edges they shared"), "{both}");
    }

    /// The first arc's wall cut at z = 10, the second's in two at z = 14, all sewn: on its bounds
    /// the first would run on along the upper piece, which it was not sewn to.
    #[test]
    fn a_face_that_would_lie_along_another_is_left_apart() {
        let [p, q] = arcs();
        let first = cut(&up(&[p]), 10.0, Vec3::new(12.0, 3.0, 5.0));
        let side = up(&[q]);
        let pieces = [5.0, 18.0].map(|z| cut(&side, 14.0, Vec3::new(27.0, 12.0, z)));
        let sewn = crate::surfaces::stitch(&[&first, &pieces[0], &pieces[1]], 0.0).unwrap();
        let (out, said) = extend_surface_noted(&sewn, &[LOW[0]], &BOUNDS).unwrap();
        assert_eq!((out.shell_count(), said), (2, vec![ExtendNote::BoundsLeftApart { why: BoundsApart::LiesAlong }]));
        assert!((area(&out) - 40.0 * long()).abs() < 1e-5);
    }
}
