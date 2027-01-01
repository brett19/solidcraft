//! A face a match rebuilt, put back among the other faces of its sheet (main's #36287).
//!
//! A match replaces one face of a surface body and leaves the others alone: each stays the face
//! it was, and every edge the rebuilt face shared with one of them is shared again wherever the
//! rebuilt face's boundary still runs along it. Where it does not (the matched edge itself was
//! shared, a side the match rebuilds has left the edge or got shorter than it), the other face
//! stays where it is with a free edge there, and a note says so. Nothing is refused for it: such
//! a match built before, with the other faces lost. A feature made on the rebuilt face then (an
//! Edit Face on its control points, an Offset to one side) still finds it as it was: scx's stitch
//! keeps a face's surface, and the faces joined to it are turned to its side before they are sewn.

use std::collections::BTreeSet;

use crate::body::Body;
use crate::history::{Change, EdgeOrigin, EdgeProv, FaceOrigin, FaceProv, History};
use crate::matchsurf::reason;
use crate::{KernelError, Result};

/// What the user should know where the faces joined to the rebuilt one no longer face as they did.
pub(crate) const TURNED: &str = "the faces joined to the rebuilt one were turned over with it, so that the sheet faces one way: an Offset or a Thicken made on one of them goes to its other side";

/// What the user should know where the rebuilt face does not face as the target does: the match
/// closed the sheet, whose faces then all face outwards, or the target was turned over (Reverse
/// Normal), which a match saved before `turned_side` does not follow.
pub(crate) const AGAINST: &str = "the rebuilt face faces the other way than the target (as it does where the match closes the sheet, whose faces then all face outwards, or where the target's normal was reversed): an Offset or a Thicken made on it goes to its other side";

/// The note of a rebuilt face that runs through another face of the body.
const CROSSES: &str = "the rebuilt face crosses another face of the body";
/// The note where that could not be decided.
const CROSSING_UNREAD: &str = "whether the rebuilt face crosses the body's other faces could not be checked";

/// Whether failure `e` ends the match: the work was stopped (cancelled, or its allowance spent).
/// Any other, one inside the kernel too, only costs the sheet what it was for, which a note says:
/// the rebuilt face and the faces beside it are made by then.
pub(crate) fn ends(e: &KernelError) -> bool {
    matches!(e.peeled(), KernelError::Stopped(_)) || crate::watch::stopped()
}

/// `sheet` (one face, made from face `face` of `body` by a match to `target`) in the place of that
/// face among the other faces of `body`, with what the user should know of it.
///
/// The faces its shared edges connected to it (its group, [`groups`]) are sewn to it, turned over
/// first where `turn` says the rebuilt face looks the other way, so that the sheet faces one way
/// and the rebuilt face keeps its own side. scx's stitch splits an edge of one that ends part way
/// along the other's, so a side the match made longer or shorter is joined along the part both run.
/// They are sewn within [`sewing_gap`]; the kept side is built that near its edges too
/// ([`kept_side_shared`]). The other groups shared no edge with the face and are put beside it
/// unsewn, as they were. Where the sewing is refused, every piece is put side by side and a note
/// gives the reason; only a stop ([`ends`]), or pieces that make no body at all, is an error.
///
/// The history is over `[body, target]`: the rebuilt face is the body's face, modified, and every
/// other one the face it was, kept.
pub(crate) fn put_back(body: &Body, target: &Body, face: usize, sheet: &Body, turn: bool) -> Result<(Body, Vec<String>)> {
    let rebuilt = Piece { history: replacing(sheet, face), body: sheet.clone() };
    let mut own: Vec<usize> = Vec::new();
    let mut beside = Vec::new();
    for group in groups(body) {
        if group.contains(&face) {
            own = group.into_iter().filter(|f| *f != face).collect();
        } else {
            beside.push(Piece::of(body, &group, false)?);
        }
    }
    let mut notes = Vec::new();
    let mut sewn_back = false;
    let joined = if own.is_empty() {
        vec![rebuilt]
    } else {
        match sewn(&rebuilt, &Piece::of(body, &own, turn)?, sewing_gap(body, face)) {
            Ok(joined) => {
                sewn_back = true;
                vec![joined]
            }
            Err(e) if ends(&e) => return Err(e),
            Err(e) => {
                notes.push(format!(
                    "the rebuilt face could not be joined to the faces next to it ({}): they stay in the body, apart from it",
                    reason(&e)
                ));
                vec![rebuilt, Piece::of(body, &own, false)?]
            }
        }
    };
    let out = side_by_side(joined.into_iter().chain(beside).collect())?;
    let mut history = out.history;
    for f in &mut history.faces {
        let is_rebuilt = matches!(f.origins.as_slice(), [FaceOrigin::Face { face: was, .. }] if *was == face);
        f.change = if is_rebuilt { Change::Modified } else { Change::Kept };
    }
    let out = out.body.with_history(history.renumbered(&[Some(0)], 2)?, &[body, target])?;
    if sewn_back {
        match came_apart(body, face, &out)? {
            0 => {}
            n => notes.push(apart_note(n)),
        }
    }
    match crosses(&out, face) {
        Ok(Some(false)) => {}
        Ok(Some(true)) => notes.push(CROSSES.into()),
        Ok(None) => notes.push(CROSSING_UNREAD.into()),
        Err(e) if ends(&e) => return Err(e),
        Err(e) => notes.push(format!("{CROSSING_UNREAD} ({})", reason(&e))),
    }
    Ok((out, notes))
}

/// Some faces of the matched body as a body of their own, or the rebuilt face, with their history
/// over the matched body alone.
struct Piece {
    body: Body,
    history: History,
}

impl Piece {
    /// The faces `faces` of `body`, turned over when `turn`.
    fn of(body: &Body, faces: &[usize], turn: bool) -> Result<Piece> {
        let picked: Vec<(usize, bool)> = faces.iter().map(|f| (*f, turn)).collect();
        let taken = crate::surfaces::taken(body, &picked)?;
        let history = taken.history().cloned().ok_or_else(|| KernelError::Failed("match: the sheet's faces can't be told apart".into()))?;
        Ok(Piece { body: taken, history })
    }
}

/// The history of `sheet`, the one face that takes the place of face `face`: its edges are new.
fn replacing(sheet: &Body, face: usize) -> History {
    let topology = sheet.topology();
    History {
        operands: 1,
        faces: (0..sheet.face_count()).map(|_| FaceProv { origins: vec![FaceOrigin::Face { operand: 0, face }], change: Change::Modified }).collect(),
        edges: (0..topology.edge_count()).map(|e| EdgeProv { faces: topology.edge_faces(e), origins: Vec::new() }).collect(),
    }
}

/// The two pieces sewn within `gap`; refused where the result does not hold each of their faces once,
/// or is no longer the rebuilt face's side of the sheet.
fn sewn(rebuilt: &Piece, own: &Piece, gap: f64) -> Result<Piece> {
    let body = crate::stitch_at_requested_tolerance(&[&rebuilt.body, &own.body], gap)?;
    let lost = || KernelError::Failed("the sewn sheet does not hold every face once".into());
    let history = body.history().cloned().ok_or_else(lost)?.over(&[&rebuilt.history, &own.history])?;
    let faces: Option<BTreeSet<usize>> = history.faces.iter().map(only_face).collect();
    let count = rebuilt.body.face_count() + own.body.face_count();
    if body.face_count() != count || faces.is_none_or(|f| f.len() != count) {
        return Err(lost());
    }
    Ok(Piece { body, history })
}

/// `pieces` in one body, none sewn to another ([`crate::ops::join_apart`]): each keeps its faces and
/// edges as they are, also where two of them touch.
fn side_by_side(mut pieces: Vec<Piece>) -> Result<Piece> {
    if pieces.len() < 2 {
        return pieces.pop().ok_or_else(|| KernelError::Internal("match: no faces to put together".into()));
    }
    let lost = || KernelError::Failed("match: the sheet's faces could not be put together".into());
    let bodies: Vec<Body> = pieces.iter().map(|p| p.body.clone()).collect();
    let body = crate::ops::join_apart(&bodies)?.ok_or_else(lost)?;
    let parts: Vec<&History> = pieces.iter().map(|p| &p.history).collect();
    let history = body.history().cloned().ok_or_else(lost)?.over(&parts)?;
    Ok(Piece { body, history })
}

/// The faces of `body` in groups connected by the edges they share, each group in face order.
fn groups(body: &Body) -> Vec<Vec<usize>> {
    let topology = body.topology();
    let mut group: Vec<usize> = (0..body.face_count()).collect();
    for e in 0..topology.edge_count() {
        let of: BTreeSet<usize> = topology.edge_faces(e).iter().filter_map(|f| group.get(*f).copied()).collect();
        let Some(&low) = of.first() else { continue };
        for g in &mut group {
            if of.contains(g) {
                *g = low;
            }
        }
    }
    let names: BTreeSet<usize> = group.iter().copied().collect();
    names.into_iter().map(|n| (0..group.len()).filter(|f| group.get(*f) == Some(&n)).collect()).collect()
}

/// The edges of `body` that its faces `a` and `b` share.
pub(crate) fn shared_edges(body: &Body, a: usize, b: usize) -> Vec<usize> {
    let topology = body.topology();
    let both = |e: &usize| {
        let of = topology.edge_faces(*e);
        of.contains(&a) && of.contains(&b)
    };
    (0..topology.edge_count()).filter(both).collect()
}

/// The faces of `body` that share an edge with its face `face`.
pub(crate) fn neighbours(body: &Body, face: usize) -> BTreeSet<usize> {
    let topology = body.topology();
    let beside = (0..topology.edge_count()).map(|e| topology.edge_faces(e)).filter(|of| of.contains(&face));
    beside.flatten().filter(|f| *f != face).collect()
}

/// How far apart the rebuilt face and the faces next to it may be and still be sewn: ten times the
/// body's tolerance, or twice the widest tolerance of the edges the face shared (the match reads its
/// kept side on the face's surface, within the edge's tolerance of the edge itself).
fn sewing_gap(body: &Body, face: usize) -> f64 {
    let shared = neighbours(body, face).into_iter().flat_map(|g| shared_edges(body, face, g));
    shared.filter_map(|e| body.edge_tolerance(e)).fold(5.0 * body.tolerance(), f64::max) * 2.0
}

/// How near the edges of its kept side (`far`, edges of face `face` of `body`) the rebuilt face's
/// own must run to be sewn to the other faces that share one of them: half [`sewing_gap`]. `None`
/// where no other face does.
pub(crate) fn kept_side_shared(body: &Body, face: usize, far: &[usize]) -> Option<f64> {
    let topology = body.topology();
    far.iter().any(|e| topology.edge_faces(*e).iter().any(|f| *f != face)).then(|| 0.5 * sewing_gap(body, face))
}

/// The one face of the matched body that a face with history `f` is.
fn only_face(f: &FaceProv) -> Option<usize> {
    match f.origins.as_slice() {
        [FaceOrigin::Face { operand: 0, face }] => Some(*face),
        _ => None,
    }
}

/// The face of the matched body each face of `out` is, by its history.
pub(crate) fn origins(out: &Body) -> Result<Vec<usize>> {
    let lost = || KernelError::Failed("match: the sheet's faces can't be told apart".into());
    out.history().ok_or_else(lost)?.faces.iter().map(only_face).collect::<Option<Vec<_>>>().ok_or_else(lost)
}

/// How many faces that shared an edge with face `face` of `body` are no longer joined to it all
/// along the edges they shared: some piece of such an edge in `out` lies on the other face alone.
fn came_apart(body: &Body, face: usize, out: &Body) -> Result<usize> {
    let was = origins(out)?;
    let edges = &out.history().ok_or_else(|| KernelError::Failed("match: the sheet's history is lost".into()))?.edges;
    let open = |e: usize| {
        let pieces = edges.iter().filter(|p| p.origins.contains(&EdgeOrigin::Edge { operand: 0, edge: e }));
        pieces.clone().next().is_none() || pieces.into_iter().any(|p| !p.faces.iter().any(|f| was.get(*f) == Some(&face)))
    };
    Ok(neighbours(body, face).into_iter().filter(|g| shared_edges(body, face, *g).into_iter().any(open)).count())
}

/// The note of `n` faces next to the rebuilt one that are no longer joined to it all along the
/// edges they shared.
fn apart_note(n: usize) -> String {
    match n {
        1 => {
            "the rebuilt face is no longer joined to a face next to it all along the edge they shared: that face stays in the body, open there".into()
        }
        n => format!(
            "the rebuilt face is no longer joined to {n} faces next to it all along the edges they shared: those faces stay in the body, open there"
        ),
    }
}

/// Whether the rebuilt face of `out` (the one that was the matched body's face `face`) runs through
/// another of its faces, by scx's check of those pairs (`scx_check::faces_cross_of`): faces that
/// meet along an edge, touch, or end on one another do not. `None` where scx leaves a pair undecided
/// and finds no other that crosses.
fn crosses(out: &Body, face: usize) -> Result<Option<bool>> {
    let now = origins(out)?.iter().position(|f| *f == face).ok_or_else(|| KernelError::Failed("the rebuilt face is missing".into()))?;
    let own = out.face_id(now)?;
    let mut pairs = BTreeSet::new();
    for g in (0..out.face_count()).filter(|g| *g != now) {
        let other = out.face_id(g)?;
        pairs.insert((own.min(other), own.max(other)));
    }
    if pairs.is_empty() {
        return Ok(Some(false));
    }
    let brep = out.scx()?;
    let found = crate::scx::with_cx(|cx| scx_check::faces_cross_of(brep, &pairs, cx))
        .map_err(|e| if crate::watch::stopped() { KernelError::Stopped("match: cancelled".into()) } else { KernelError::Failed(e.name().into()) })?;
    if found.list.iter().any(|f| matches!(f, scx_check::Finding::FacesCross { .. })) {
        return Ok(Some(true));
    }
    let undecided = found.undecided.iter().any(|u| matches!(u, scx_check::Undecided::FacesCross { .. } | scx_check::Undecided::SsiRefused { .. }));
    Ok((!undecided).then_some(false))
}

#[cfg(test)]
#[path = "match_sheet_tests.rs"]
mod tests;
