//! scx's [`Changes`] as SolidCraft's history ([`HeldHistory`]), each face and edge by its index
//! ([`ScxBody::ids`]), origins on the operands by theirs.
//!
//! scx's changes are relative to the edited body (operand 0): an entity whose id is not new is
//! operand 0's own, kept; a new one names its origins (a face or edge of operand 0, an entity of
//! another operand, an offset of one, or nothing). An edge with no edge origin is where its two
//! faces meet, and is named by what those faces came from.

use scx_brep::{Changes, EdgeId, Entity, FaceId, Origin};
use scx_num::budget::{Budget, Stop};
use solidcraft_kernel_api::history::{Change, EdgeOrigin, FaceOrigin, FaceProv, Side};
use solidcraft_kernel_api::{BackendError, HeldHistory};

use crate::scx::ScxBody;

/// The most work the look for one edge's place among a face's old ones may do, in scx's units.
const LOOK: u64 = 100_000;

/// The face origins of scx origins, on `ops` (operand 0 the edited body).
fn face_origins(origins: &[Origin], ops: &[&ScxBody]) -> Vec<FaceOrigin> {
    let mut out = Vec::new();
    for o in origins {
        let (operand, entity, offset) = match *o {
            Origin::Face(f) => (0, Entity::Face(f), false),
            Origin::Edge(e) => (0, Entity::Edge(e), false),
            Origin::Offset(e) => (0, e, true),
            Origin::Operand(op, e) => (op.index(), e, false),
            _ => continue,
        };
        let Some(body) = ops.get(operand) else { continue };
        match entity {
            Entity::Face(f) => {
                if let Some(face) = body.ids().face_index(f) {
                    out.push(if offset { FaceOrigin::Offset { operand, face } } else { FaceOrigin::Face { operand, face } });
                }
            }
            Entity::Edge(e) => {
                if let Some(edge) = body.ids().edge_index(e) {
                    out.push(FaceOrigin::Edge { operand, edge });
                }
            }
            _ => {}
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

/// The operands' edges that edge `e` of the result is, is a piece of, took in or lies along, each
/// with its operand's number.
fn edge_sources(e: EdgeId, changes: &Changes) -> Vec<(usize, EdgeId)> {
    let c = &changes.edges;
    let edge = |o: Origin| match o {
        Origin::Edge(x) => Some((0, x)),
        Origin::Operand(op, Entity::Edge(x)) => Some((op.index(), x)),
        _ => None,
    };
    let mut from: Vec<(usize, EdgeId)> = match c.origins(e) {
        None => vec![(0, e)],
        Some(list) => list.iter().copied().filter_map(edge).collect(),
    };
    // An edge merged into this one (a sewn pair) is a source too.
    for m in c.merged.iter().filter(|m| m.survivor == e) {
        from.extend(m.absorbed.iter().map(|&a| (0, a)));
        from.extend(m.taken.iter().copied().filter_map(edge));
    }
    from.extend(c.coincident.iter().filter(|k| k.onto == e).map(|k| (k.operand.index(), k.entity)));
    from
}

/// Whether face `new` of `made`, whose boundary was rewritten, bounds the same region as face `old`
/// of operand `operand`, `before`, it came from: an edge cut at a new vertex, or replaced by one
/// along it, moves no boundary. Its surface is the same, every corner it had is still a corner, and
/// every edge it has runs along one edge it had (its ends and middle on that one).
fn same_region((operand, before): (usize, &ScxBody), old: FaceId, made: &ScxBody, new: FaceId, changes: &Changes, stop: &Stop) -> bool {
    let (Some(old), Some(new)) = (before.body.face(old), made.body.face(new)) else { return false };
    if old.surface() != new.surface() {
        return false;
    }
    let edges_of = |face: scx_brep::Face<'_>| face.uses().map(|u| u.edge().id()).collect::<std::collections::BTreeSet<EdgeId>>();
    let corners = |b: &scx_brep::Brep, edges: &std::collections::BTreeSet<EdgeId>| -> Vec<scx_num::vector3d::Point3> {
        edges.iter().filter_map(|&e| b.edge(e)).flat_map(|e| e.ends()).filter_map(|v| b.vertex(v)).map(|v| v.point()).collect()
    };
    let (old_edges, new_edges) = (edges_of(old), edges_of(new));
    let size = before.body.bounding_box().map_or(1.0, |e| e.max().distance(e.min()));
    let tol = (size * 1e-9).max(1e-7);
    let new_corners = corners(&made.body, &new_edges);
    if !corners(&before.body, &old_edges).iter().all(|p| new_corners.iter().any(|q| p.distance(*q) <= tol)) {
        return false;
    }
    let c = &changes.edges;
    new_edges.iter().all(|&e| {
        // Only operand 0's ids live on in the result: another's are the same by chance.
        if operand == 0 && old_edges.contains(&e) && c.origins(e).is_none() && c.touch(e).is_none() {
            return true;
        }
        let Some(edge) = made.body.edge(e) else { return false };
        let mut points: Vec<scx_num::vector3d::Point3> = edge.ends().iter().filter_map(|&v| made.body.vertex(v)).map(|v| v.point()).collect();
        if let scx_brep::EdgeShape::Curve { curve, interval } = edge.shape() {
            points.push(curve.point(0.5 * (interval.min() + interval.max())));
        }
        let mut budget = Budget::new(LOOK);
        // scx measures a straight edge without a look at the stop.
        let mut along = |was: EdgeId| {
            !stop.is_set() && points.iter().all(|&p| scx_bodyq::edge_distance(&before.body, was, p, &mut budget, stop).is_ok_and(|d| d.mm() <= tol))
        };
        // Those it comes from first, and all the others only where none of them is it.
        let from = edge_sources(e, changes).into_iter().filter(|(of, was)| *of == operand && old_edges.contains(was));
        from.map(|(_, was)| was).any(&mut along) || old_edges.iter().copied().any(along)
    })
}

/// Whether face `f` of `made`, with the origins `created` gives it when it is new, is a face of
/// an operand kept as it was: one of the edited body's that kept its id and its region, or a
/// new face made as a copy of a single face (an operand's, carried over whole).
fn kept(f: FaceId, created: Option<&scx_brep::Origins>, changes: &Changes, made: &ScxBody, ops: &[&ScxBody], stop: &Stop) -> bool {
    let (operand, old) = match created.map(scx_brep::Origins::as_slice) {
        None => match changes.faces.touch(f) {
            None => return !ops.is_empty(),
            Some(scx_brep::Touch::Geometry) => return false,
            Some(scx_brep::Touch::Boundary) => (0, f),
        },
        Some(&[Origin::Face(g)]) => (0, g),
        Some(&[Origin::Operand(op, Entity::Face(g))]) => (op.index(), g),
        Some(_) => return false,
    };
    ops.get(operand).is_some_and(|b| same_region((operand, b), old, made, f, changes, stop))
}

/// Where scx face `f` of the result came from.
fn face_prov(f: FaceId, changes: &Changes, made: &ScxBody, ops: &[&ScxBody], stop: &Stop) -> FaceProv {
    let c = &changes.faces;
    let mut origins: Vec<Origin> = Vec::new();
    let created = c.origins(f);
    match created {
        Some(list) => origins.extend(list.iter().copied()),
        None => origins.push(Origin::Face(f)),
    }
    let mut merged = false;
    for m in c.merged.iter().filter(|m| m.survivor == f) {
        merged = true;
        origins.extend(m.absorbed.iter().map(|&a| Origin::Face(a)));
        origins.extend(m.taken.iter().copied());
    }
    for k in c.coincident.iter().filter(|k| k.onto == f) {
        origins.push(Origin::Operand(k.operand, Entity::Face(k.entity)));
    }
    // A face made at a vertex (a corner patch where blends meet) stands in place of the
    // edges at it the operation made faces along; of all its edges when it made none.
    let at_vertex: Vec<Origin> = origins
        .iter()
        .filter_map(|o| match *o {
            Origin::Vertex(v) => ops.first().and_then(|b| b.body.vertex(v)).map(|v| v.edges().map(|e| e.id()).collect::<Vec<_>>()),
            _ => None,
        })
        .flat_map(|edges| {
            let along: Vec<_> = edges.iter().copied().filter(|&e| c.created.iter().any(|(_, os)| os.contains(Origin::Edge(e)))).collect();
            if along.is_empty() { edges } else { along }
        })
        .map(Origin::Edge)
        .collect();
    origins.extend(at_vertex);
    let origins = face_origins(&origins, ops);
    let faces = origins.iter().filter(|o| matches!(o, FaceOrigin::Face { .. })).count();
    let change = if merged || faces > 1 {
        Change::Merged
    } else if faces == 0 {
        Change::Generated
    } else if c.split_of(f).is_none() && kept(f, created, changes, made, ops, stop) {
        Change::Kept
    } else if c.split_of(f).is_some() {
        Change::Split
    } else {
        Change::Modified
    };
    FaceProv { origins, change }
}

/// The history of `made` over `ops`, from scx's `changes`.
///
/// # Errors
///
/// [`BackendError::Cancelled`] when the work over this thread was stopped by its end: a face looked
/// at after that would be told as changed.
pub(crate) fn of(made: &ScxBody, changes: &Changes, ops: &[&ScxBody]) -> Result<HeldHistory, BackendError> {
    let stop = crate::scx::call_stop();
    let history = told(made, changes, ops, &stop);
    if stop.is_set() { Err(BackendError::Cancelled("history".into())) } else { Ok(history) }
}

/// [`of`], its look at the faces' regions ended by `stop`.
fn told(made: &ScxBody, changes: &Changes, ops: &[&ScxBody], stop: &Stop) -> HeldHistory {
    let mut provs: Vec<FaceProv> = made.ids().faces.iter().map(|&f| face_prov(f, changes, made, ops, stop)).collect();
    // A face that comes from one face alone, where another of the result comes from that one too,
    // is a piece of it: also where the other took in more.
    solidcraft_kernel_api::history::mark_shared_split(&mut provs);
    let faces = provs.iter().cloned().enumerate().map(|(i, p)| (i as u64, p)).collect();
    // The faces (by index) an edge of `made` bounds.
    let made_faces = |e: scx_brep::EdgeId| -> Vec<usize> {
        let mut fs: Vec<usize> = made.body.edge(e).map(|r| r.fins().filter_map(|fin| made.ids().face_index(fin.face)).collect()).unwrap_or_default();
        fs.sort_unstable();
        fs.dedup();
        fs
    };
    let edges = made
        .ids()
        .edges
        .iter()
        .enumerate()
        .map(|(j, e)| {
            let mut origins: Vec<EdgeOrigin> = edge_sources(*e, changes)
                .into_iter()
                .filter_map(|(operand, id)| ops.get(operand)?.ids().edge_index(id).map(|edge| EdgeOrigin::Edge { operand, edge }))
                .collect();
            if origins.is_empty() {
                // Where its two faces meet.
                if let [fa, fb] = made_faces(*e)[..] {
                    let side = |f: usize| provs.get(f).and_then(|p| Side::new(p.origins.iter().copied()));
                    // Between two pieces of one face it comes from nothing.
                    if let (Some(a), Some(b)) = (side(fa), side(fb))
                        && a != b
                    {
                        origins.push(EdgeOrigin::meet(a, b));
                    }
                }
            }
            origins.sort();
            origins.dedup();
            (j as u64, origins)
        })
        .collect();
    HeldHistory { operands: ops.len(), faces, edges }
}

#[cfg(test)]
#[path = "history_tests.rs"]
mod tests;
