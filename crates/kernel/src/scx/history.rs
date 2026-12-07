//! scx's [`Changes`] as SolidCraft's history ([`HeldHistory`]), each face and edge by its index
//! ([`ScxBody::ids`]), origins on the operands by theirs.
//!
//! scx's changes are relative to the edited body (operand 0): an entity whose id is not new is
//! operand 0's own, kept; a new one names its origins (a face or edge of operand 0, an entity of
//! another operand, an offset of one, or nothing). An edge with no edge origin is where its two
//! faces meet, and is named by what those faces came from.

use scx_brep::{Changes, Entity, FaceId, Origin};
use solidcraft_kernel_api::HeldHistory;
use solidcraft_kernel_api::history::{Change, EdgeOrigin, FaceOrigin, FaceProv, Side};

use crate::scx::ScxBody;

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

/// Whether face `new` of `made`, touched as `touch`, bounds the same region as face `old` of
/// `before` it came from: untouched, or only its boundary rewritten (an edge cut at a new
/// vertex, an edge replaced by one along it) without moving it. Its surface is the same, every
/// corner it had is still a corner, and every edge it has runs along one of the edges it had
/// (its ends and middle on one).
fn same_region(before: &ScxBody, old: FaceId, made: &ScxBody, new: FaceId, touch: Option<scx_brep::Touch>) -> bool {
    match touch {
        None => return true,
        Some(scx_brep::Touch::Geometry) => return false,
        Some(scx_brep::Touch::Boundary) => {}
    }
    let (Some(old), Some(new)) = (before.body.face(old), made.body.face(new)) else { return false };
    if old.surface() != new.surface() {
        return false;
    }
    let edges_of = |face: scx_brep::Face<'_>| -> Vec<scx_brep::EdgeId> {
        let mut es: Vec<_> = face.uses().map(|u| u.edge().id()).collect();
        es.sort_unstable();
        es.dedup();
        es
    };
    let corners = |b: &scx_brep::Brep, edges: &[scx_brep::EdgeId]| -> Vec<scx_num::vector3d::Point3> {
        edges.iter().filter_map(|&e| b.edge(e)).flat_map(|e| e.ends()).filter_map(|v| b.vertex(v)).map(|v| v.point()).collect()
    };
    let (old_edges, new_edges) = (edges_of(old), edges_of(new));
    let size = before.body.bounding_box().map_or(1.0, |e| e.max().distance(e.min()));
    let tol = (size * 1e-9).max(1e-7);
    let new_corners = corners(&made.body, &new_edges);
    if !corners(&before.body, &old_edges).iter().all(|p| new_corners.iter().any(|q| p.distance(*q) <= tol)) {
        return false;
    }
    let (mut budget, stop) = (scx_num::budget::Budget::new(10_000), crate::scx::call_stop());
    let on_old = |p: scx_num::vector3d::Point3, budget: &mut scx_num::budget::Budget| {
        old_edges.iter().any(|&e| scx_bodyq::edge_distance(&before.body, e, p, budget, &stop).is_ok_and(|d| d.mm() <= tol))
    };
    new_edges.iter().all(|&e| {
        let Some(edge) = made.body.edge(e) else { return false };
        let mut points: Vec<scx_num::vector3d::Point3> = edge.ends().iter().filter_map(|&v| made.body.vertex(v)).map(|v| v.point()).collect();
        if let scx_brep::EdgeShape::Curve { curve, interval } = edge.shape() {
            points.push(curve.point(0.5 * (interval.min() + interval.max())));
        }
        points.into_iter().all(|p| on_old(p, &mut budget))
    })
}

/// Whether face `f` of `made`, with the origins `created` gives it when it is new, is a face of
/// an operand kept as it was: one of the edited body's that kept its id and its region, or a
/// new face made as a copy of a single face (an operand's, carried over whole).
fn kept(f: FaceId, created: Option<&scx_brep::Origins>, changes: &Changes, made: &ScxBody, ops: &[&ScxBody]) -> bool {
    let copied = match created.map(scx_brep::Origins::as_slice) {
        None => return ops.first().is_some_and(|b| same_region(b, f, made, f, changes.faces.touch(f))),
        Some(&[Origin::Face(g)]) => (0, g),
        Some(&[Origin::Operand(op, Entity::Face(g))]) => (op.index(), g),
        Some(_) => return false,
    };
    ops.get(copied.0).is_some_and(|b| same_region(b, copied.1, made, f, Some(scx_brep::Touch::Boundary)))
}

/// Where scx face `f` of the result came from.
fn face_prov(f: FaceId, changes: &Changes, made: &ScxBody, ops: &[&ScxBody], pieces: usize) -> FaceProv {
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
    } else if c.split_of(f).is_none() && pieces == 1 && kept(f, created, changes, made, ops) {
        Change::Kept
    } else if pieces > 1 || c.split_of(f).is_some() {
        Change::Split
    } else {
        Change::Modified
    };
    FaceProv { origins, change }
}

/// The history of `made` over `ops`, from scx's `changes`.
pub(crate) fn of(made: &ScxBody, changes: &Changes, ops: &[&ScxBody]) -> HeldHistory {
    // How many result faces come from each operand face: a face found in several is split.
    let mut provs: Vec<FaceProv> = made.ids().faces.iter().map(|&f| face_prov(f, changes, made, ops, 1)).collect();
    let mut seen: std::collections::HashMap<FaceOrigin, usize> = std::collections::HashMap::new();
    for p in &provs {
        if let [o @ FaceOrigin::Face { .. }] = p.origins[..] {
            *seen.entry(o).or_insert(0) += 1;
        }
    }
    for p in &mut provs {
        if let [o @ FaceOrigin::Face { .. }] = p.origins[..]
            && seen.get(&o).copied().unwrap_or(0) > 1
        {
            p.change = Change::Split;
        }
    }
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
            let mut origins: Vec<EdgeOrigin> = Vec::new();
            match changes.edges.origins(*e) {
                None => {
                    if let Some(edge) = ops.first().and_then(|b| b.ids().edge_index(*e)) {
                        origins.push(EdgeOrigin::Edge { operand: 0, edge });
                    }
                }
                Some(list) => {
                    for o in list {
                        let (operand, id) = match *o {
                            Origin::Edge(x) => (0, x),
                            Origin::Operand(op, Entity::Edge(x)) => (op.index(), x),
                            _ => continue,
                        };
                        if let Some(edge) = ops.get(operand).and_then(|b| b.ids().edge_index(id)) {
                            origins.push(EdgeOrigin::Edge { operand, edge });
                        }
                    }
                }
            }
            // An edge merged into this one (a sewn pair) is a source too.
            for m in changes.edges.merged.iter().filter(|m| m.survivor == *e) {
                let taken = m.absorbed.iter().map(|&a| Origin::Edge(a)).chain(m.taken.iter().copied());
                for o in taken {
                    let (operand, id) = match o {
                        Origin::Edge(x) => (0, x),
                        Origin::Operand(op, Entity::Edge(x)) => (op.index(), x),
                        _ => continue,
                    };
                    if let Some(edge) = ops.get(operand).and_then(|b| b.ids().edge_index(id)) {
                        origins.push(EdgeOrigin::Edge { operand, edge });
                    }
                }
            }
            for k in changes.edges.coincident.iter().filter(|k| k.onto == *e) {
                if let Some(edge) = ops.get(k.operand.index()).and_then(|b| b.ids().edge_index(k.entity)) {
                    origins.push(EdgeOrigin::Edge { operand: k.operand.index(), edge });
                }
            }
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
