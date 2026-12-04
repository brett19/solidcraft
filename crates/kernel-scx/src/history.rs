//! scx's [`Changes`] as SolidCraft's history ([`HeldHistory`]), each face and edge by record
//! index, origins on the operands by theirs.
//!
//! scx's changes are relative to the edited body (operand 0): an entity whose id is not new is
//! operand 0's own, kept; a new one names its origins (a face or edge of operand 0, an entity of
//! another operand, an offset of one, or nothing). An edge with no edge origin is where its two
//! faces meet, and is named by what those faces came from.

use scx_brep::{Changes, Entity, FaceId, Origin};
use solidcraft_kernel_api::HeldHistory;
use solidcraft_kernel_api::record::brep::history::{Change, EdgeOrigin, FaceOrigin, FaceProv, Side};

use crate::ScxBody;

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
                if let Some(face) = body.face_index(f) {
                    out.push(if offset { FaceOrigin::Offset { operand, face } } else { FaceOrigin::Face { operand, face } });
                }
            }
            Entity::Edge(e) => {
                if let Some(edge) = body.edge_index(e) {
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

/// Where scx face `f` of the result came from.
fn face_prov(f: FaceId, changes: &Changes, ops: &[&ScxBody], pieces: usize) -> FaceProv {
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
    let origins = face_origins(&origins, ops);
    let faces = origins.iter().filter(|o| matches!(o, FaceOrigin::Face { .. })).count();
    let change = if merged || faces > 1 {
        Change::Merged
    } else if faces == 0 {
        Change::Generated
    } else if created.is_none() && c.split_of(f).is_none() && c.touch(f).is_none() && pieces == 1 {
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
    let mut provs: Vec<FaceProv> = made
        .face_of_record
        .iter()
        .map(|f| match f {
            Some(f) => face_prov(*f, changes, ops, 1),
            None => FaceProv { origins: Vec::new(), change: Change::Generated },
        })
        .collect();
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
    let edges = made
        .edge_of_record
        .iter()
        .enumerate()
        .map(|(j, e)| {
            let Some(e) = e else { return (j as u64, Vec::new()) };
            let mut origins: Vec<EdgeOrigin> = Vec::new();
            match changes.edges.origins(*e) {
                None => {
                    if let Some(edge) = ops.first().and_then(|b| b.edge_index(*e)) {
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
                        if let Some(edge) = ops.get(operand).and_then(|b| b.edge_index(id)) {
                            origins.push(EdgeOrigin::Edge { operand, edge });
                        }
                    }
                }
            }
            for k in changes.edges.coincident.iter().filter(|k| k.onto == *e) {
                if let Some(edge) = ops.get(k.operand.index()).and_then(|b| b.edge_index(k.entity)) {
                    origins.push(EdgeOrigin::Edge { operand: k.operand.index(), edge });
                }
            }
            if origins.is_empty() {
                // Where its two faces meet.
                let mut fs: Vec<usize> = made.record.edges.get(j).map(|r| r.uses.iter().map(|u| u.face as usize).collect()).unwrap_or_default();
                fs.sort_unstable();
                fs.dedup();
                if let [fa, fb] = fs[..] {
                    let side = |f: usize| provs.get(f).and_then(|p| Side::new(p.origins.iter().copied()));
                    if let (Some(a), Some(b)) = (side(fa), side(fb)) {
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
