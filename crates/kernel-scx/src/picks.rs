//! Points that pick a body's faces and edges, resolved as SolidCraft resolves them for solidcore
//! (the nearest face or edge of the record, [`solidcraft_kernel::Body::nearest_edge`] and
//! [`solidcraft_kernel::Body::nearest_face`]), then mapped to scx's ids. Every operation that
//! takes picks uses these, so a pick names on scx what it named on solidcore.

use scx_brep::{EdgeId, FaceId};
use solidcraft_kernel_api::{BackendError, Vec3};

use crate::ScxBody;

/// How far a pick may lie from its edge (mm): any distance; the nearest edge is taken.
const EDGE_REACH: f64 = 1e6;

fn solidcraft(b: &ScxBody) -> Result<&solidcraft_kernel::Body, BackendError> {
    b.solidcraft
        .get_or_init(|| solidcraft_kernel::Body::from_record(b.record.clone()).ok())
        .as_ref()
        .ok_or_else(|| BackendError::Failed("scx picks: the body's record does not open".into()))
}

/// The record edge index nearest each point.
pub(crate) fn edge_indices(b: &ScxBody, points: &[Vec3]) -> Result<Vec<usize>, BackendError> {
    let body = solidcraft(b)?;
    points
        .iter()
        .map(|&p| {
            let found = body.nearest_edge(p, EDGE_REACH).map_err(|e| BackendError::Failed(format!("scx picks: {e}")))?;
            found.map(|(e, _)| e).ok_or_else(|| BackendError::Invalid(format!("no edge near ({}, {}, {})", p.x, p.y, p.z)))
        })
        .collect()
}

/// The scx edge nearest each point.
pub(crate) fn edges(b: &ScxBody, points: &[Vec3]) -> Result<Vec<EdgeId>, BackendError> {
    edge_indices(b, points)?
        .into_iter()
        .map(|i| b.edge_of_record.get(i).copied().flatten().ok_or_else(|| BackendError::Unsupported("a pick on a seam the record made".into())))
        .collect()
}

/// The record face index nearest each point.
pub(crate) fn face_indices(b: &ScxBody, points: &[Vec3]) -> Result<Vec<usize>, BackendError> {
    let body = solidcraft(b)?;
    points
        .iter()
        .map(|&p| body.nearest_face(p).map(|(_, f)| f).ok_or_else(|| BackendError::Invalid(format!("no face near ({}, {}, {})", p.x, p.y, p.z))))
        .collect()
}

/// The scx face nearest each point.
pub(crate) fn faces(b: &ScxBody, points: &[Vec3]) -> Result<Vec<FaceId>, BackendError> {
    face_indices(b, points)?
        .into_iter()
        .map(|i| b.face_of_record.get(i).copied().flatten().ok_or_else(|| BackendError::Failed("a picked face scx has no id for".into())))
        .collect()
}
