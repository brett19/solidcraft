//! Queries a held scx body answers from its own form, and restoring a stored body.
//!
//! Each function answers the `HeldKernel`/`HeldBody` method of its name; `None` falls back to
//! solidcore (counted).

use std::sync::Arc;

#[allow(unused_imports)]
use solidcraft_kernel_api::{
    BackendError, Certainty, ClassifiedPoint, FaceExact, FaceHit, HeldBody, HeldCurve, HeldMass, HeldMesh, HeldPlane, HeldSplitTool, HeldSurface, Rigor,
    StoredBody, Validity,
};

#[allow(unused_imports)]
use crate::{ScxBody, ScxKernel};

pub(crate) fn restore(k: &ScxKernel, stored: &StoredBody) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, stored);
    None
}

pub(crate) fn is_sheet(b: &ScxBody) -> Option<bool> {
    let _ = (b);
    None
}

pub(crate) fn tessellate(b: &ScxBody, chord: f64, angle: Option<f64>) -> Option<Result<HeldMesh, BackendError>> {
    let _ = (b, chord, angle);
    None
}

pub(crate) fn ray(b: &ScxBody, origin: [f64; 3], direction: [f64; 3]) -> Option<Result<Vec<FaceHit>, BackendError>> {
    let _ = (b, origin, direction);
    None
}

pub(crate) fn classify(b: &ScxBody, point: [f64; 3]) -> Option<Result<ClassifiedPoint, BackendError>> {
    let _ = (b, point);
    None
}

pub(crate) fn face_surface(b: &ScxBody, face: u64) -> Option<Result<HeldSurface, BackendError>> {
    let _ = (b, face);
    None
}

pub(crate) fn vertex_point(b: &ScxBody, vertex: u64) -> Option<Result<[f64; 3], BackendError>> {
    let _ = (b, vertex);
    None
}

pub(crate) fn face_plane(b: &ScxBody, face: u64) -> Option<Result<Option<HeldPlane>, BackendError>> {
    let _ = (b, face);
    None
}

pub(crate) fn edge_curve(b: &ScxBody, edge: u64) -> Option<Result<Box<dyn HeldCurve>, BackendError>> {
    let _ = (b, edge);
    None
}

pub(crate) fn store(b: &ScxBody) -> Option<Result<StoredBody, BackendError>> {
    let _ = (b);
    None
}

pub(crate) fn face_exact(b: &ScxBody, face: u64) -> Option<Result<FaceExact, BackendError>> {
    let _ = (b, face);
    None
}

pub(crate) fn face_sense(b: &ScxBody, face: u64) -> Option<Result<bool, BackendError>> {
    let _ = (b, face);
    None
}

pub(crate) fn edge_tolerance(b: &ScxBody, edge: u64) -> Option<Result<f64, BackendError>> {
    let _ = (b, edge);
    None
}

pub(crate) fn vertex_tolerance(b: &ScxBody, vertex: u64) -> Option<Result<f64, BackendError>> {
    let _ = (b, vertex);
    None
}

pub(crate) fn moved(b: &ScxBody, matrix: [[f64; 4]; 4]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (b, matrix);
    None
}

pub(crate) fn mass(b: &ScxBody) -> Option<Result<HeldMass, BackendError>> {
    let _ = (b);
    None
}

pub(crate) fn check(b: &ScxBody, faces: Option<&[u64]>, rigor: Rigor) -> Option<Result<Validity, BackendError>> {
    let _ = (b, faces, rigor);
    None
}

pub(crate) fn prove(b: &ScxBody, faces: Option<&[u64]>) -> Option<Result<Vec<(u64, Certainty)>, BackendError>> {
    let _ = (b, faces);
    None
}
