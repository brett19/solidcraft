//! Offsets: shell, thicken, offset faces, move/turn a face, draft.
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

pub(crate) fn shell(k: &ScxKernel, body: &dyn HeldBody, open: &[solidcraft_kernel_api::Vec3], thickness: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, open, thickness);
    None
}

pub(crate) fn thicken(k: &ScxKernel, body: &dyn HeldBody, thickness: f64, symmetric: bool) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, thickness, symmetric);
    None
}

pub(crate) fn offset_faces(k: &ScxKernel, body: &dyn HeldBody, at: &[solidcraft_kernel_api::Vec3], distance: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, at, distance);
    None
}

pub(crate) fn transform_face(k: &ScxKernel, body: &dyn HeldBody, at: solidcraft_kernel_api::Vec3, translate: solidcraft_kernel_api::Vec3, origin: solidcraft_kernel_api::Vec3, axis: solidcraft_kernel_api::Vec3, angle: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, at, translate, origin, axis, angle);
    None
}

pub(crate) fn draft(k: &ScxKernel, body: &dyn HeldBody, faces: &[solidcraft_kernel_api::Vec3], neutral: &solidcraft_kernel_api::Plane, pull: solidcraft_kernel_api::Vec3, angle: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, faces, neutral, pull, angle);
    None
}
