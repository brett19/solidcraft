//! Splits and trims: split faces, split a body by a plane/face/curves/sheet, trim and keep.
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

pub(crate) fn split_faces(k: &ScxKernel, body: &dyn HeldBody, faces: &[u64], tool: &HeldSplitTool<'_>) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, faces, tool);
    None
}

pub(crate) fn split_body(k: &ScxKernel, body: &dyn HeldBody, tool: &HeldSplitTool<'_>) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = (k, body, tool);
    None
}

pub(crate) fn split_body_by_faces(k: &ScxKernel, body: &dyn HeldBody, sheet: &dyn HeldBody, face: u64, faces: &[u64]) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = (k, body, sheet, face, faces);
    None
}

pub(crate) fn split_body_by_sheet_where_it_cuts(k: &ScxKernel, body: &dyn HeldBody, sheet: &dyn HeldBody, face: u64) -> Option<Result<Option<Vec<Arc<dyn HeldBody>>>, BackendError>> {
    let _ = (k, body, sheet, face);
    None
}

pub(crate) fn trim_keep(k: &ScxKernel, body: &dyn HeldBody, tool: &HeldSplitTool<'_>, keep: solidcraft_kernel_api::TrimKeep<'_>) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, tool, keep);
    None
}
