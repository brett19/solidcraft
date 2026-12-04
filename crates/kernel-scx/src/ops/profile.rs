//! Sketch-based solids: extrude (every variant) and revolve, from SolidCraft profiles (`Region2`) on a plane.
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

pub(crate) fn extrude(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, regions: &[solidcraft_kernel_api::Region2], start: f64, end: f64, sides: solidcraft_kernel_api::ExtrudeSides<'_>) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = (k, plane, regions, start, end, sides);
    None
}

pub(crate) fn extrude_material(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, regions: &[solidcraft_kernel_api::Region2], start: f64, end: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, regions, start, end);
    None
}

pub(crate) fn extrude_tapered(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, region: &solidcraft_kernel_api::Region2, taper: &solidcraft_kernel_api::Taper) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, region, taper);
    None
}

pub(crate) fn revolve(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, regions: &[solidcraft_kernel_api::Region2], axis: solidcraft_kernel_api::Axis2, angle: f64, whole: bool, sides: solidcraft_kernel_api::RevolveSides<'_>) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = (k, plane, regions, axis, angle, whole, sides);
    None
}
