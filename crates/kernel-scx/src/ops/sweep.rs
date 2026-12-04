//! Sweeps and lofts: sweep along a path, helical sweep, lofts between sections, lofts to a point.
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

pub(crate) fn sweep(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, region: &solidcraft_kernel_api::Region2, path: &[solidcraft_kernel_api::PathSpan], options: &solidcraft_kernel_api::SweepOptions) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, region, path, options);
    None
}

pub(crate) fn sweep_helix(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, region: &solidcraft_kernel_api::Region2, helix: &solidcraft_kernel_api::Helix<'_>) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, region, helix);
    None
}

pub(crate) fn loft_regions(k: &ScxKernel, sections: &[(solidcraft_kernel_api::Plane, solidcraft_kernel_api::Region2)]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, sections);
    None
}

pub(crate) fn loft_to_point(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, section: &solidcraft_kernel_api::Loop2, apex: solidcraft_kernel_api::Vec3, rails: &[Vec<solidcraft_kernel_api::Vec3>], fit: solidcraft_kernel_api::RailFit) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, section, apex, rails, fit);
    None
}

pub(crate) fn loft_to_point_tangent(k: &ScxKernel, plane: &solidcraft_kernel_api::Plane, section: &solidcraft_kernel_api::Loop2, apex: solidcraft_kernel_api::Vec3) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, plane, section, apex);
    None
}

pub(crate) fn loft(k: &ScxKernel, sections: &[(solidcraft_kernel_api::Plane, solidcraft_kernel_api::Loop2)], rails: &[Vec<solidcraft_kernel_api::Vec3>], fit: solidcraft_kernel_api::RailFit) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, sections, rails, fit);
    None
}
