//! Blends: fillets (constant, per-edge radius, setback, overflow-aware) and chamfers, on edges picked by point.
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

pub(crate) fn fillet(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], radius: f64, turn: solidcraft_kernel_api::FilletTurn) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, radius, turn);
    None
}

pub(crate) fn fillet_removing(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], radius: f64, turn: solidcraft_kernel_api::FilletTurn) -> Option<Result<(Arc<dyn HeldBody>, Vec<solidcraft_kernel_api::Vec3>), BackendError>> {
    let _ = (k, body, edges, radius, turn);
    None
}

pub(crate) fn fillet_each(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], radii: &[f64], turn: solidcraft_kernel_api::FilletTurn) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, radii, turn);
    None
}

pub(crate) fn chamfer_sides(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], d1: f64, side: solidcraft_kernel_api::ChamferSide, flip: bool) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, d1, side, flip);
    None
}

pub(crate) fn fillet_setback(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], radius: f64, setbacks: &[(solidcraft_kernel_api::Vec3, f64)]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, radius, setbacks);
    None
}

pub(crate) fn chamfer_carrying_face(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], distance: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, distance);
    None
}

pub(crate) fn chamfer_sides_carrying_face(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], d1: f64, side: solidcraft_kernel_api::ChamferSide, flip: bool) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, d1, side, flip);
    None
}

pub(crate) fn chamfer(k: &ScxKernel, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], distance: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, edges, distance);
    None
}
