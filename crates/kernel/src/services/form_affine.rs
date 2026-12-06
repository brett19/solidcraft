//! Checked affine maps (`scx_num::affine_fit`).

use scx_num::affine_fit as fit;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_values::Vec3;

use crate::{KernelError, Result};

pub use fit::{Fit, between as fit_between, frame_point, frame_vector, mapped_axes, proper_axes};
pub use scx_num::math::Affine as Matrix;

/// The largest angle (radians) `rigid` reads as no turn.
const ANGLE_TOLERANCE: f64 = 1e-12;

/// Rotate about the line through `origin`, then translate.
pub fn rigid(translation: Vec3, origin: Vec3, axis: Vec3, angle: f64) -> Result<Matrix> {
    if !(translation.is_finite() && origin.is_finite() && angle.is_finite()) {
        return Err(KernelError::Invalid("non-finite transform".into()));
    }
    fit::rigid_motion(
        XVec3::new(translation.x, translation.y, translation.z),
        Point3::new(origin.x, origin.y, origin.z),
        XVec3::new(axis.x, axis.y, axis.z),
        angle,
        ANGLE_TOLERANCE,
    )
    .ok_or_else(|| KernelError::Invalid("invalid rigid transform".into()))
}
