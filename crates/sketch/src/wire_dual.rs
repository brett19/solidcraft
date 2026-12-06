//! The kernel's derivative-aware numbers and their record-vector conversion.

pub use solidcraft_kernel::services::constraint::{Dual, Num, V};

#[cfg(test)]
pub use solidcraft_kernel::services::constraint::N;

/// A constant solver vector from a point or direction.
pub fn of<T: Num>(p: solidcraft_values::Vec3) -> V<T> {
    V::of([p.x, p.y, p.z])
}

/// The side a line-to-plane dimension drives, allowing 1e-9 mm of rounding.
pub fn plane_reversed(start: V<f64>, end: V<f64>, normal: V<f64>) -> bool {
    let run = end - start;
    run.dot(normal) < -1e-9 * run.len().max(1.0)
}
