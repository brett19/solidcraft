//! SolidCraft's vectors as scx's and back, at the scx calls.

use solidcraft_values::Vec3;

/// A point of SolidCraft's as scx's.
pub(crate) fn point(v: Vec3) -> scx_num::vector3d::Point3 {
    scx_num::vector3d::Point3::new(v.x, v.y, v.z)
}

/// A vector of SolidCraft's as scx's.
pub(crate) fn vector(v: Vec3) -> scx_num::vector3d::Vec3 {
    scx_num::vector3d::Vec3::new(v.x, v.y, v.z)
}

/// A point of scx's as SolidCraft's.
pub(crate) fn from_point(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}
