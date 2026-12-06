//! SolidCraft's plain value types: points and vectors ([`Vec2`], [`Vec3`]), sketch planes
//! ([`Plane`]) and planar profiles ([`Seg2`], [`Loop2`], [`Region2`]).
//!
//! Every SolidCraft crate takes them from here, never from `cad_values` or a kernel crate, so
//! moving to scx-num's types is a change to this crate and the code that uses them, not to
//! imports (docs/scx-value-types.md). Today they are `cad_values`'s.
#![forbid(unsafe_code)]

pub use cad_values::*;

/// The modules under their own paths, as `cad_values` names them.
pub mod plane {
    pub use cad_values::plane::*;
}
/// Planar profiles.
pub mod profile {
    pub use cad_values::profile::*;
}
/// Points and vectors.
pub mod vec {
    pub use cad_values::vec::*;
}

/// The display mesh: one type from the kernel's tessellation to the viewport.
pub mod mesh;
pub mod wire;

pub use mesh::{Mesh, MeshBufferLimits};
