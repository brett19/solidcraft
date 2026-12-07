//! Display levels of detail for triangle meshes, for drawing a large mesh coarser where it is
//! small on screen. Display only: nothing measured, exported or picked reads a simplified mesh.
//! The simplification and its certified deviation are scx's, through the kernel's services
//! ([`solidcraft_kernel_services::mesh_levels`]); this keeps SolidCraft's plain form of them
//! (positions, triangles, an error in mm).

use solidcraft_values::Vec3;

pub use solidcraft_kernel_services::mesh_levels::{Level, MAX_TRIANGLES};

/// The mesh (`positions`, and `triangles` indexing them; corners at the same position are one
/// vertex) simplified to each of `targets` triangles in turn (largest first), one [`Level`] per
/// target reached. Simplification stops early when no edge can collapse any more; the levels made
/// by then are returned, but none that is not at least a fifth smaller than the one before it.
/// Triangles with an index out of range, a point not finite or two corners at one point are
/// left out; an empty, oversized ([`MAX_TRIANGLES`]) or non-manifold mesh has no levels, nor
/// does a level whose deviation scx could not bound.
pub fn levels(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    solidcraft_kernel_services::mesh_levels::levels(positions, triangles, targets)
}

/// Simplify indexed facets as if their positions were stored once per corner in facet order:
/// each referenced position is one vertex, numbered by its first corner, so equally costly
/// collapses give the same result as on expanded facets. Otherwise as [`levels`].
pub fn levels_from_indexed_facets(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    // scx's weld numbers vertices by first corner in facet order in both cases.
    solidcraft_kernel_services::mesh_levels::levels(positions, triangles, targets)
}

#[cfg(test)]
#[path = "simplify_tests.rs"]
mod tests;
