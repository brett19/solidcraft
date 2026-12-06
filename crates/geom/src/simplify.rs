//! Display levels of detail for triangle meshes, for drawing a large mesh coarser where it is
//! small on screen. Display only: nothing measured, exported or picked reads a simplified mesh.
//! The simplification and its certified deviation are scx's (`scx_mesh::levels`); this keeps
//! SolidCraft's plain form of them (positions, triangles, an error in mm).

use scx_mesh::{Report, TriMesh, Weld};
use scx_num::budget::{Budget, Stop};
use scx_num::units::Length;
use scx_num::vector3d::Point3;
use solidcraft_values::Vec3;

/// Most triangles [`levels`] simplifies (more: no levels).
pub const MAX_TRIANGLES: usize = scx_mesh::MAX_LEVEL_TRIANGLES;

/// The work one call may spend (scx budget units): ample for the largest mesh taken, so that it
/// bounds a runaway, never an ordinary simplification.
const WORK: u64 = 1 << 40;

/// How precisely a level's deviation is enclosed, as a share of the mesh's size.
const PRECISION_SHARE: f64 = 1e-3;

/// A simplified copy of a mesh.
#[derive(Clone, Debug, Default)]
pub struct Level {
    /// The vertices that remain.
    pub positions: Vec<Vec3>,
    /// The triangles that remain, as indices into `positions`.
    pub triangles: Vec<[u32; 3]>,
    /// How far (mm) the level lies from the original surface, at most: scx's certified bound
    /// on the Hausdorff distance, never below a finer level's.
    pub error: f64,
}

/// The mesh (`positions`, and `triangles` indexing them; corners at the same position are one
/// vertex) simplified to each of `targets` triangles in turn (largest first), one [`Level`] per
/// target reached. Simplification stops early when no edge can collapse any more; the levels made
/// by then are returned, but none that is not at least a fifth smaller than the one before it.
/// Triangles with an index out of range, a point not finite or two corners at one point are
/// left out; an empty, oversized ([`MAX_TRIANGLES`]) or non-manifold mesh has no levels, nor
/// does a level whose deviation scx could not bound.
pub fn levels(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    make_levels(positions, triangles, targets)
}

/// Simplify indexed facets as if their positions were stored once per corner in facet order:
/// each referenced position is one vertex, numbered by its first corner, so equally costly
/// collapses give the same result as on expanded facets. Otherwise as [`levels`].
pub fn levels_from_indexed_facets(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    // scx's weld numbers vertices by first corner in facet order in both cases.
    make_levels(positions, triangles, targets)
}

fn make_levels(positions: &[Vec3], triangles: &[[u32; 3]], targets: &[usize]) -> Vec<Level> {
    if triangles.is_empty() || triangles.len() > MAX_TRIANGLES {
        return Vec::new();
    }
    let finite = |p: &Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let point = |p: &Vec3| Point3::new(p.x + 0.0, p.y + 0.0, p.z + 0.0);
    let mut soup: Vec<[Point3; 3]> = Vec::new();
    if soup.try_reserve_exact(triangles.len()).is_err() {
        return Vec::new();
    }
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for t in triangles {
        let corner = |i: u32| positions.get(i as usize).filter(|p| finite(p)).map(point);
        let (Some(a), Some(b), Some(c)) = (corner(t[0]), corner(t[1]), corner(t[2])) else {
            continue;
        };
        if a == b || b == c || c == a {
            continue;
        }
        for p in [a, b, c] {
            for ((l, h), x) in low.iter_mut().zip(high.iter_mut()).zip([p.x, p.y, p.z]) {
                *l = l.min(x);
                *h = h.max(x);
            }
        }
        soup.push([a, b, c]);
    }
    if soup.is_empty() {
        return Vec::new();
    }
    let Ok(mesh) = scx_mesh::weld(&soup, Weld::Exact, &scx_brep::Document::default()) else {
        return Vec::new();
    };
    drop(soup);
    let size = low.iter().zip(&high).map(|(l, h)| (h - l).powi(2)).sum::<f64>().sqrt();
    let within = Length::from_mm((size * PRECISION_SHARE).max(1e-9));
    let mut budget = Budget::new(WORK);
    let Ok(levels) = scx_mesh::levels(&mesh, targets, Report::Deviation { within }, &mut budget, &Stop::new()) else {
        return Vec::new();
    };
    levels.into_iter().filter_map(|level| Some(plain(&level.mesh, level.deviation?.mm()))).collect()
}

/// A level of scx's in SolidCraft's plain form.
fn plain(mesh: &TriMesh, error: f64) -> Level {
    Level {
        positions: mesh.positions().iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect(),
        triangles: mesh.triangles().iter().map(|t| t.map(|v| v.index() as u32)).collect(),
        error,
    }
}

#[cfg(test)]
#[path = "simplify_tests.rs"]
mod tests;
