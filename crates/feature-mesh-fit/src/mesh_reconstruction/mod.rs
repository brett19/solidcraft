//! Conservative reconstruction of mechanical meshes: the source's own welding and repair of
//! fins and collinear slivers, then scx's reconstruction (`scx_mesh::reconstruct`): an
//! extrusion, shoulder parts, an intersection of extrusions, a solid of revolution, a mixed body
//! or, failing those, the source's own facets, each accepted by a two-sided fit proof.
//! Geometry is inferred from closed, manifold input, never from a display mesh.
//!
//! Deviations: no upstream counterpart. No recursion.

use std::collections::{BTreeMap, VecDeque};

use scx_brep::Document;
use scx_brep::op::PlainCx;
use scx_mesh::{Fit, Form, MeshError, Weld};
use scx_num::Length;
use scx_num::vector3d::Point3;
use solidcraft_math::prelude::*;
use solidcraft_values::Vec3;

#[cfg(test)]
mod cap;

#[cfg(test)]
mod tests;

/// Owned source triangles used only by mesh reconstruction, never a solid's display mesh.
#[derive(Clone, Debug, Default)]
struct TriMesh {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
}

impl TriMesh {
    /// Signed source volume about a source point, avoiding cancellation from world translation.
    fn volume(&self) -> f64 {
        let origin = self.positions.first().copied().unwrap_or(Vec3::ZERO);
        let mut six = 0.0;
        for &[a, b, c] in &self.triangles {
            if let (Some(a), Some(b), Some(c)) = (self.positions.get(a as usize), self.positions.get(b as usize), self.positions.get(c as usize)) {
                six += (*a - origin).dot((*b - origin).cross(*c - origin));
            }
        }
        six / 6.
    }
}

/// Diagonal of the bounding box, used to scale the welding distance.
fn mesh_size(positions: &[Vec3]) -> f64 {
    let Some(&first) = positions.first() else {
        return 0.;
    };
    let (lo, hi) = positions.iter().fold((first, first), |(lo, hi), p| {
        (Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)), Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)))
    });
    (hi - lo).length()
}

/// Maximum input triangle count. A mesh may also carry up to three vertices per triangle of this limit.
pub const MAX_TRIANGLES: usize = 50_000;

/// The work one reconstruction may do, in scx's deterministic units: past it, it fails.
const WORK_BUDGET: u64 = 1 << 30;

/// The scale-independent normalization used by the welding's area test.
const MIN_DIRECTION: f64 = 1e-9;

fn normalize(v: Vec3) -> Option<Vec3> {
    let length = v.length();
    (length > MIN_DIRECTION && length.is_finite()).then(|| v / length)
}

/// A malformed mesh or a reconstruction that fails a certificate.
fn invalid(message: &'static str) -> ReconstructionError {
    ReconstructionError::Invalid(message.into())
}

/// Version of this producer's face, edge and vertex construction order.
/// Bump this when either representation changes that order; applications include the
/// version in source-bound geometry identities rather than assuming an unstated order.
/// 2: built by scx's reconstruction.
pub const FACE_ORDER_VERSION: u32 = 2;

/// How the converter represented the source mesh.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReconstructionKind {
    /// Certified analytic surfaces: planes, cylinders, and the cones, spheres and tori of a
    /// solid of revolution, including planar shoulders.
    Analytic,
    /// The source mesh's planar facets, with adjacent coplanar triangles joined.
    Faceted,
}

/// A converted solid and the representation selected from its source geometry.
#[derive(Debug)]
pub struct MeshReconstruction {
    /// The closed reconstructed solid.
    pub body: scx_brep::Brep,
    /// Whether analytic reconstruction was certified or the source facets were retained.
    pub kind: ReconstructionKind,
}

/// Why a mesh was not reconstructed.
#[derive(Clone, Debug, thiserror::Error)]
pub enum ReconstructionError {
    /// The source mesh or the tolerance is refused, in words for the user.
    #[error("reconstruct mesh: {0}")]
    Invalid(String),
    /// A source triangle mesh has invalid edge uses after welding and orientation.
    #[error(
        "mesh must be closed and consistently oriented, with two triangles per edge; found {open} open edges, {nonmanifold} non-manifold edges and {inconsistent} inconsistently oriented edges; first invalid edge joins {start:?} and {end:?}"
    )]
    MeshTopology {
        /// Edges used by just one triangle.
        open: usize,
        /// Edges used by more than two triangles.
        nonmanifold: usize,
        /// Edges used twice in the same direction after orientation.
        inconsistent: usize,
        /// First invalid edge's start in source coordinates.
        start: [f64; 3],
        /// First invalid edge's end in source coordinates.
        end: [f64; 3],
    },
    /// The caller stopped the reconstruction.
    #[error("reconstruct mesh: cancelled")]
    Cancelled,
    /// scx's reconstruction failed (its own fault, a budget, a construction or a Boolean).
    #[error("reconstruct mesh: {0}")]
    Kernel(MeshError),
}

impl ReconstructionError {
    /// Whether the input was refused (rather than the work failing or being stopped).
    pub fn is_refusal(&self) -> bool {
        matches!(self, Self::Invalid(_) | Self::MeshTopology { .. })
    }
}

fn mesh_error(error: MeshError) -> ReconstructionError {
    match error {
        MeshError::Stopped => ReconstructionError::Cancelled,
        MeshError::Refused(_) | MeshError::Defect(scx_mesh::MeshDefect::FitExceeded { .. }) => ReconstructionError::Invalid(error.to_string()),
        other => ReconstructionError::Kernel(other),
    }
}

/// Convert a closed indexed source mesh to certified analytic geometry or its own facets.
/// Analytic work limits and failed certificates select the faceted representation of the
/// unchanged welded source; they never refuse a closed mesh solely because it is complex.
/// Runs under the stop of the kernel work over this thread.
///
/// # Errors
/// Malformed source geometry, an invalid tolerance, an original input over its hard budget,
/// cancellation, or scx's failure while constructing the solid.
pub fn reconstruct(positions: &[Vec3], triangles: &[[u32; 3]], tolerance: f64) -> Result<MeshReconstruction, ReconstructionError> {
    if !tolerance.is_finite() || !(1e-6..=1.).contains(&tolerance) {
        return Err(invalid("tolerance must be between 0.000001 and 1 mm"));
    }
    let mesh = weld(positions, triangles, tolerance)?;
    let mut edges: BTreeMap<(u32, u32), (usize, i32)> = BTreeMap::new();
    for &[a, b, c] in &mesh.triangles {
        for (a, b) in [(a, b), (b, c), (c, a)] {
            let entry = edges.entry((a.min(b), a.max(b))).or_default();
            entry.0 += 1;
            entry.1 += if a < b { 1 } else { -1 };
        }
    }
    check_edge_uses(&mesh, &edges)?;
    let point =
        |i: u32| mesh.positions.get(i as usize).map(|p| Point3::new(p.x, p.y, p.z)).ok_or_else(|| invalid("triangle refers to a missing vertex"));
    let soup = mesh.triangles.iter().map(|&[a, b, c]| Ok([point(a)?, point(b)?, point(c)?])).collect::<Result<Vec<_>, ReconstructionError>>()?;
    let doc = Document::default();
    // The welded corners are already one point each: scx joins exactly those.
    let tri = scx_mesh::weld(&soup, Weld::Exact, &doc).map_err(mesh_error)?;
    let token = solidcraft_kernel::stop_token();
    let own = scx_num::budget::Stop::new();
    let stop = token.as_ref().map_or(&own, solidcraft_kernel::runtime::CancelToken::scx_stop);
    let mut plain = PlainCx::with_budget(WORK_BUDGET);
    let mut cx = plain.cx_stopping(&doc, stop);
    let made = scx_mesh::reconstruct(&tri, Fit { deviation: Length::from_mm(tolerance) }, &mut cx).map_err(mesh_error)?;
    let kind = match made.form {
        Form::Faceted { .. } => ReconstructionKind::Faceted,
        _ => ReconstructionKind::Analytic,
    };
    Ok(MeshReconstruction { body: made.body, kind })
}

/// Count every invalid edge use and give one deterministic example in mesh coordinates.
fn check_edge_uses(mesh: &TriMesh, edges: &BTreeMap<(u32, u32), (usize, i32)>) -> Result<(), ReconstructionError> {
    let (mut open, mut nonmanifold, mut inconsistent) = (0, 0, 0);
    let mut first = None;
    for (&edge, &(count, balance)) in edges {
        match count {
            1 => open += 1,
            2 if balance == 0 => continue,
            2 => inconsistent += 1,
            _ => nonmanifold += 1,
        }
        first.get_or_insert(edge);
    }
    if let Some((a, b)) = first {
        let point = |i: u32| mesh.positions.get(i as usize).map(|p| [p.x, p.y, p.z]).ok_or_else(|| invalid("triangle refers to a missing vertex"));
        return Err(ReconstructionError::MeshTopology { open, nonmanifold, inconsistent, start: point(a)?, end: point(b)? });
    }
    Ok(())
}

fn check_budget(positions: &[Vec3], triangles: &[[u32; 3]]) -> Result<(), ReconstructionError> {
    if triangles.len() > MAX_TRIANGLES {
        return Err(invalid("mesh exceeds the conversion limit of 50000 triangles"));
    }
    if positions.len() > MAX_TRIANGLES * 3 {
        return Err(invalid("mesh exceeds the conversion limit of 150000 vertices"));
    }
    Ok(())
}

/// Merge nearby source vertices, discard degenerate triangles and unused vertices, and enforce bounded welding work.
fn weld(source_positions: &[Vec3], source_triangles: &[[u32; 3]], tolerance: f64) -> Result<TriMesh, ReconstructionError> {
    check_budget(source_positions, source_triangles)?;
    let size = mesh_size(source_positions);
    let epsilon = (size.max(1.) * 1e-7).min(tolerance * 0.01).max(1e-9);
    if !epsilon.is_finite() || source_positions.iter().any(|p| [p.x, p.y, p.z].iter().any(|v| !v.is_finite() || (v / epsilon).abs() > 1e15)) {
        return Err(invalid("mesh coordinates exceed the conversion budget"));
    }
    let key = |p: Vec3| ((p.x / epsilon).floor() as i64, (p.y / epsilon).floor() as i64, (p.z / epsilon).floor() as i64);
    let mut grid = BTreeMap::<_, Vec<u32>>::new();
    let mut positions: Vec<Vec3> = Vec::new();
    let mut remap = Vec::new();
    let mut comparisons = 0usize;
    for &p in source_positions {
        let k = key(p);
        let mut found = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &i in grid.get(&(k.0 + dx, k.1 + dy, k.2 + dz)).into_iter().flatten() {
                        comparisons += 1;
                        if comparisons > 8_000_000 {
                            return Err(invalid("vertex welding exceeds its work budget"));
                        }
                        if positions.get(i as usize).is_some_and(|q| q.distance(p) <= epsilon) {
                            found = Some(i);
                            break;
                        }
                    }
                }
            }
        }
        let i = if let Some(i) = found {
            i
        } else {
            let i = u32::try_from(positions.len()).map_err(|_| invalid("too many vertices"))?;
            positions.push(p);
            grid.entry(k).or_default().push(i);
            i
        };
        remap.push(i);
    }
    // Preserve a closed collinear sliver's T-junction by splitting the sole triangle on
    // its long edge. Other zero-area triangles add no surface and are discarded.
    let mut kept = Vec::new();
    let mut slivers = Vec::new();
    for &[a, b, c] in source_triangles {
        let (Some(&a), Some(&b), Some(&c)) = (remap.get(a as usize), remap.get(b as usize), remap.get(c as usize)) else {
            return Err(invalid("missing triangle vertex"));
        };
        let (Some(&pa), Some(&pb), Some(&pc)) = (positions.get(a as usize), positions.get(b as usize), positions.get(c as usize)) else {
            return Err(invalid("missing triangle vertex"));
        };
        if normalize((pb - pa).cross(pc - pa)).is_some() {
            kept.push([a, b, c]);
        } else if a != b && b != c && c != a {
            slivers.extend(
                [(pa.distance(pb), c, a, b), (pb.distance(pc), a, b, c), (pc.distance(pa), b, c, a)]
                    .into_iter()
                    .max_by(|x, y| x.0.total_cmp(&y.0))
                    .map(|(_, middle, u, v)| (u, v, middle)),
            );
        }
    }
    remove_fins(&mut kept);
    resolve_slivers(&mut kept, &slivers)?;
    let mut used: Vec<Option<u32>> = vec![None; positions.len()];
    let mut kept_positions = Vec::new();
    let mut triangles = Vec::new();
    for [a, b, c] in kept {
        let mut keep = |i: u32| -> Result<u32, ReconstructionError> {
            let slot = used.get_mut(i as usize).ok_or_else(|| invalid("missing triangle vertex"))?;
            if let Some(k) = *slot {
                return Ok(k);
            }
            let k = u32::try_from(kept_positions.len()).map_err(|_| invalid("too many vertices"))?;
            kept_positions.push(positions.get(i as usize).copied().ok_or_else(|| invalid("missing triangle vertex"))?);
            *slot = Some(k);
            Ok(k)
        };
        triangles.push([keep(a)?, keep(b)?, keep(c)?]);
    }
    if triangles.is_empty() {
        return Err(invalid("the mesh has no triangle of any area"));
    }
    let mut mesh = TriMesh { positions: kept_positions, triangles };
    // Welding can join formerly separate patches, so make their winding consistent
    // before testing manifoldness and orient a closed shell outward.
    orient(&mut mesh);
    Ok(mesh)
}

/// Remove fins: two triangles on the same three corners that run opposite ways. Their signed
/// areas and volumes cancel, so the pair bounds nothing and adds no surface to the solid; it
/// only puts four triangles on an edge. A triangle given twice the same way is not a fin and
/// stays, for the closed-mesh check to refuse.
fn remove_fins(kept: &mut Vec<[u32; 3]>) {
    let mut ways = BTreeMap::<[u32; 3], (Vec<usize>, Vec<usize>)>::new();
    for (i, &[a, b, c]) in kept.iter().enumerate() {
        let mut corners = [a, b, c];
        corners.sort_unstable();
        // The corners run in ascending cyclic order exactly when two of the three steps rise.
        let rising = usize::from(a < b) + usize::from(b < c) + usize::from(c < a);
        let entry = ways.entry(corners).or_default();
        if rising == 2 {
            entry.0.push(i);
        } else {
            entry.1.push(i);
        }
    }
    let mut fin = vec![false; kept.len()];
    for (forward, backward) in ways.values() {
        for i in forward.iter().zip(backward).flat_map(|(&f, &b)| [f, b]) {
            if let Some(slot) = fin.get_mut(i) {
                *slot = true;
            }
        }
    }
    let mut fin = fin.into_iter();
    kept.retain(|_| !fin.next().unwrap_or(false));
}

/// Resolve the source's collinear slivers without inventing surface or losing edge subdivisions.
/// A sliver splits the one kept triangle on its long side. Where that side is instead a short side
/// of another sliver, no kept triangle runs it until the other has split its own neighbour, so the
/// sliver waits on the side and is taken again when a split makes it, whatever order they came in.
fn resolve_slivers(kept: &mut Vec<[u32; 3]>, slivers: &[(u32, u32, u32)]) -> Result<(), ReconstructionError> {
    let edge = |a: u32, b: u32| (a.min(b), a.max(b));
    let sides = |[a, b, c]: [u32; 3]| [(a, b, c), (b, c, a), (c, a, b)];
    let mut users = BTreeMap::<(u32, u32), Vec<usize>>::new();
    for (i, &t) in kept.iter().enumerate() {
        for (a, b, _) in sides(t) {
            users.entry(edge(a, b)).or_default().push(i);
        }
    }
    let mut ready: VecDeque<_> = slivers.iter().copied().collect();
    let mut waiting = BTreeMap::<(u32, u32), Vec<(u32, u32, u32)>>::new();
    while let Some((u, v, middle)) = ready.pop_front() {
        let Some(&[i]) = users.get(&edge(u, v)).map(Vec::as_slice) else {
            waiting.entry(edge(u, v)).or_default().push((u, v, middle));
            continue;
        };
        let t = kept.get(i).copied().ok_or_else(|| invalid("missing sliver neighbour"))?;
        let Some((x, y, z)) = sides(t).into_iter().find(|&(a, b, _)| edge(a, b) == edge(u, v)) else {
            continue;
        };
        for (a, b, _) in sides(t) {
            if let Some(list) = users.get_mut(&edge(a, b)) {
                list.retain(|&j| j != i);
            }
        }
        let j = kept.len();
        let left = [x, middle, z];
        let right = [middle, y, z];
        *kept.get_mut(i).ok_or_else(|| invalid("missing sliver neighbour"))? = left;
        kept.push(right);
        for (index, tri) in [(i, left), (j, right)] {
            for (a, b, _) in sides(tri) {
                users.entry(edge(a, b)).or_default().push(index);
            }
        }
        // The split's two halves of the long side are the only sides it newly makes for others.
        for side in [edge(x, middle), edge(middle, y)] {
            ready.extend(waiting.remove(&side).into_iter().flatten());
        }
    }
    Ok(())
}

type EdgeUses = BTreeMap<(u32, u32), Vec<(u32, u32, usize)>>;
/// Index oriented edge uses and their owning triangles for closedness checks.
fn edge_map(mesh: &TriMesh) -> EdgeUses {
    let mut edges = EdgeUses::new();
    for (i, &[a, b, c]) in mesh.triangles.iter().enumerate() {
        for (a, b) in [(a, b), (b, c), (c, a)] {
            edges.entry((a.min(b), a.max(b))).or_default().push((a, b, i));
        }
    }
    edges
}

/// Repair the orientation of a welded mesh, as welding can join previously separate patches.
fn orient(mesh: &mut TriMesh) {
    let edges = edge_map(mesh);
    let mut seen = vec![false; mesh.triangles.len()];
    for seed in 0..mesh.triangles.len() {
        let Some(slot @ false) = seen.get_mut(seed) else {
            continue;
        };
        *slot = true;
        let mut stack = vec![seed];
        while let Some(i) = stack.pop() {
            let Some(&[a, b, c]) = mesh.triangles.get(i) else {
                continue;
            };
            for (a, b) in [(a, b), (b, c), (c, a)] {
                let Some([(_, _, left), (_, _, right)]) = edges.get(&(a.min(b), a.max(b))).map(Vec::as_slice) else {
                    continue;
                };
                let other = if *left == i { *right } else { *left };
                let Some(slot @ false) = seen.get_mut(other) else {
                    continue;
                };
                *slot = true;
                let Some(triangle) = mesh.triangles.get_mut(other) else {
                    continue;
                };
                let [x, y, z] = *triangle;
                if [(x, y), (y, z), (z, x)].contains(&(a, b)) {
                    *triangle = [x, z, y];
                }
                stack.push(other);
            }
        }
    }
    if mesh.volume() < 0. && closed(mesh) {
        for triangle in &mut mesh.triangles {
            let [a, b, c] = *triangle;
            *triangle = [a, c, b];
        }
    }
}

/// Require each mesh edge to have exactly two uses with opposite winding.
fn closed(mesh: &TriMesh) -> bool {
    edge_map(mesh).values().all(|v| matches!(v.as_slice(),[(a,b,_),(c,d,_)] if a==d && b==c))
}
