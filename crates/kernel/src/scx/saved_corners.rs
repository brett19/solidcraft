//! Corners of a body saved before scx that one of its edges stops short of.
//!
//! Delete Face of 0.70.0 cut the edge between a wall and the end of a round off after 0.017 mm of its
//! 4.27 mm, and left its end vertex where the whole edge ends (#38574). Each of the two faces then
//! closes its outline its own way, and the record states no tolerance that says so. Such a record opens
//! with the corner's accuracy raised to the gap; which shape the design showed there, it does not tell.

use scx_brep::op::Raise;
use scx_brep::{Entity, VertexId};
use solidcraft_solidcore_compat::record::Brep;

/// The gap (mm) past what the record states that is no rounding: the widest accuracy scx's check
/// takes a corner of a modelled body to have.
const GAP: f64 = 0.02;

/// How far (mm) the widest of `raised`, the raises opening `solid` made, leaves a corner from an
/// edge that ends there, past the tolerances the record states for the corner and its edges; `None`
/// where none does by more than [`GAP`]. `vertices` are the ids of the record's own, in its order.
pub(super) fn open_corner(solid: &Brep, vertices: &[VertexId], raised: &[Raise]) -> Option<f64> {
    let gap = |r: &Raise| {
        let Entity::Vertex(id) = r.entity else { return None };
        let at = vertices.iter().position(|v| *v == id)?;
        let meets = |e: &&solidcraft_solidcore_compat::record::Edge| e.vertices.iter().any(|v| usize::try_from(*v) == Ok(at));
        let stated = solid.edges.iter().filter(meets).map(|e| e.tolerance).fold(solid.vertices.get(at)?.tolerance, f64::max);
        let gap = r.after.length().mm();
        (gap > stated + GAP).then_some(gap)
    };
    raised.iter().filter_map(gap).reduce(f64::max)
}
