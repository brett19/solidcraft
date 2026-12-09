//! Curvature combs on a body's edges and along a face's isoparametric curves, from the exact
//! geometry: each tooth stands at an even step of the curve's own parameter and carries the
//! curvature vector there, worked out from the record's derivatives (never from the display
//! mesh), so a comb does not depend on the tessellation and has as many teeth as asked for.
//!
//! An edge's tooth is its curve's curvature vector `κ N`, scx's (`scx_bodyq::edge_comb`). A face's tooth along an iso line is the surface's normal
//! curvature in the line's direction times the surface normal, `κₙ n` with
//! `κₙ = n · S_tt / |S_t|²` (the second fundamental form over the first, in that direction).

use scx_bodyq::{Running, Tooth};
use scx_num::budget::Budget;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::iso::IsoLine;
use crate::{KernelError, Result};

/// Fewest and most teeth along one curve.
pub const MIN_COMB_TEETH: usize = 2;
pub const MAX_COMB_TEETH: usize = 2000;

/// The work one comb or pick may do (scx's budget units).
const WORK: u64 = 1 << 28;

/// One tooth of a comb.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CombTooth {
    /// Where the tooth stands, on the curve.
    pub at: Vec3,
    /// The curvature vector there, 1/mm: towards the centre of curvature, its length the
    /// curvature (a face's: the normal curvature along the iso line, along the surface normal).
    pub curvature: Vec3,
}

fn check_density(density: usize) -> Result<()> {
    if (MIN_COMB_TEETH..=MAX_COMB_TEETH).contains(&density) {
        Ok(())
    } else {
        Err(KernelError::Invalid(format!("a comb has {MIN_COMB_TEETH}…{MAX_COMB_TEETH} teeth")))
    }
}

fn failed(e: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("curvature comb: {e}"))
}

fn tooth(t: &Tooth) -> CombTooth {
    CombTooth { at: Vec3::new(t.point.x, t.point.y, t.point.z), curvature: Vec3::new(t.curvature.x, t.curvature.y, t.curvature.z) }
}

/// The edge of `body` nearest `at` and its exact distance (`scx_bodyq::comb_edge_near`): the
/// distance to the edge's own curve over its interval, not to a tessellation. A periodic face's
/// own seam and a degenerate edge (a pole) are not edges a comb is drawn on. `None` when the
/// body has no such edge.
pub fn comb_edge_near(body: &Body, at: Vec3) -> Result<Option<(f64, usize)>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let near = scx_bodyq::comb_edge_near(held.brep(), crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop).map_err(failed)?;
    Ok(near.and_then(|(d, e)| held.ids().edge_index(e).map(|i| (d, i))))
}

/// The exact distance from `at` to edge `edge` of `body` (its index in the body's edge order):
/// to the edge's own curve over its interval, ends included (`scx_bodyq::edge_distance`). `None`
/// for an edge that is a periodic face's own seam or a pole, or that is not there.
pub fn edge_distance(body: &Body, edge: usize, at: Vec3) -> Result<Option<f64>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    let brep = held.brep();
    let Some(e) = brep.edge(id) else { return Ok(None) };
    let mut faces: Vec<_> = e.fins().map(|f| f.face).collect();
    let fins = faces.len();
    faces.dedup();
    if (fins >= 2 && faces.len() == 1) || matches!(e.shape(), scx_brep::EdgeShape::Collapsed) {
        return Ok(None);
    }
    let mut budget = Budget::new(WORK);
    let stop = crate::scx::call_stop();
    Ok(scx_bodyq::edge_distance(brep, id, crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop).ok().map(|d| d.mm()))
}

/// The point of edge `edge` of `body` (its index in the body's edge order) closest to `at`, exactly
/// (`scx_bodyq::edge_closest_point`, the foot on the edge's own curve over its interval, ends
/// included); `None` when the edge is not there, is collapsed, or cannot be measured.
pub fn edge_closest_point(body: &Body, edge: usize, at: Vec3) -> Result<Option<Vec3>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    let mut budget = Budget::new(WORK);
    let stop = crate::scx::call_stop();
    Ok(scx_bodyq::edge_closest_point(held.brep(), id, crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop)
        .ok()
        .map(|c| Vec3::new(c.point.x, c.point.y, c.point.z))
        .filter(|p| p.is_finite()))
}

/// The point of edge `edge` of `body` (its index in the body's edge order) at the middle of its
/// parameter interval, on the edge's own curve (`scx_bodyq::edge_middle`). `None` for an edge
/// that is not there or whose curve does not evaluate.
pub fn edge_middle(body: &Body, edge: usize) -> Result<Option<Vec3>> {
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    Ok(scx_bodyq::edge_middle(held.brep(), id).map(|p| Vec3::new(p.x, p.y, p.z)))
}

/// How far the middle of edge `edge` of `body` ([`edge_middle`]) lies from `other`: the exact
/// distance to `other`'s nearest face however far it lies (`scx_bodyq::closest_to_point` over
/// every face). `None` for an edge that is not there, or a mesh body on either side.
pub fn edge_middle_offset(body: &Body, edge: usize, other: &Body) -> Result<Option<f64>> {
    if body.is_mesh() || other.is_mesh() {
        return Ok(None);
    }
    let Some(p) = edge_middle(body, edge)? else { return Ok(None) };
    let brep = other.scx()?;
    let faces: Vec<_> = brep.faces().map(|f| f.id()).collect();
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let near = scx_bodyq::closest_to_point(brep, &faces, &[], crate::scx::point([p.x, p.y, p.z]), &mut budget, &stop)
        .map_err(|e| crate::body::bodyq_error("edge middle offset", e))?;
    Ok(near.map(|n| n.distance.mm()))
}

/// The comb of edge `edge` of `body` (its index in the body's edge order): `density` teeth at
/// even steps of the edge curve's parameter over the edge, ends included, each with the curve's
/// exact curvature vector (`scx_bodyq::edge_comb`).
pub fn edge_comb(body: &Body, edge: usize, density: usize) -> Result<Vec<CombTooth>> {
    body.require_brep("a curvature comb")?;
    check_density(density)?;
    let id = body.edge_id(edge).map_err(|_| KernelError::Invalid(format!("the body has no edge {edge}")))?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let teeth = scx_bodyq::edge_comb(body.scx()?, id, density, &mut budget, &stop).map_err(failed)?;
    Ok(teeth.iter().map(tooth).collect())
}

/// The comb along `line`, an isoparametric curve of face `face` of `body` ([`crate::iso_grid`]):
/// `density` teeth at even steps of the surface parameter that runs along it, ends included, each
/// the surface's normal curvature in the line's direction along its normal
/// (`scx_bodyq::iso_comb`).
pub fn iso_comb(body: &Body, face: usize, line: &IsoLine, density: usize) -> Result<Vec<CombTooth>> {
    body.require_brep("a curvature comb")?;
    check_density(density)?;
    let id = body.face_id(face).map_err(|_| KernelError::Invalid(format!("the body has no face {face}")))?;
    let running = if line.along_u { Running::U } else { Running::V };
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let teeth = scx_bodyq::iso_comb(body.scx()?, id, running, line.fixed, line.span, density, &mut budget, &stop).map_err(failed)?;
    Ok(teeth.iter().map(tooth).collect())
}
