//! Reads of an scx body for the Forms code: its faces, edges and vertices by body index, and
//! its curves and surfaces evaluated in SolidCraft's vectors.
use crate::{DocError, Result, kernel};
use scx_brep::{Brep, EdgeShape};
use scx_curve::Curve;
use scx_num::budget::{Budget, Stop};
use scx_num::domain::ParamDomain;
use scx_num::frame::Sense;
use scx_num::vector2d::Point2;
use scx_nurbs::Approach;
use scx_surface::Surface;
use solidcraft_kernel::scx::Ids;
use solidcraft_values::Vec3;

/// The work one parameter search may do (scx's budget units).
const WORK: u64 = 1 << 24;

pub(crate) use solidcraft_kernel::scx_values::{of_point3 as p3, of_vector3 as v3, point3 as xp};

/// The scx body and its ids in body order; refused for a mesh body.
pub(crate) fn indexed(body: &kernel::Body) -> Result<(&Brep, &Ids)> {
    let brep = body.scx()?;
    let ids = body.ids().ok_or_else(|| DocError::Invalid("the body has no B-rep ids".into()))?;
    Ok((brep, ids))
}

/// Edge `index` of the body.
pub(crate) fn edge<'a>(brep: &'a Brep, ids: &Ids, index: usize) -> Option<scx_brep::Edge<'a>> {
    brep.edge(*ids.edges.get(index)?)
}

/// The point of vertex `index`.
pub(crate) fn vertex_point(brep: &Brep, ids: &Ids, index: usize) -> Option<[f64; 3]> {
    let p = brep.vertex(*ids.vertices.get(index)?)?.point();
    Some([p.x, p.y, p.z])
}

/// An edge's start and end vertices, by body index.
pub(crate) fn edge_vertices(ids: &Ids, edge: scx_brep::Edge<'_>) -> Option<[u32; 2]> {
    let [a, b] = edge.ends();
    Some([u32::try_from(ids.vertex_index(a)?).ok()?, u32::try_from(ids.vertex_index(b)?).ok()?])
}

/// The face (by body index) of each use of an edge, in radial order.
pub(crate) fn edge_faces(ids: &Ids, edge: scx_brep::Edge<'_>) -> Vec<usize> {
    edge.fins().filter_map(|fin| ids.face_index(fin.face)).collect()
}

/// An edge's curve and its interval `[min, max]`; `None` for a collapsed edge.
pub(crate) fn edge_curve<'a>(edge: scx_brep::Edge<'a>) -> Option<(&'a Curve, [f64; 2])> {
    match &edge.geometry().shape {
        EdgeShape::Curve { curve, interval } => Some((curve, [interval.min(), interval.max()])),
        EdgeShape::Collapsed => None,
    }
}

/// Whether the body has exactly one shell of faces and no wire edge or lone vertex: an open
/// sheet's one shell.
pub(crate) fn one_sheet_shell(brep: &Brep) -> bool {
    let bare = brep.shells().all(|s| s.record().wires.is_empty() && s.record().lone_vertices.is_empty());
    bare && brep.shells().filter(|s| s.faces().next().is_some()).count() == 1
}

/// The one shell bounding material (a closed solid's), with no wire edge or lone vertex
/// anywhere; `None` otherwise.
pub(crate) fn one_solid_shell(brep: &Brep) -> Option<scx_brep::Shell<'_>> {
    if !brep.shells().all(|s| s.record().wires.is_empty() && s.record().lone_vertices.is_empty()) {
        return None;
    }
    let mut solid = brep.shells().filter(|s| s.region().is_solid());
    let shell = solid.next()?;
    solid.next().is_none().then_some(shell)
}

/// Whether two bodies hold the same topology and geometry, entity by entity.
pub(crate) fn same_brep(a: &Brep, b: &Brep) -> bool {
    a.regions().len() == b.regions().len()
        && a.shells().len() == b.shells().len()
        && a.faces().len() == b.faces().len()
        && a.edges().len() == b.edges().len()
        && a.vertices().len() == b.vertices().len()
        && a.regions().zip(b.regions()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
        && a.shells().zip(b.shells()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
        && a.faces().zip(b.faces()).all(|(x, y)| x.id() == y.id() && x.surface() == y.surface() && x.record().sides == y.record().sides && x.record().loops == y.record().loops)
        && a.edges().zip(b.edges()).all(|(x, y)| x.id() == y.id() && x.geometry() == y.geometry() && x.adjacency() == y.adjacency())
        && a.vertices().zip(b.vertices()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
}

/// Whether two bodies' B-reps are the same ([`same_brep`]); a mesh body matches nothing.
pub(crate) fn same_body(a: &kernel::Body, b: &kernel::Body) -> bool {
    matches!((a.scx(), b.scx()), (Ok(a), Ok(b)) if same_brep(a, b))
}

/// Whether a use runs along its edge's direction.
pub(crate) fn forward(sense: Sense) -> bool {
    matches!(sense, Sense::Forward)
}

/// The kind of a curve, in the words a saved support certificate names it.
pub(crate) fn curve_kind(curve: &Curve) -> &'static str {
    match curve {
        Curve::Line(_) => "line",
        Curve::Circle(_) => "circle",
        Curve::Ellipse(_) => "ellipse",
        Curve::Parabola(_) => "parabola",
        Curve::Hyperbola(_) => "hyperbola",
        Curve::Nurbs(n) if n.is_rational() => "rational_spline",
        Curve::Nurbs(_) => "spline",
        _ => "curve",
    }
}

/// `C(t)`, when finite.
pub(crate) fn curve_point(curve: &Curve, t: f64) -> Option<Vec3> {
    let p = p3(curve.point(t));
    (t.is_finite() && p.is_finite()).then_some(p)
}

/// `C(t)` and `C'(t)`, when finite.
pub(crate) fn curve_derivs(curve: &Curve, t: f64) -> Option<(Vec3, Vec3)> {
    if !t.is_finite() {
        return None;
    }
    let j = curve.jet::<1>(t, Approach::Above);
    let (p, d) = (p3(j.point), v3(*j.d.first()?));
    (p.is_finite() && d.is_finite()).then_some((p, d))
}

/// `S(u, v)`.
pub(crate) fn surface_point(surface: &Surface, u: f64, v: f64) -> Vec3 {
    p3(surface.point(Point2::new(u, v)))
}

/// The point and second-order jet of a surface at `(u, v)`, when finite.
pub(crate) fn surface_jet(surface: &Surface, u: f64, v: f64) -> Option<solidcraft_geom::surface_jet::SurfaceJet> {
    if !u.is_finite() || !v.is_finite() {
        return None;
    }
    solidcraft_geom::surface_jet::SurfaceJet::from_scx_vectors(&surface.jet::<2>(Point2::new(u, v), [Approach::Above; 2]))
}

/// `S(u, v)`, `S_u` and `S_v`, when finite.
pub(crate) fn surface_derivs(surface: &Surface, u: f64, v: f64) -> Option<(Vec3, Vec3, Vec3)> {
    if !u.is_finite() || !v.is_finite() {
        return None;
    }
    let j = surface.jet::<1>(Point2::new(u, v), [Approach::Above; 2]);
    let (p, du, dv) = (v3(j.get(0, 0)?), v3(j.get(1, 0)?), v3(j.get(0, 1)?));
    (p.is_finite() && du.is_finite() && dv.is_finite()).then_some((p, du, dv))
}

/// A surface's parameter box (`None`: unbounded along that direction) and its periods.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Domain {
    pub range: [Option<(f64, f64)>; 2],
    pub period: [Option<f64>; 2],
}

/// The parameter box and periods of `surface`.
pub(crate) fn domain(surface: &Surface) -> Domain {
    let d = surface.domain();
    let one = |p: &ParamDomain| match p {
        ParamDomain::Bounded(e) => (Some((e.min(), e.max())), None),
        ParamDomain::Periodic { period, base, .. } => (Some((*base, *base + *period)), Some(*period)),
        _ => (None, None),
    };
    let (u, v) = (one(&d.u), one(&d.v));
    Domain { range: [u.0, v.0], period: [u.1, v.1] }
}

/// The parameters of `p` on `surface` when its nearest point (searched from `hint` when given)
/// lies within `accept`, each period turned to lie nearest `hint`.
pub(crate) fn project(surface: &Surface, p: Vec3, hint: Option<[f64; 2]>, accept: f64) -> Option<[f64; 2]> {
    let mut budget = Budget::new(WORK);
    let stop = Stop::new();
    let near = hint.map(|[u, v]| Point2::new(u, v));
    let uv = surface.chart_parameters(xp(p), near, accept, &mut budget, &stop).ok()??;
    (uv.x.is_finite() && uv.y.is_finite()).then_some([uv.x, uv.y])
}

/// One use of an edge in a face's loop: the edge (by body index) and its pcurve over the edge's interval (`None` for a collapsed edge's point).
#[derive(Clone, Copy, Debug)]
pub(crate) struct RecUse<'a> {
    pub edge: u32,
    pub pcurve: Option<&'a scx_curve::Curve2>,
}

/// Where a loop uses an edge: face, loop and position, by index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RecEdgeUse {
    pub face: u32,
    pub r#loop: u32,
    pub position: u32,
}

/// An edge in body indices: its vertices, its interval and curve (none when collapsed), and its
/// uses face by face.
#[derive(Clone, Debug)]
pub(crate) struct RecEdge<'a> {
    pub vertices: [u32; 2],
    pub interval: [f64; 2],
    pub curve: Option<&'a Curve>,
    pub uses: Vec<RecEdgeUse>,
}

/// A face in body indices: its surface and its loops, outer first.
#[derive(Clone, Debug)]
pub(crate) struct RecFace<'a> {
    pub surface: &'a Surface,
    pub loops: Vec<Vec<RecUse<'a>>>,
}

/// An scx body read in body indices: vertices, edges and faces in the body's order.
#[derive(Clone, Debug)]
pub(crate) struct Rec<'a> {
    pub vertices: Vec<[f64; 3]>,
    pub edges: Vec<RecEdge<'a>>,
    pub faces: Vec<RecFace<'a>>,
}

impl RecEdge<'_> {
    /// The vertex at parameter `t` when it is an end of the interval.
    pub(crate) fn vertex_at(&self, t: f64) -> Option<u32> {
        if t == self.interval[0] {
            Some(self.vertices[0])
        } else if t == self.interval[1] {
            Some(self.vertices[1])
        } else {
            None
        }
    }
}

/// `body` read in body indices; refused for a mesh body.
pub(crate) fn rec(body: &kernel::Body) -> Result<Rec<'_>> {
    let (brep, ids) = indexed(body)?;
    let missing = || DocError::Invalid("an scx body names an entity it does not have".into());
    let at = |i: Option<usize>| i.and_then(|i| u32::try_from(i).ok()).ok_or_else(missing);
    let vertices = brep.vertices().map(|v| v.point()).map(|p| [p.x, p.y, p.z]).collect();
    let mut edges = brep
        .edges()
        .map(|e| {
            let (curve, interval) = match edge_curve(e) {
                Some((c, i)) => (Some(c), i),
                None => (None, [0.0, 0.0]),
            };
            Ok(RecEdge { vertices: edge_vertices(ids, e).ok_or_else(missing)?, interval, curve, uses: Vec::new() })
        })
        .collect::<Result<Vec<_>>>()?;
    let mut faces = Vec::with_capacity(brep.faces().len());
    for (fi, face) in brep.faces().enumerate() {
        let mut loops = Vec::with_capacity(face.loops().len());
        for (li, lp) in face.loops().enumerate() {
            let mut run = Vec::with_capacity(lp.len());
            for (position, u) in lp.uses().enumerate() {
                let index = ids.edge_index(u.record().edge).ok_or_else(missing)?;
                let pcurve = match u.geom() {
                    scx_brep::UseGeom::Pcurve { curve, .. } => Some(curve),
                    _ => None,
                };
                run.push(RecUse { edge: at(Some(index))?, pcurve });
                let edge = edges.get_mut(index).ok_or_else(missing)?;
                edge.uses.push(RecEdgeUse { face: at(Some(fi))?, r#loop: at(Some(li))?, position: at(Some(position))? });
            }
            loops.push(run);
        }
        faces.push(RecFace { surface: face.surface(), loops });
    }
    Ok(Rec { vertices, edges, faces })
}

/// The Forms curve services (`scx_forms::curves`) on SolidCraft's vectors.
pub(crate) mod fc {
    use super::{p3, v3};
    use solidcraft_kernel::form_curves as c;
    use solidcraft_values::Vec3;

    use solidcraft_kernel::scx_values::{point3 as xp, vector3 as x};

    pub(crate) fn component_along(vector: Vec3, direction: Vec3) -> f64 {
        c::component_along(x(vector), x(direction))
    }
    pub(crate) fn segment_direction(vector: Vec3) -> Option<Vec3> {
        c::segment_direction(x(vector)).map(v3)
    }
    pub(crate) fn transport_detail(origin: Vec3, delta: Vec3, before: [Vec3; 3], after: [Vec3; 3]) -> Vec3 {
        p3(c::transport_detail(xp(origin), x(delta), before.map(x), after.map(x)))
    }
    pub(crate) fn winding_normal(origin: Vec3, normal: Vec3, stations: impl Iterator<Item = Vec3>) -> Vec3 {
        v3(c::winding_normal(xp(origin), x(normal), stations.map(xp)))
    }
    pub(crate) fn segment_proximity(point: Vec3, start: Vec3, end: Vec3) -> Option<(f64, f64)> {
        c::segment_proximity(xp(point), xp(start), xp(end))
    }
    pub(crate) fn selection_unit(vector: Vec3) -> Option<Vec3> {
        c::selection_unit(x(vector)).map(v3)
    }
    pub(crate) fn selection_normal(du: Vec3, dv: Vec3) -> Option<Vec3> {
        c::selection_normal(x(du), x(dv)).map(v3)
    }
    pub(crate) fn selection_axes(tangent: Vec3, normal: Vec3) -> Option<[Vec3; 3]> {
        c::selection_axes(x(tangent), x(normal)).map(|a| a.map(v3))
    }
    pub(crate) fn selection_frame(du: Vec3, dv: Vec3, direction: [f64; 2]) -> Option<[Vec3; 3]> {
        c::selection_frame(x(du), x(dv), direction).map(|a| a.map(v3))
    }
    pub(crate) fn continued_control(point: Vec3, ordinary: Vec3, continued: Vec3) -> Vec3 {
        p3(c::continued_control(xp(point), xp(ordinary), xp(continued)))
    }
    pub(crate) fn continued_control_within_roundoff(actual: Vec3, expected: Vec3, levels: usize) -> bool {
        c::continued_control_within_roundoff(xp(actual), xp(expected), levels)
    }
    pub(crate) fn stations_agree(a: Vec3, b: Vec3, tolerance: f64) -> bool {
        c::stations_agree(xp(a), xp(b), tolerance)
    }
    /// A fitted tensor's station at `uv`, placed by `placement`; `None` outside its domain.
    pub(crate) fn fitted_station(surface: &solidcraft_geom::bspline::NurbsSurface, uv: [f64; 2], placement: &[[f64; 4]; 4]) -> Option<Vec3> {
        let placement = scx_num::math::Affine::try_from(*placement).ok()?;
        c::fitted_station(&surface.to_scx()?, uv, &placement).map(p3)
    }
    pub(crate) fn reversed_rim_phase(first: &[[Vec3; 2]], second: &[[Vec3; 2]], tolerance: f64) -> c::RimPhase {
        let ends = |rim: &[[Vec3; 2]]| rim.iter().map(|e| e.map(xp)).collect::<Vec<_>>();
        c::reversed_rim_phase(&ends(first), &ends(second), tolerance)
    }
    /// A frame along `tangent` with its normal across `tangent` and `across`.
    pub(crate) fn guide_frame(tangent: Vec3, across: Vec3) -> Option<[Vec3; 3]> {
        let x = c::segment_direction(x(tangent))?;
        let z = c::segment_direction(x.cross(super::fc_x(across)))?;
        Some([x, z.cross(x), z].map(v3))
    }
}

fn fc_x(v: Vec3) -> scx_num::vector3d::Vec3 {
    scx_num::vector3d::Vec3::new(v.x, v.y, v.z)
}
