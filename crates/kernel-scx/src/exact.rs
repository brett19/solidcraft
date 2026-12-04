//! An scx body as an exact body ([`ExactBody`]): the in-memory crossing the router assembles into
//! SolidCraft's record (`docs/design/kernel-layer.md` §3). Faces, loops and orientation follow
//! scx's own STEP writer (`scx_step::write::topology`), which states the same rules:
//!
//! - each face's surface is written as the set of points (an analytic surface on its scx frame),
//!   whose natural normal points away from the axis; a [`Sense::Reversed`] scx surface's natural
//!   normal points the other way, so its loops are turned to be about the record's normal;
//! - a face's `forward` says whether its normal out of the material is that natural normal;
//! - edges run from their first vertex to their second along the curve's own parameter;
//! - collapsed edges (poles) have no record edge: a loop of nothing else is a vertex bound.
//!
//! What has no record form here yet is refused with its scx kind named, for the gap list.

use std::collections::BTreeMap;

use scx_brep::{Brep, EdgeId, EdgeShape, Face, FaceId, FaceSide, UseGeom, VertexId};
use scx_curve::Curve as XCurve;
use scx_num::frame::{Frame, Sense};
use scx_nurbs_surface::ParamAxis;
use scx_surface::Surface as XSurface;
use solidcraft_kernel_api::record::brep::{Curve, Frame as RFrame, Surface};
use solidcraft_kernel_api::{BackendError, ExactBody, ExactBound, ExactEdge, ExactFace, ExactKind, ExactUse};

/// An exact body with the scx id of each of its faces and edges, by exact index.
pub(crate) struct Exact {
    pub body: ExactBody,
    pub faces: Vec<FaceId>,
    pub edges: Vec<EdgeId>,
}

fn unsupported(what: impl std::fmt::Display) -> BackendError {
    BackendError::Unsupported(format!("scx to record: {what}"))
}

fn arr(v: scx_num::vector3d::Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn pt(p: scx_num::vector3d::Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The record frame of an scx frame whose z is turned by `sign`: x kept, y = z × x.
fn frame(f: &Frame, sign: f64) -> RFrame {
    let z = *f.z() * sign;
    let x = *f.x();
    let y = z.cross(x);
    RFrame { origin: pt(f.origin()), x_axis: arr(x), y_axis: arr(y) }
}

/// The record curve of an edge's curve, on the same parameter.
fn curve(c: &XCurve) -> Result<Curve, BackendError> {
    Ok(match c {
        XCurve::Line(l) => {
            let o = l.origin();
            let d = l.direction();
            // The record's line runs over [0, 1] from start to end; the parameter is the scx
            // line's own where its direction is that step.
            Curve::Line { start: pt(o), end: [o.x + d.x, o.y + d.y, o.z + d.z] }
        }
        XCurve::Circle(k) => Curve::Circle { frame: frame(k.frame(), k.sense().sign()), radius: k.radius().mm() },
        XCurve::Ellipse(k) => Curve::Ellipse { frame: frame(k.frame(), k.sense().sign()), radii: [k.semi_x().mm(), k.semi_y().mm()] },
        XCurve::Nurbs(n) => {
            let knots = n.knots().to_vec();
            match n.weights() {
                None => Curve::Spline { knots, points: n.points().to_vec() },
                Some(w) => Curve::RationalSpline {
                    knots,
                    homogeneous: n.points().iter().zip(w).map(|(p, &w)| [p[0] * w, p[1] * w, p[2] * w, w]).collect(),
                },
            }
        }
        XCurve::Parabola(_) => return Err(unsupported("a parabola edge (the record has no parabola)")),
        XCurve::Hyperbola(_) => return Err(unsupported("a hyperbola edge (the record has no hyperbola)")),
        #[allow(unreachable_patterns)]
        _ => return Err(unsupported("an edge curve of a kind this adapter does not know")),
    })
}

/// The record surface of a face's surface (the set of points), and whether its natural normal is
/// scx's natural normal.
fn surface(s: &XSurface) -> Result<(Surface, bool), BackendError> {
    let forward = |sense: Sense| sense == Sense::Forward;
    Ok(match s {
        XSurface::Plane(p) => {
            let f = frame(p.frame(), 1.0);
            (Surface::Plane { origin: f.origin, u_axis: f.x_axis, v_axis: f.y_axis }, true)
        }
        XSurface::Cylinder(c) => (Surface::Cylinder { frame: frame(c.frame(), 1.0), radius: c.radius().mm() }, forward(c.sense())),
        XSurface::Sphere(c) => (Surface::Sphere { frame: frame(c.frame(), 1.0), radius: c.radius().mm() }, forward(c.sense())),
        XSurface::Torus(c) => (
            Surface::Torus { frame: frame(c.frame(), 1.0), major_radius: c.major().mm(), minor_radius: c.minor().mm(), tube_start: 0.0 },
            forward(c.sense()),
        ),
        XSurface::Cone(c) => {
            // The radius at height h along the frame's z is r + k s h (s the sense): the record's
            // cone takes the signed half angle.
            let slope = c.half_angle() * c.sense().sign();
            (Surface::Cone { frame: frame(c.frame(), 1.0), radius_at_origin: c.radius().mm(), half_angle: slope }, forward(c.sense()))
        }
        XSurface::Nurbs(n) => {
            let u_knots = n.knots(ParamAxis::U).to_vec();
            let v_knots = n.knots(ParamAxis::V).to_vec();
            let rows: Vec<Vec<[f64; 3]>> = n.points().rows().map(<[_]>::to_vec).collect();
            let s = match n.weights() {
                None => Surface::Spline { u_knots, v_knots, points: rows },
                Some(w) => Surface::RationalSpline {
                    u_knots,
                    v_knots,
                    homogeneous: rows
                        .iter()
                        .zip(w.rows())
                        .map(|(ps, ws)| ps.iter().zip(ws).map(|(p, &w)| [p[0] * w, p[1] * w, p[2] * w, w]).collect())
                        .collect(),
                },
            };
            (s, true)
        }
        XSurface::Procedural(_) => return Err(unsupported("a procedural surface (blend, offset or sweep by definition)")),
        #[allow(unreachable_patterns)]
        _ => return Err(unsupported("a surface of a kind this adapter does not know")),
    })
}

/// A face with the same shell on both sides: a sheet.
fn sheet(f: Face<'_>) -> bool {
    f.record().sides[0] == f.record().sides[1]
}

struct Builder<'b> {
    b: &'b Brep,
    out: ExactBody,
    vertices: BTreeMap<VertexId, u32>,
    edges: BTreeMap<EdgeId, u32>,
    faces: BTreeMap<FaceId, u32>,
    face_ids: Vec<FaceId>,
    edge_ids: Vec<EdgeId>,
    /// Write a procedural surface as its NURBS net where scx's STEP writer would ([`net`]).
    nets: bool,
}

/// A procedural face's surface as scx's own STEP writer writes it (`scx_step::write::topology`,
/// `face`): its NURBS net at the same `uv`, where the face's `uv` box lies in the net's domain and
/// the net's gap from the definition there is within the body's resolution. `None` otherwise.
fn net(face: Face<'_>, resolution: f64) -> Option<XSurface> {
    let XSurface::Procedural(p) = face.surface() else { return None };
    let uv = face.uv_box()?;
    let domain = p.net().domain();
    let (lo, hi, dl, dh) = (uv.min(), uv.max(), domain.min(), domain.max());
    let slack = |a: f64, b: f64| 1e-9 * (b - a).abs().max(1.0);
    let (su, sv) = (slack(dl.x, dh.x), slack(dl.y, dh.y));
    if lo.x < dl.x - su || lo.y < dl.y - sv || hi.x > dh.x + su || hi.y > dh.y + sv {
        return None;
    }
    let uv = scx_num::extent2d::Extent2d::from_corners(
        scx_num::vector2d::Point2::new(lo.x.max(dl.x), lo.y.max(dl.y)),
        scx_num::vector2d::Point2::new(hi.x.min(dh.x), hi.y.min(dh.y)),
    )?;
    match p.net_over(&uv) {
        Some((n, gap)) if gap <= resolution => Some(XSurface::Nurbs(std::sync::Arc::new(n.clone()))),
        _ => None,
    }
}

impl Builder<'_> {
    fn vertex(&mut self, v: VertexId) -> Result<u32, BackendError> {
        if let Some(&i) = self.vertices.get(&v) {
            return Ok(i);
        }
        let p = self.b.vertex(v).ok_or_else(|| unsupported("a vertex the body does not have"))?.point();
        let i = u32::try_from(self.out.vertices.len()).map_err(|_| unsupported("too many vertices"))?;
        self.out.vertices.push(pt(p));
        self.vertices.insert(v, i);
        Ok(i)
    }

    fn edge(&mut self, e: scx_brep::Edge<'_>) -> Result<u32, BackendError> {
        if let Some(&i) = self.edges.get(&e.id()) {
            return Ok(i);
        }
        let EdgeShape::Curve { curve: c, .. } = e.geometry().shape.clone() else {
            return Err(unsupported("an edge with no curve"));
        };
        let [a, z] = e.ends();
        let vertices = [self.vertex(a)?, self.vertex(z)?];
        let i = u32::try_from(self.out.edges.len()).map_err(|_| unsupported("too many edges"))?;
        self.out.edges.push(ExactEdge { id: u64::from(e.id().raw()), curve: curve(&c)?, interval: None, vertices });
        self.edges.insert(e.id(), i);
        self.edge_ids.push(e.id());
        Ok(i)
    }

    /// The face, once; its index. `natural_out`: scx's natural normal points out of the material.
    fn face(&mut self, face: Face<'_>, natural_out: bool) -> Result<u32, BackendError> {
        if let Some(&i) = self.faces.get(&face.id()) {
            return Ok(i);
        }
        let written = if self.nets { net(face, self.b.resolution().zone().mm()) } else { None };
        let (surface, agrees) = surface(written.as_ref().unwrap_or(face.surface()))?;
        let outer_first = face.record().is_bounded_region() != Some(false);
        let mut bounds = Vec::with_capacity(face.loops().len());
        let mut outer = None;
        for lp in face.loops() {
            let mut uses: Vec<_> = lp.uses().collect();
            // Bounds are about the record surface's natural normal.
            if !agrees {
                uses.reverse();
            }
            let mut chain = Vec::with_capacity(uses.len());
            let mut lone = None;
            for u in uses {
                let edge = u.edge();
                if matches!(u.geom(), UseGeom::Point(_)) || matches!(edge.geometry().shape, EdgeShape::Collapsed) {
                    lone = lone.or_else(|| Some(edge.ends()[0]));
                    continue;
                }
                let e = self.edge(edge)?;
                chain.push(ExactUse { edge: e, forward: (u.sense() == Sense::Forward) == agrees, pcurve: None });
            }
            let bound = match (chain.is_empty(), lone) {
                (false, _) => ExactBound::Edges { uses: chain },
                (true, Some(v)) => ExactBound::Vertex { vertex: self.vertex(v)? },
                (true, None) => continue,
            };
            if outer_first && lp.index() == 0 {
                outer = Some(bounds.len());
            }
            bounds.push(bound);
        }
        let i = u32::try_from(self.out.faces.len()).map_err(|_| unsupported("too many faces"))?;
        self.out.faces.push(ExactFace { id: u64::from(face.id().raw()), surface, forward: natural_out == agrees, bounds, outer });
        self.faces.insert(face.id(), i);
        self.face_ids.push(face.id());
        Ok(i)
    }

    /// A solid region's shell, faces out of the material.
    fn shell(&mut self, shell: scx_brep::Shell<'_>) -> Result<Vec<u32>, BackendError> {
        let mut faces = Vec::new();
        for (face, side) in shell.faces().filter(|(f, _)| !sheet(*f)) {
            faces.push(self.face(face, side == FaceSide::Back)?);
        }
        Ok(faces)
    }
}

/// `b` as an exact body, with the scx id of each face and edge.
pub(crate) fn exact(b: &Brep) -> Result<Exact, BackendError> {
    exact_with(b, false)
}

/// [`exact`], each procedural face written as its NURBS net where scx's STEP writer would
/// ([`net`]): a screw sweep's walls.
pub(crate) fn exact_with_nets(b: &Brep) -> Result<Exact, BackendError> {
    exact_with(b, true)
}

fn exact_with(b: &Brep, nets: bool) -> Result<Exact, BackendError> {
    let mut budget = scx_num::budget::Budget::new(1 << 24);
    let stop = scx_num::budget::Stop::new();
    let layout = scx_step::write::layout(b, &mut budget, &stop).map_err(|e| unsupported(format!("layout: {e:?}")))?;
    let tolerance = b.resolution().zone().mm();
    let mut builder = Builder {
        b,
        out: ExactBody { tolerance, vertices: Vec::new(), edges: Vec::new(), faces: Vec::new(), shells: Vec::new(), kind: ExactKind::Solid },
        vertices: BTreeMap::new(),
        edges: BTreeMap::new(),
        faces: BTreeMap::new(),
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        nets,
    };
    let solids = layout.solids.len();
    let mut voids = 0;
    for (outer, inner) in layout.solids {
        let shell = builder.shell(outer)?;
        builder.out.shells.push(shell);
        voids += inner.len();
        for v in inner {
            let shell = builder.shell(v)?;
            builder.out.shells.push(shell);
        }
    }
    if !layout.sheets.is_empty() {
        return Err(unsupported("a body with sheet faces (the adapter writes solids only so far)"));
    }
    builder.out.kind = match (solids, voids) {
        (1, 0) => ExactKind::Solid,
        (1, _) => ExactKind::Voids,
        (_, 0) => ExactKind::Shells,
        _ => return Err(unsupported("several solids with voids (an exact body has no form for it)")),
    };
    if solids == 0 {
        return Err(unsupported("a body with no solid"));
    }
    Ok(Exact { body: builder.out, faces: builder.face_ids, edges: builder.edge_ids })
}
