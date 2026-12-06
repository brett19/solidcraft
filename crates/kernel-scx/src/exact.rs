//! An scx body as an exact body ([`ExactBody`]): the in-memory crossing the router assembles into
//! SolidCraft's record (`docs/design/kernel-layer.md` §3). Faces, loops and orientation follow
//! scx's own STEP writer (`scx_step::write::topology`), which states the same rules:
//!
//! - each face's surface is written as the set of points (an analytic surface on its scx frame),
//!   whose natural normal points away from the axis; a [`Sense::Reversed`] scx surface's natural
//!   normal points the other way, so its loops are turned to be about the record's normal;
//! - a face's `forward` says whether its normal out of the material is that natural normal;
//! - edges run from their first vertex to their second along the curve's own parameter;
//! - collapsed edges (poles) have no record edge: a loop of nothing else is a vertex bound;
//! - a sheet face (the same shell on both sides) is written once, in an open shell of its own,
//!   on its natural side, as the STEP writer writes a `SHELL_BASED_SURFACE_MODEL`;
//! - a procedural surface (an offset, a blend or a sweep by its definition) is written as its
//!   NURBS net, where the net lies within the body's resolution of it over the face, as the STEP
//!   writer writes it; its (u, v) are the net's, so its pcurves stay;
//! - a parabola or hyperbola edge, which the record has no kind for, is written as the exact
//!   rational spline of its interval (a parabola's keeps its parameter).
//!
//! Each edge is given its interval where its record curve is on scx's own parameter (a line, a
//! spline), and each use its scx pcurve where the record face is on scx's own (u, v) (a plane on
//! the same frame, a NURBS surface or net) and the record keeps a given pcurve (an edge not on a
//! conic): the assembler then fits none.
//!
//! What has no record form here yet is refused with its scx kind named, for the gap list.

use crate::gaps::{Gap, unported};
use std::collections::BTreeMap;

use scx_brep::{Brep, EdgeId, EdgeShape, Face, FaceId, FaceSide, UseGeom, VertexId};
use scx_curve::{Curve as XCurve, Curve2 as XCurve2};
use scx_num::extent1d::Extent1d;
use scx_num::extent2d::Extent2d;
use scx_num::frame::{Frame, Sense};
use scx_num::vector2d::Point2;
use scx_nurbs_surface::ParamAxis;
use scx_surface::Surface as XSurface;
use solidcraft_kernel_api::record::brep::{Curve, Curve2, Frame as RFrame, Surface};
use solidcraft_kernel_api::{BackendError, ExactBody, ExactBound, ExactEdge, ExactFace, ExactKind, ExactUse};

/// An exact body with the scx id of each of its faces and edges, by exact index.
pub(crate) struct Exact {
    pub body: ExactBody,
    pub faces: Vec<FaceId>,
    pub edges: Vec<EdgeId>,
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

/// The longest hyperbola piece one rational quadratic span is given, in its parameter: its
/// middle weight is `cosh` of half of it.
const HYPERBOLA_SPAN: f64 = 2.0;
/// The longest open conic edge written, in its parameter (the STEP reader's limit).
const OPEN_CONIC_LONGEST: f64 = 64.0;

/// An edge's curve as the record holds it: the record curve, its interval on it where it is known
/// (`None`: where the vertices lie), and whether the record curve's parameter is scx's (so scx's
/// pcurves are on the record edge's parameter).
pub(crate) struct EdgeCurve {
    pub(crate) curve: Curve,
    pub(crate) interval: Option<[f64; 2]>,
    same_parameter: bool,
}

fn ends_of(iv: Extent1d) -> [f64; 2] {
    [iv.min(), iv.max()]
}

/// The exact spline of an open conic over `[t0, t1]`: a quadratic Bézier for a parabola (its
/// parameter kept), rational quadratic spans for a hyperbola (its parameter at the knots only).
fn open_conic(c: &XCurve, [t0, t1]: [f64; 2], hyperbola: bool) -> Result<Curve, BackendError> {
    if !(t1 > t0) || t1 - t0 > OPEN_CONIC_LONGEST {
        return Err(unported(Gap::Exporter, format!("an open conic edge over [{t0}, {t1}]")));
    }
    let p = |t: f64| pt(c.point(t));
    let finite = |q: &[f64; 4]| q.iter().all(|x| x.is_finite());
    if !hyperbola {
        // A quadratic polynomial curve: its middle control point is 2 P(m) − (P0 + P2) / 2.
        let (a, m, b) = (p(t0), p(0.5 * (t0 + t1)), p(t1));
        let mid = [0, 1, 2].map(|k| 2.0 * m[k] - 0.5 * (a[k] + b[k]));
        let points = vec![a, mid, b];
        if points.iter().flatten().any(|x| !x.is_finite()) {
            return Err(unported(Gap::Exporter, "a parabola edge that does not evaluate"));
        }
        return Ok(Curve::Spline { knots: vec![t0, t0, t0, t1, t1, t1], points });
    }
    // Rational quadratic spans: the span [s0, s1] has ends C(s0), C(s1) at weight 1 and its middle
    // point at weight w = cosh h (h half the span), placed so the span passes C at its middle:
    // (C(s0) + 2 w P + C(s1)) / (2 + 2 w) = C((s0 + s1) / 2).
    let spans = ((t1 - t0) / HYPERBOLA_SPAN).ceil().max(1.0);
    let n = spans as usize;
    let step = (t1 - t0) / spans;
    let mut knots = vec![t0; 3];
    let mut homogeneous: Vec<[f64; 4]> = Vec::with_capacity(2 * n + 1);
    let a = p(t0);
    homogeneous.push([a[0], a[1], a[2], 1.0]);
    for k in 0..n {
        let s0 = t0 + step * k as f64;
        let s1 = if k + 1 == n { t1 } else { s0 + step };
        let w = (0.5 * (s1 - s0)).cosh();
        let (c0, m, c1) = (p(s0), p(0.5 * (s0 + s1)), p(s1));
        let mid = [0, 1, 2].map(|i| (m[i] * (2.0 + 2.0 * w) - c0[i] - c1[i]) / (2.0 * w));
        homogeneous.push([mid[0] * w, mid[1] * w, mid[2] * w, w]);
        homogeneous.push([c1[0], c1[1], c1[2], 1.0]);
        if k + 1 < n {
            knots.extend([s1, s1]);
        }
    }
    knots.extend([t1; 3]);
    if !homogeneous.iter().all(finite) {
        return Err(unported(Gap::Exporter, "a hyperbola edge that does not evaluate"));
    }
    Ok(Curve::RationalSpline { knots, homogeneous })
}

/// The record curve of an edge's curve over its interval `iv`.
pub(crate) fn curve(c: &XCurve, iv: Extent1d) -> Result<EdgeCurve, BackendError> {
    let ends = ends_of(iv);
    let on = |curve: Curve| EdgeCurve { curve, interval: Some(ends), same_parameter: true };
    Ok(match c {
        XCurve::Line(l) => {
            let o = l.origin();
            let d = l.direction();
            // The record's line runs over [0, 1] from start to end; the parameter is the scx
            // line's own where its direction is that step.
            on(Curve::Line { start: pt(o), end: [o.x + d.x, o.y + d.y, o.z + d.z] })
        }
        // A conic's record edge is put on its NURBS form by the assembler, its interval and
        // pcurves on that form's parameter: the vertices say where it runs.
        XCurve::Circle(k) => EdgeCurve {
            curve: Curve::Circle { frame: frame(k.frame(), k.sense().sign()), radius: k.radius().mm() },
            interval: None,
            same_parameter: false,
        },
        XCurve::Ellipse(k) => EdgeCurve {
            curve: Curve::Ellipse { frame: frame(k.frame(), k.sense().sign()), radii: [k.semi_x().mm(), k.semi_y().mm()] },
            interval: None,
            same_parameter: false,
        },
        XCurve::Nurbs(n) => {
            let knots = n.knots().to_vec();
            on(match n.weights() {
                None => Curve::Spline { knots, points: n.points().to_vec() },
                Some(w) => {
                    Curve::RationalSpline { knots, homogeneous: n.points().iter().zip(w).map(|(p, &w)| [p[0] * w, p[1] * w, p[2] * w, w]).collect() }
                }
            })
        }
        XCurve::Parabola(_) => on(open_conic(c, ends, false)?),
        // Its spline's parameter is the hyperbola's at the knots only: no scx pcurve fits it.
        XCurve::Hyperbola(_) => EdgeCurve { curve: open_conic(c, ends, true)?, interval: Some(ends), same_parameter: false },
        #[allow(unreachable_patterns)]
        _ => return Err(unported(Gap::Exporter, "an edge curve of a kind this adapter does not know")),
    })
}

/// A record pcurve of an scx pcurve over `iv`, on the same parameter, where it has one exactly:
/// a line (degree 1), a parabola (a quadratic) or a NURBS curve (over `iv`); `None` otherwise.
fn pcurve(c: &XCurve2, iv: Extent1d) -> Option<Curve2> {
    let [t0, t1] = ends_of(iv);
    if !(t1 > t0) {
        return None;
    }
    let p = |t: f64| {
        let q = c.point(t);
        [q.x, q.y]
    };
    let made = match c {
        XCurve2::Line(_) => Curve2::Spline { knots: vec![t0, t0, t1, t1], points: vec![p(t0), p(t1)] },
        XCurve2::Parabola(_) => {
            let (a, m, b) = (p(t0), p(0.5 * (t0 + t1)), p(t1));
            let mid = [2.0 * m[0] - 0.5 * (a[0] + b[0]), 2.0 * m[1] - 0.5 * (a[1] + b[1])];
            Curve2::Spline { knots: vec![t0, t0, t0, t1, t1, t1], points: vec![a, mid, b] }
        }
        XCurve2::Nurbs(_) => {
            let XCurve2::Nurbs(n) = c.restrict(iv).ok()? else { return None };
            let knots = n.knots().to_vec();
            match n.weights() {
                None => Curve2::Spline { knots, points: n.points().to_vec() },
                Some(w) => Curve2::RationalSpline { knots, homogeneous: n.points().iter().zip(w).map(|(p, &w)| [p[0] * w, p[1] * w, w]).collect() },
            }
        }
        _ => return None,
    };
    let finite = match &made {
        Curve2::Spline { knots, points } => knots.iter().chain(points.iter().flatten()).all(|x| x.is_finite()),
        Curve2::RationalSpline { knots, homogeneous } => knots.iter().chain(homogeneous.iter().flatten()).all(|x| x.is_finite()),
    };
    finite.then_some(made)
}

/// `uv` inside `domain`, a side past it by its parameters' rounding (a billionth of the
/// domain's span) moved onto it; `None` for a box past it by more (as `scx_step` writes nets).
fn within(uv: Extent2d, domain: Extent2d) -> Option<Extent2d> {
    let (lo, hi, dl, dh) = (uv.min(), uv.max(), domain.min(), domain.max());
    let slack = |a: f64, b: f64| 1e-9 * (b - a).abs().max(1.0);
    let (su, sv) = (slack(dl.x, dh.x), slack(dl.y, dh.y));
    if lo.x < dl.x - su || lo.y < dl.y - sv || hi.x > dh.x + su || hi.y > dh.y + sv {
        return None;
    }
    Extent2d::from_corners(Point2::new(lo.x.max(dl.x), lo.y.max(dl.y)), Point2::new(hi.x.min(dh.x), hi.y.min(dh.y)))
}

/// The record surface of a NURBS surface, on its own (u, v).
fn nurbs_surface(n: &scx_nurbs_surface::NurbsSurface<3>) -> Surface {
    let u_knots = n.knots(ParamAxis::U).to_vec();
    let v_knots = n.knots(ParamAxis::V).to_vec();
    let rows: Vec<Vec<[f64; 3]>> = n.points().rows().map(<[_]>::to_vec).collect();
    match n.weights() {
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
    }
}

/// A face's surface as the record holds it: the surface (the set of points), whether its natural
/// normal is scx's, and whether its (u, v) are scx's (so scx's pcurves are the record's).
pub(crate) struct FaceSurface {
    pub(crate) surface: Surface,
    pub(crate) agrees: bool,
    same_uv: bool,
}

/// The record surface of `face`'s surface. A procedural surface is its net, where the net lies
/// within `zone` of it over the face.
pub(crate) fn surface(face: Face<'_>, zone: f64) -> Result<FaceSurface, BackendError> {
    let forward = |sense: Sense| sense == Sense::Forward;
    let analytic = |surface: Surface, agrees: bool| FaceSurface { surface, agrees, same_uv: false };
    Ok(match face.surface() {
        XSurface::Plane(p) => {
            let f = frame(p.frame(), 1.0);
            FaceSurface { surface: Surface::Plane { origin: f.origin, u_axis: f.x_axis, v_axis: f.y_axis }, agrees: true, same_uv: true }
        }
        XSurface::Cylinder(c) => analytic(Surface::Cylinder { frame: frame(c.frame(), 1.0), radius: c.radius().mm() }, forward(c.sense())),
        XSurface::Sphere(c) => analytic(Surface::Sphere { frame: frame(c.frame(), 1.0), radius: c.radius().mm() }, forward(c.sense())),
        XSurface::Torus(c) => analytic(
            Surface::Torus { frame: frame(c.frame(), 1.0), major_radius: c.major().mm(), minor_radius: c.minor().mm(), tube_start: 0.0 },
            forward(c.sense()),
        ),
        XSurface::Cone(c) => {
            // The radius at height h along the frame's z is r + k s h (s the sense): the record's
            // cone takes the signed half angle.
            let slope = c.half_angle() * c.sense().sign();
            analytic(Surface::Cone { frame: frame(c.frame(), 1.0), radius_at_origin: c.radius().mm(), half_angle: slope }, forward(c.sense()))
        }
        XSurface::Nurbs(n) => FaceSurface { surface: nurbs_surface(n), agrees: true, same_uv: true },
        XSurface::Procedural(p) => {
            let over = face.uv_box().and_then(|uv| within(uv, p.net().domain())).and_then(|uv| p.net_over(&uv));
            match over {
                Some((n, gap)) if gap <= zone => FaceSurface { surface: nurbs_surface(n), agrees: true, same_uv: true },
                Some((_, gap)) => {
                    return Err(unported(
                        Gap::ProceduralDefinition,
                        format!(
                            "a procedural surface (blend, offset or sweep by definition) whose net lies {gap:e} mm off it, past the body's resolution {zone:e} mm"
                        ),
                    ));
                }
                None => {
                    return Err(unported(
                        Gap::ProceduralDefinition,
                        "a procedural surface (blend, offset or sweep by definition) whose face reaches past its net's domain, or has no uv box",
                    ));
                }
            }
        }
        #[allow(unreachable_patterns)]
        _ => return Err(unported(Gap::Exporter, "a surface of a kind this adapter does not know")),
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
    /// Each scx edge's exact index, and whether its record curve is on scx's parameter.
    edges: BTreeMap<EdgeId, (u32, bool)>,
    faces: BTreeMap<FaceId, u32>,
    face_ids: Vec<FaceId>,
    edge_ids: Vec<EdgeId>,
    /// The body's resolution (mm): a pcurve or net off by more is not given.
    zone: f64,
}

/// The pieces of a loop cut at `cuts` (positions in `chain` where a seam use was left out),
/// each running from one cut to the next round the loop. No cut: the loop is one piece.
fn cut_at(chain: Vec<ExactUse>, walk: Vec<Vec<[f64; 3]>>, cuts: &[usize]) -> Vec<(Vec<ExactUse>, Vec<Vec<[f64; 3]>>)> {
    let n = chain.len();
    if cuts.is_empty() || n == 0 {
        return vec![(chain, walk)];
    }
    // A cut at the loop's end is the cut at its start.
    let mut cuts: Vec<usize> = cuts.iter().map(|c| c % n).collect();
    cuts.sort_unstable();
    cuts.dedup();
    let walked = walk.len() == n;
    let mut pieces = Vec::with_capacity(cuts.len());
    for (k, &c) in cuts.iter().enumerate() {
        let next = cuts[(k + 1) % cuts.len()];
        // The uses from position `c` up to `next` (round the loop's end where `next <= c`).
        let len = if next > c { next - c } else { n - c + next };
        let len = if cuts.len() == 1 { n } else { len };
        let piece: Vec<usize> = (0..len).map(|t| (c + t) % n).collect();
        let piece_walk = if walked { piece.iter().map(|&i| walk[i].clone()).collect() } else { Vec::new() };
        pieces.push((piece.iter().map(|&i| chain[i].clone()).collect(), piece_walk));
    }
    pieces
}

impl Builder<'_> {
    fn vertex(&mut self, v: VertexId) -> Result<u32, BackendError> {
        if let Some(&i) = self.vertices.get(&v) {
            return Ok(i);
        }
        let p = self.b.vertex(v).ok_or_else(|| unported(Gap::Exporter, "a vertex the body does not have"))?.point();
        let i = u32::try_from(self.out.vertices.len()).map_err(|_| unported(Gap::Exporter, "too many vertices"))?;
        self.out.vertices.push(pt(p));
        self.vertices.insert(v, i);
        Ok(i)
    }

    fn edge(&mut self, e: scx_brep::Edge<'_>) -> Result<(u32, bool), BackendError> {
        if let Some(&i) = self.edges.get(&e.id()) {
            return Ok(i);
        }
        let EdgeShape::Curve { curve: c, interval } = &e.geometry().shape else {
            return Err(unported(Gap::Exporter, "an edge with no curve"));
        };
        let made = curve(c, *interval)?;
        let [a, z] = e.ends();
        let vertices = [self.vertex(a)?, self.vertex(z)?];
        let i = u32::try_from(self.out.edges.len()).map_err(|_| unported(Gap::Exporter, "too many edges"))?;
        self.out.edges.push(ExactEdge { id: u64::from(e.id().raw()), curve: made.curve, interval: made.interval, vertices });
        self.edges.insert(e.id(), (i, made.same_parameter));
        self.edge_ids.push(e.id());
        Ok((i, made.same_parameter))
    }

    /// The face, once; its index. `natural_out`: scx's natural normal points out of the material
    /// (for a sheet: is the side the face is written on).
    fn face(&mut self, face: Face<'_>, natural_out: bool) -> Result<u32, BackendError> {
        if let Some(&i) = self.faces.get(&face.id()) {
            return Ok(i);
        }
        let FaceSurface { surface, agrees, same_uv } = surface(face, self.zone)?;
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
            // Points along each use, in the bound's direction: where a round face's loop goes
            // round its axis.
            let mut walk: Vec<Vec<[f64; 3]>> = Vec::with_capacity(uses.len());
            let mut lone = None;
            // scx's seam edges on a round face (used twice by this loop, once each way).
            let round = matches!(surface, Surface::Cylinder { .. } | Surface::Cone { .. });
            let twice: std::collections::BTreeSet<EdgeId> = if round {
                let ids: Vec<EdgeId> = uses.iter().map(|u| u.edge().id()).collect();
                ids.iter().filter(|e| ids.iter().filter(|x| x == e).count() == 2).copied().collect()
            } else {
                Default::default()
            };
            let mut cuts: Vec<usize> = Vec::new();
            for u in uses {
                let edge = u.edge();
                if twice.contains(&edge.id()) {
                    if cuts.last() != Some(&chain.len()) {
                        cuts.push(chain.len());
                    }
                    continue;
                }
                if matches!(u.geom(), UseGeom::Point(_)) || matches!(edge.geometry().shape, EdgeShape::Collapsed) {
                    lone = lone.or_else(|| Some(edge.ends()[0]));
                    continue;
                }
                let (e, same_parameter) = self.edge(edge)?;
                // scx's pcurve, on the edge's interval and parameter, where both the record's
                // (u, v) and the record edge's parameter are scx's and the pcurve is exact
                // within the body's resolution.
                let close = u.bound().is_none_or(|r| r.acc.length().mm() <= self.zone);
                let pc = match u.geom() {
                    UseGeom::Pcurve { curve: c, interval } if same_uv && same_parameter && close => pcurve(c, *interval),
                    _ => None,
                };
                let forward = (u.sense() == Sense::Forward) == agrees;
                if let EdgeShape::Curve { curve: c, interval } = &edge.geometry().shape {
                    let (lo, hi) = (interval.min(), interval.max());
                    let mut ps: Vec<[f64; 3]> = (0..=8).map(|k| pt(c.point(lo + (hi - lo) * f64::from(k) / 8.0))).collect();
                    if !forward {
                        ps.reverse();
                    }
                    walk.push(ps);
                }
                chain.push(ExactUse { edge: e, forward, pcurve: pc });
            }
            let pieces = match &surface {
                // scx's own seam on a round face need not run the face's whole height (a disc's
                // seam, merged with a bar's half-round wall below it, stops where the wall
                // begins), and the record's (u, v) cannot hold such a face. Its seam edges are
                // left out, the loop falling into the pieces between them; the assembler gives
                // the face a seam of its own across the whole band (`add_seams`), as it does a
                // STEP file's.
                Surface::Cylinder { .. } | Surface::Cone { .. } => cut_at(chain, walk, &cuts),
                _ => vec![(chain, walk)],
            };
            let many = pieces.len() > 1;
            for (k, (mut chain, walk)) in pieces.into_iter().enumerate() {
                if many && chain.is_empty() {
                    continue;
                }
                if let Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } = &surface
                    && walk.len() == chain.len()
                {
                    self.seam_start(&mut chain, &walk, frame);
                }
                let bound = match (chain.is_empty(), lone) {
                    (false, _) => ExactBound::Edges { uses: chain },
                    (true, Some(v)) => ExactBound::Vertex { vertex: self.vertex(v)? },
                    (true, None) => continue,
                };
                if outer_first && lp.index() == 0 && k == 0 {
                    outer = Some(bounds.len());
                }
                bounds.push(bound);
            }
        }
        let i = u32::try_from(self.out.faces.len()).map_err(|_| unported(Gap::Exporter, "too many faces"))?;
        self.out.faces.push(ExactFace { id: u64::from(face.id().raw()), surface, forward: natural_out == agrees, bounds, outer });
        self.faces.insert(face.id(), i);
        self.face_ids.push(face.id());
        Ok(i)
    }

    /// A loop on a cylinder or cone that goes once round its axis, started at a vertex where the
    /// record's seam may begin. The assembler gives a face whose loops go round its axis a seam:
    /// a ruling from a vertex of the loop the face lies above (tried from its first) to the other
    /// loop (`solidcore_step::assembly::seams`, `band_seam`). From a vertex whose own ruling edge
    /// runs on towards the other loop, that seam would lie along the edge, and the face's form then
    /// spans more than a turn ("a face of more than one turn": the peg of the `report-peg-*`
    /// cases, a bar's round end joined to a cylinder on it). So the loop starts at the first
    /// vertex none of whose ruling edges runs the way the seam goes: up the axis from a loop that
    /// runs round it counter-clockwise (seen from the record surface's natural normal the face
    /// is to the loop's left, above it), down from one that runs clockwise. A loop that does not
    /// go round the axis, or has no such vertex, is left as it is.
    fn seam_start(&self, chain: &mut [ExactUse], walk: &[Vec<[f64; 3]>], frame: &RFrame) {
        let o = frame.origin;
        let (x, y) = (frame.x_axis, frame.y_axis);
        let z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let angle = |p: [f64; 3]| {
            let d = sub(p, o);
            dot(d, y).atan2(dot(d, x))
        };
        // The turns the loop makes about the axis.
        let mut sum = 0.0;
        let mut last: Option<f64> = None;
        for p in walk.iter().flatten() {
            let a = angle(*p);
            if let Some(b) = last {
                let mut d = a - b;
                while d > std::f64::consts::PI {
                    d -= std::f64::consts::TAU;
                }
                while d < -std::f64::consts::PI {
                    d += std::f64::consts::TAU;
                }
                sum += d;
            }
            last = Some(a);
        }
        let turns = sum / std::f64::consts::TAU;
        if !((turns.abs() - 1.0).abs() < 0.25) {
            return;
        }
        let up = if turns > 0.0 { 1.0 } else { -1.0 };
        let point = |v: u32| self.out.vertices.get(v as usize).copied();
        let ends = |u: &ExactUse| self.out.edges.get(u.edge as usize).map(|e| if u.forward { e.vertices } else { [e.vertices[1], e.vertices[0]] });
        // A ruling edge: a line along the axis.
        let ruling = |u: &ExactUse| {
            self.out.edges.get(u.edge as usize).is_some_and(|e| match e.curve {
                Curve::Line { start, end } => {
                    let d = sub(end, start);
                    let n = dot(d, d).sqrt();
                    n > 0.0 && (dot(d, z).abs() - n).abs() <= 1e-9 * n
                }
                _ => false,
            })
        };
        let n = chain.len();
        let good = (0..n).find(|&i| {
            let (Some(here), Some(before)) = (chain.get(i), chain.get((i + n - 1) % n)) else { return false };
            let (Some([v, after]), Some([prior, _])) = (ends(here), ends(before)) else { return false };
            let (Some(p), Some(a), Some(b)) = (point(v), point(after), point(prior)) else { return false };
            // Neither ruling edge at the vertex runs from it the way the seam goes.
            let along = |q: [f64; 3]| dot(sub(q, p), z) * up > 0.0;
            !(ruling(here) && along(a)) && !(ruling(before) && along(b))
        });
        if let Some(i) = good {
            chain.rotate_left(i);
        }
    }

    /// A solid region's shell, faces out of the material.
    fn shell(&mut self, shell: scx_brep::Shell<'_>) -> Result<Vec<u32>, BackendError> {
        let mut faces = Vec::new();
        for (face, side) in shell.faces().filter(|(f, _)| !sheet(*f)) {
            faces.push(self.face(face, side == FaceSide::Back)?);
        }
        Ok(faces)
    }

    /// A shell's sheet faces, each once, on its natural side: an open shell.
    fn sheet_shell(&mut self, shell: scx_brep::Shell<'_>) -> Result<Vec<u32>, BackendError> {
        let mut faces = Vec::new();
        for (face, _) in shell.faces().filter(|(f, _)| sheet(*f)) {
            if !self.faces.contains_key(&face.id()) {
                faces.push(self.face(face, true)?);
            }
        }
        Ok(faces)
    }

    /// Whether every edge the faces use is used at least twice among them: a closed shell.
    fn closed(&self, faces: &[u32]) -> bool {
        let mut count: BTreeMap<u32, usize> = BTreeMap::new();
        for f in faces {
            for b in self.out.faces.get(*f as usize).map(|f| f.bounds.as_slice()).unwrap_or_default() {
                if let ExactBound::Edges { uses } = b {
                    for u in uses {
                        *count.entry(u.edge).or_default() += 1;
                    }
                }
            }
        }
        count.values().all(|n| *n >= 2)
    }
}

/// `b` as an exact body, with the scx id of each face and edge.
pub(crate) fn exact(b: &Brep) -> Result<Exact, BackendError> {
    let mut budget = scx_num::budget::Budget::new(1 << 24);
    let stop = scx_num::budget::Stop::new();
    let layout = scx_step::write::layout(b, &mut budget, &stop).map_err(|e| match e {
        scx_step::write::BodyCause::WireOrVertex { .. } => {
            unported(Gap::SheetsAndWires, "a body with wire edges or lone vertices (an exact body has no wire or vertex shell)")
        }
        e => unported(Gap::Exporter, format!("layout: {e:?}")),
    })?;
    let zone = b.resolution().zone().mm();
    let mut builder = Builder {
        b,
        out: ExactBody { tolerance: zone, vertices: Vec::new(), edges: Vec::new(), faces: Vec::new(), shells: Vec::new(), kind: ExactKind::Solid },
        vertices: BTreeMap::new(),
        edges: BTreeMap::new(),
        faces: BTreeMap::new(),
        face_ids: Vec::new(),
        edge_ids: Vec::new(),
        zone,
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
    let sheets = layout.sheets.len();
    for s in layout.sheets {
        if s.faces().any(|(f, _)| !sheet(f)) {
            return Err(unported(
                Gap::SheetsAndWires,
                "a sheet face on a solid's shell (a non-manifold body: the record keeps sheets in open shells of their own)",
            ));
        }
        let faces = builder.sheet_shell(s)?;
        if faces.is_empty() {
            continue;
        }
        if builder.closed(&faces) {
            return Err(unported(Gap::SheetsAndWires, "a closed shell of sheet faces (the record would take it for a solid's)"));
        }
        builder.out.shells.push(faces);
    }
    builder.out.kind = match (solids, voids, sheets) {
        (0, _, 0) => return Err(unported(Gap::SheetsAndWires, "a body with no solid and no sheet")),
        (1, 0, 0) => ExactKind::Solid,
        (1, _, 0) => ExactKind::Voids,
        (_, 0, _) => ExactKind::Shells,
        _ => return Err(unported(Gap::SheetsAndWires, "a solid with voids beside other solids or sheets (an exact body has no form for it)")),
    };
    Ok(Exact { body: builder.out, faces: builder.face_ids, edges: builder.edge_ids })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

    use super::*;
    use scx_curve::{Hyperbola, Parabola};
    use scx_num::units::Length;
    use scx_num::vector3d::{Point3, Vec3};

    fn eval(c: &Curve, t: f64) -> [f64; 3] {
        // De Boor on the clamped quadratic spans these tests make.
        let (knots, h): (Vec<f64>, Vec<[f64; 4]>) = match c {
            Curve::Spline { knots, points } => (knots.clone(), points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()),
            Curve::RationalSpline { knots, homogeneous } => (knots.clone(), homogeneous.clone()),
            _ => panic!("{c:?}"),
        };
        let p = knots.len() - h.len() - 1;
        let mut k = p;
        while k + 1 < h.len() && t >= knots[k + 1] {
            k += 1;
        }
        let mut d: Vec<[f64; 4]> = (0..=p).map(|j| h[j + k - p]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = j + k - p;
                let a = (t - knots[i]) / (knots[i + 1 + p - r] - knots[i]);
                d[j] = [0, 1, 2, 3].map(|x| (1.0 - a) * d[j - 1][x] + a * d[j][x]);
            }
        }
        let q = d[p];
        [q[0] / q[3], q[1] / q[3], q[2] / q[3]]
    }

    fn frame() -> Frame {
        Frame::new(Point3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 1.0, 0.0)).unwrap()
    }

    /// A sheet of one face of `surface` over `[u0, u1] x [v0, v1]`, held: its record.
    fn sheet_record(surface: &XSurface, [u0, u1, v0, v1]: [f64; 4]) -> solidcraft_kernel_api::record::brep::Brep {
        let uv = Extent2d::from_corners(Point2::new(u0, v0), Point2::new(u1, v1)).unwrap();
        let made = crate::with_cx(|cx| scx_make::face(surface, &scx_make::Bound::Box(uv), cx)).unwrap();
        let ex = exact(&made.body).unwrap();
        assert_eq!(ex.body.kind, ExactKind::Shells);
        assert_eq!(ex.body.shells.len(), 1);
        assert_eq!(ex.body.faces.len(), 1);
        let held = crate::ScxBody::hold(made.body).unwrap();
        held.record
    }

    /// A sheet crosses: one open shell in the infinite region, its face of its own kind, and the
    /// record adopted back into scx.
    #[test]
    fn sheets_cross_both_ways() {
        let plane = XSurface::Plane(scx_surface::Plane::new(frame()));
        let cylinder = XSurface::Cylinder(scx_surface::Cylinder::new(frame(), Length::from_mm(5.0), Sense::Forward).unwrap());
        for (s, uv, kind) in [(plane, [0.0, 10.0, 0.0, 4.0], "Plane"), (cylinder, [0.0, 2.0, 0.0, 7.0], "Cylinder")] {
            let r = sheet_record(&s, uv);
            assert_eq!(r.faces.len(), 1, "{r:#?}");
            assert!(format!("{:?}", r.faces[0].surface).starts_with(kind), "{:?}", r.faces[0].surface);
            assert_eq!(r.regions.len(), 1, "a sheet bounds no region: {:?}", r.regions);
            assert_eq!(r.edges.len(), 4);
            let back = crate::adopt(&r).unwrap();
            assert_eq!(back.scx().faces().count(), 1);
        }
    }

    /// A parabola's spline is the parabola at its own parameter.
    #[test]
    fn a_parabola_is_its_quadratic() {
        let p = XCurve::Parabola(Parabola::new(frame(), Length::from_mm(2.5), Sense::Reversed).unwrap());
        let s = open_conic(&p, [-1.5, 2.0], false).unwrap();
        for k in 0..=20 {
            let t = -1.5 + 3.5 * f64::from(k) / 20.0;
            let (a, b) = (eval(&s, t), pt(p.point(t)));
            assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-9), "{t}: {a:?} {b:?}");
        }
    }

    /// A hyperbola's spline passes through the hyperbola: at its knots by parameter, and
    /// everywhere on its set of points.
    #[test]
    fn a_hyperbola_is_its_rational_spline() {
        let f = frame();
        let h = XCurve::Hyperbola(Hyperbola::new(f, Length::from_mm(3.0), Length::from_mm(2.0), Sense::Forward).unwrap());
        let s = open_conic(&h, [-2.5, 4.0], true).unwrap();
        let Curve::RationalSpline { knots, .. } = &s else { panic!() };
        for &t in knots {
            let (a, b) = (eval(&s, t), pt(h.point(t)));
            assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-9 * b[i].abs().max(1.0)), "{t}: {a:?} {b:?}");
        }
        // On the hyperbola: (x/a)² − (y/b)² = 1 in its frame.
        let (o, x, y) = (f.origin(), *f.x(), f.z().cross(*f.x()));
        for k in 0..=60 {
            let t = -2.5 + 6.5 * f64::from(k) / 60.0;
            let q = eval(&s, t);
            let d = Vec3::new(q[0] - o.x, q[1] - o.y, q[2] - o.z);
            let (u, v) = (d.dot(x) / 3.0, d.dot(y) / 2.0);
            assert!((u * u - v * v - 1.0).abs() < 1e-9 * (u * u).max(1.0), "{t}: {u} {v}");
        }
    }
}
