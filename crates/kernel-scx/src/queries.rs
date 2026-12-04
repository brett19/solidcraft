//! Queries a held scx body answers from its own form, and restoring a stored body.
//!
//! Each function answers the `HeldKernel`/`HeldBody` method of its name; `None` falls back to the
//! router, which reads the body's record (counted). Ids are the record's indices (an
//! [`ScxBody`]'s topology is its record's): each is mapped to scx's through the body's id maps.
//!
//! Where the record split an scx face into pieces (at a seam scx does not have), or made an edge
//! scx does not have, a query that would have to tell the pieces apart falls back.

use std::collections::HashMap;
use std::sync::Arc;

use scx_brep::{Brep, EdgeId, EdgeShape, Entity, EntityKind, Face, FaceId, FaceSide, VertexId};
use scx_curve::Curve as XCurve;
use scx_num::budget::{Budget, Stop};
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use scx_surface::Surface as XSurface;
use solidcraft_kernel_api::{
    BackendError, Certainty, ClassifiedPoint, EdgeExact, FaceExact, FaceHit, HeldBody, HeldCurve, HeldCurveKind, HeldMass, HeldMesh, HeldPlane,
    HeldSurface, Rigor, StoredBody, Validity,
};

use crate::{ScxBody, ScxKernel, exact, with_cx};

/// scx's failure at `stage`, by its debug form (every scx error is `Debug`).
fn failed(stage: &str, e: impl std::fmt::Debug) -> BackendError {
    crate::failed(stage, format!("{e:?}"))
}

/// The work one query may do (scx's budget units): generous, so a query is never cut short on a
/// body scx made, yet bounded.
const WORK: u64 = 1 << 28;

fn work() -> (Budget, Stop) {
    (Budget::new(WORK), Stop::new())
}

fn pt(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn arr(v: XVec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn invalid(what: impl std::fmt::Display) -> BackendError {
    BackendError::Invalid(format!("scx: {what}"))
}

fn unsupported(what: impl std::fmt::Display) -> BackendError {
    BackendError::Unsupported(format!("scx: {what}"))
}

/// The scx face of record face `face`.
fn face_id(b: &ScxBody, face: u64) -> Result<FaceId, BackendError> {
    usize::try_from(face)
        .ok()
        .and_then(|i| b.face_of_record.get(i).copied().flatten())
        .ok_or_else(|| invalid(format!("record face {face} has no scx face")))
}

/// The scx face of record face `face` when it is that whole face (the record did not split it).
fn whole_face(b: &ScxBody, face: u64) -> Result<FaceId, BackendError> {
    let f = face_id(b, face)?;
    if b.faces.get(&f).is_some_and(|v| v.len() == 1) {
        Ok(f)
    } else {
        Err(unsupported(format!("record face {face} is a piece of an scx face the record split")))
    }
}

/// The record face of scx face `f` when the record holds it whole.
fn record_face(b: &ScxBody, f: FaceId) -> Option<usize> {
    match b.faces.get(&f).map(Vec::as_slice) {
        Some([one]) => Some(*one),
        _ => None,
    }
}

/// The sign that turns `face`'s natural normal out of the material: `None` for a face with
/// material on both sides or neither (a sheet, an internal face).
fn outward(face: Face<'_>) -> Option<f64> {
    let solid = |side| face.shell(side).region().is_solid();
    match (solid(FaceSide::Front), solid(FaceSide::Back)) {
        (false, true) => Some(1.0),
        (true, false) => Some(-1.0),
        _ => None,
    }
}

fn face_of<'a>(b: &'a ScxBody, f: FaceId) -> Result<Face<'a>, BackendError> {
    b.body.face(f).ok_or_else(|| invalid("a face scx's body does not have"))
}

/// The outward unit normal of face `f` at its point nearest `p`.
fn normal_near(body: &Brep, f: FaceId, p: Point3) -> Result<[f64; 3], BackendError> {
    let face = body.face(f).ok_or_else(|| invalid("a face scx's body does not have"))?;
    let sign = outward(face).ok_or_else(|| unsupported("a face with no outward side"))?;
    let s = scx_bodyq::face_surface(body, f).map_err(|e| failed("face surface", e))?;
    let (mut budget, stop) = work();
    let near = s.closest_point(p, None, &mut budget, &stop).map_err(|e| failed("closest point", e))?;
    let n = s.normal(near.uv).map_err(|e| failed("normal", e))?.ok_or_else(|| unsupported("no normal at a pole"))?;
    let n = n * sign;
    let len = n.length();
    if !(len.is_finite() && len > 0.0) {
        return Err(unsupported("no normal there"));
    }
    Ok(arr(n / len))
}

/// The record's faces of scx edge `e`, each once.
fn edge_faces(b: &ScxBody, e: scx_brep::Edge<'_>) -> Option<Vec<u64>> {
    let mut out = Vec::new();
    for fin in e.fins() {
        let f = record_face(b, fin.face)? as u64;
        if !out.contains(&f) {
            out.push(f);
        }
    }
    Some(out)
}

pub(crate) fn bounds(b: &ScxBody) -> Option<[[f64; 3]; 2]> {
    // scx_bodyq::tight_body_box on a procedural face (a twisted or screw sweep's wall) runs for
    // tens of seconds per million budget units: the record answers those bodies.
    if b.body.faces().any(|f| matches!(f.surface(), XSurface::Procedural(_))) {
        return None;
    }
    let got = with_cx(|cx| scx_bodyq::tight_body_box(&b.body, cx)).ok()?;
    // scx grows the box by each face's accuracy plus the body's resolution (`scx_bodyq::tight`):
    // the resolution taken off, it still holds the body, and is exact for analytic faces.
    let zone = b.body.resolution().zone().mm();
    let (lo, hi) = (pt(got.min()).map(|x| x + zone), pt(got.max()).map(|x| x - zone));
    if lo.iter().zip(&hi).any(|(l, h)| l > h) {
        return None;
    }
    lo.iter().chain(&hi).all(|v| v.is_finite()).then_some([lo, hi])
}

pub(crate) fn restore(k: &ScxKernel, stored: &StoredBody) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = k;
    Some(store::read(stored).map(crate::held))
}

pub(crate) fn is_sheet(b: &ScxBody) -> Option<bool> {
    // A sheet: a face with the same shell on both sides. (An edge with one fin is no test: a
    // sphere's pole and a cone's apex edge have one.)
    Some(b.body.faces().any(|f| f.record().sides[0] == f.record().sides[1]))
}

pub(crate) fn tessellate(b: &ScxBody, chord: f64, angle: Option<f64>) -> Option<Result<HeldMesh, BackendError>> {
    // Every record face whole and every record edge scx's: else the triangles of a split face
    // could not be told apart, or an edge would be missing.
    if b.face_of_record.iter().any(Option::is_none) || b.faces.values().any(|v| v.len() != 1) || b.edge_of_record.iter().any(Option::is_none) {
        return None;
    }
    let made = (|| -> Result<HeldMesh, BackendError> {
        let mut spec = scx_tess::TessSpec::new(Length::from_mm(chord), b.body.resolution()).map_err(|e| failed("tessellation spec", e))?;
        if let Some(a) = angle {
            spec = spec.with_angle(a).map_err(|e| failed("tessellation spec", e))?;
        }
        let (mut budget, stop) = work();
        let m = scx_tess::tessellate(&b.body, &spec, &mut budget, &stop).map_err(|e| failed("tessellation", e))?;
        let mut out = HeldMesh::default();
        // One position per (face, scx point), carrying that face's outward normal there.
        let mut at: HashMap<(FaceId, u32), u32> = HashMap::new();
        // scx winds every triangle counter-clockwise seen from outside, but a face's normals are
        // its surface's, whichever way that faces: each face's sign is the one that agrees with
        // its triangles' winding.
        let mut agree: HashMap<FaceId, f64> = HashMap::new();
        for ((tri, normals), &f) in m.triangles.iter().zip(&m.normals).zip(&m.face_of) {
            let corner = |i: usize| tri.get(i).and_then(|&p| m.positions.get(p as usize)).copied();
            let (Some(a), Some(b2), Some(c)) = (corner(0), corner(1), corner(2)) else { continue };
            let w = (b2 - a).cross(c - a);
            *agree.entry(f).or_insert(0.0) += normals.iter().map(|n| n.dot(w)).sum::<f64>();
        }
        let mut signs: HashMap<FaceId, (f64, u64)> = HashMap::new();
        for ((tri, normals), &f) in m.triangles.iter().zip(&m.normals).zip(&m.face_of) {
            let (sign, face) = match signs.get(&f) {
                Some(&s) => s,
                None => {
                    let sign = if agree.get(&f).copied().unwrap_or(0.0) < 0.0 { -1.0 } else { 1.0 };
                    let face = record_face(b, f).ok_or_else(|| unsupported("a face the record split"))? as u64;
                    signs.insert(f, (sign, face));
                    (sign, face)
                }
            };
            let mut corners = [0u32; 3];
            for (k, (&p, &n)) in tri.iter().zip(normals).enumerate() {
                let index = match at.get(&(f, p)) {
                    Some(&i) => i,
                    None => {
                        let point = m.positions.get(p as usize).ok_or_else(|| invalid("a triangle past its points"))?;
                        let i = u32::try_from(out.positions.len()).map_err(|_| invalid("too many points"))?;
                        out.positions.push(pt(*point));
                        let n = n * sign;
                        let len = n.length();
                        out.normals.push(if len > 0.0 && len.is_finite() { arr(n / len) } else { [0.0, 0.0, 0.0] });
                        at.insert((f, p), i);
                        i
                    }
                };
                corners[k] = index;
            }
            out.triangles.push(corners);
            out.tri_face.push(face);
        }
        // A normal scx could not give (a pole) is its triangle's.
        for (t, c) in out.triangles.iter().enumerate() {
            let p = |i: u32| out.positions.get(i as usize).copied().unwrap_or_default();
            let (a, bb, cc) = (p(c[0]), p(c[1]), p(c[2]));
            let u = [bb[0] - a[0], bb[1] - a[1], bb[2] - a[2]];
            let v = [cc[0] - a[0], cc[1] - a[1], cc[2] - a[2]];
            let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            let _ = t;
            for &i in c {
                if let Some(slot) = out.normals.get_mut(i as usize)
                    && *slot == [0.0, 0.0, 0.0]
                    && len > 0.0
                {
                    *slot = [n[0] / len, n[1] / len, n[2] / len];
                }
            }
        }
        for line in &m.edges {
            let Some(&index) = b.edges.get(&line.edge) else { continue };
            let edge = b.body.edge(line.edge).ok_or_else(|| invalid("an edge scx's body does not have"))?;
            let faces = edge_faces(b, edge).ok_or_else(|| unsupported("an edge of a face the record split"))?;
            let points = line
                .points
                .iter()
                .map(|&i| m.positions.get(i as usize).map(|p| pt(*p)))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| invalid("an edge past its points"))?;
            // A seam: the same face on both sides.
            out.seams.push(edge.fins().len() == 2 && faces.len() == 1);
            out.edges.push(points);
            out.edge_faces.push(faces);
            out.edge_ids.push(index as u64);
        }
        Ok(out)
    })();
    Some(made)
}

pub(crate) fn ray(b: &ScxBody, origin: [f64; 3], direction: [f64; 3]) -> Option<Result<Vec<FaceHit>, BackendError>> {
    let d = crate::vector(direction);
    let len = d.length();
    if !(len.is_finite() && len > 0.0) || !origin.iter().all(|v| v.is_finite()) {
        return None;
    }
    let (mut budget, stop) = work();
    let zone = b.body.resolution().zone();
    let picked = scx_bodyq::pick(&b.body, crate::point(origin), d / len, EntityKind::Face, zone, &mut budget, &stop).ok()?;
    let mut hits = Vec::new();
    for p in picked {
        let Entity::Face(f) = p.entity else { continue };
        // Crossings only: a face the ray passes near without crossing is no hit.
        if p.distance > zone.mm() {
            continue;
        }
        // A piece of a face the record split cannot be named: the record answers.
        let face = record_face(b, f)?;
        hits.push(FaceHit { face, point: pt(p.at), distance: p.depth });
    }
    hits.sort_by(|a, c| a.distance.total_cmp(&c.distance).then(a.face.cmp(&c.face)));
    Some(Ok(hits))
}

pub(crate) fn classify(b: &ScxBody, point: [f64; 3]) -> Option<Result<ClassifiedPoint, BackendError>> {
    let p = crate::point(point);
    let (mut budget, stop) = work();
    let class = scx_bodyq::classify_point(&b.body, p, &mut budget, &stop).ok()?;
    let face = match class {
        scx_bodyq::PointClass::In(r) => {
            let solid = b.body.region(r).is_some_and(|r| r.is_solid());
            return Some(Ok(if solid { ClassifiedPoint::Inside } else { ClassifiedPoint::Outside }));
        }
        scx_bodyq::PointClass::On(Entity::Face(f)) => f,
        scx_bodyq::PointClass::On(Entity::Edge(e)) => b.body.edge(e)?.fins().next()?.face,
        scx_bodyq::PointClass::On(Entity::Vertex(v)) => b.body.vertex(v)?.edges().find_map(|e| e.fins().next())?.face,
        _ => return None,
    };
    let record = record_face(b, face)?;
    let normal = normal_near(&b.body, face, p).ok()?;
    // Rounded once from the exact normal: within a few ulps of it.
    let normal = solidcraft_kernel_api::UnitNormal { value: normal, bound: 1e-12 };
    Some(Ok(ClassifiedPoint::On { face: record, normal }))
}

pub(crate) fn face_surface(b: &ScxBody, face: u64) -> Option<Result<HeldSurface, BackendError>> {
    Some((|| -> Result<HeldSurface, BackendError> {
        let f = face_id(b, face)?;
        let face = face_of(b, f)?;
        Ok(match face.surface() {
            XSurface::Plane(p) => {
                let Some(sign) = outward(face) else { return Ok(HeldSurface::Other) };
                let n = *p.frame().z() * sign;
                let o = p.frame().origin();
                // The plane's point nearest the origin, as the record's answer gives it.
                let d = n.x * o.x + n.y * o.y + n.z * o.z;
                HeldSurface::Plane { point: [n.x * d, n.y * d, n.z * d], normal: arr(n) }
            }
            XSurface::Cylinder(c) => HeldSurface::Cylinder { origin: pt(c.frame().origin()), axis: arr(*c.frame().z()), radius: c.radius().mm() },
            XSurface::Cone(c) => {
                // S(u, v) = O + (r + k v) D(u) + v Z: the apex at v = -r / k, the cone opening
                // along Z where k > 0.
                let k = c.half_angle().tan();
                if !(k.is_finite() && k != 0.0) {
                    return Ok(HeldSurface::Other);
                }
                let z = *c.frame().z();
                let apex = c.frame().origin() + z * (-c.radius().mm() / k);
                let axis = if k > 0.0 { z } else { z * -1.0 };
                HeldSurface::Cone { apex: pt(apex), axis: arr(axis), half_angle: c.half_angle().abs() }
            }
            XSurface::Sphere(s) => HeldSurface::Sphere { center: pt(s.frame().origin()), radius: s.radius().mm() },
            XSurface::Torus(t) => HeldSurface::Torus { center: pt(t.frame().origin()), axis: arr(*t.frame().z()), major: t.major().mm(), minor: t.minor().mm() },
            XSurface::Nurbs(_) => HeldSurface::Spline,
            #[allow(unreachable_patterns)]
            _ => HeldSurface::Other,
        })
    })())
}

/// The scx vertex of record vertex `vertex`, through a record edge that ends there.
fn vertex_id(b: &ScxBody, vertex: u64) -> Option<VertexId> {
    let v = u32::try_from(vertex).ok()?;
    b.record.edges.iter().zip(&b.edge_of_record).find_map(|(e, x)| {
        let end = e.vertices.iter().position(|&w| w == v)?;
        let ends = b.body.edge((*x)?)?.ends();
        ends.get(end).copied()
    })
}

pub(crate) fn vertex_point(b: &ScxBody, vertex: u64) -> Option<Result<[f64; 3], BackendError>> {
    let v = vertex_id(b, vertex)?;
    Some(b.body.vertex(v).map(|v| pt(v.point())).ok_or_else(|| invalid(format!("no vertex {vertex}"))))
}

pub(crate) fn face_plane(b: &ScxBody, face: u64) -> Option<Result<Option<HeldPlane>, BackendError>> {
    let f = face_id(b, face).ok()?;
    let face = b.body.face(f)?;
    match face.surface() {
        XSurface::Plane(p) => {
            let sign = outward(face)?;
            let fr = p.frame();
            let y = *fr.y() * sign;
            Some(Ok(Some(HeldPlane { origin: pt(fr.origin()), x: arr(*fr.x()), y: arr(y) })))
        }
        // A B-spline face may be flat: the record's check answers.
        XSurface::Nurbs(_) | XSurface::Procedural(_) => None,
        #[allow(unreachable_patterns)]
        _ => Some(Ok(None)),
    }
}

/// An scx edge's curve over the edge, start vertex to end vertex.
#[derive(Debug)]
struct ScxCurve {
    curve: XCurve,
    interval: [f64; 2],
}

impl HeldCurve for ScxCurve {
    fn interval(&self) -> [f64; 2] {
        self.interval
    }

    fn point(&self, t: f64) -> Option<[f64; 3]> {
        if !t.is_finite() {
            return None;
        }
        let p = pt(self.curve.point(t));
        p.iter().all(|v| v.is_finite()).then_some(p)
    }

    fn tangent(&self, t: f64) -> Option<[f64; 3]> {
        if !t.is_finite() {
            return None;
        }
        let jet = self.curve.jet::<1>(t, scx_nurbs::Approach::Above);
        let d = jet.d[0];
        let len = d.length();
        (len.is_finite() && len > 0.0).then(|| arr(d / len))
    }

    fn kind(&self) -> HeldCurveKind {
        match &self.curve {
            XCurve::Line(_) => HeldCurveKind::Line,
            XCurve::Circle(c) => {
                let axis = *c.frame().z() * c.sense().sign();
                HeldCurveKind::Circle {
                    center: pt(c.frame().origin()),
                    axis: arr(axis),
                    radius: c.radius().mm(),
                    span: self.interval[1] - self.interval[0],
                }
            }
            XCurve::Ellipse(_) => HeldCurveKind::Ellipse,
            XCurve::Nurbs(_) => HeldCurveKind::Spline,
            #[allow(unreachable_patterns)]
            _ => HeldCurveKind::Other,
        }
    }

    fn exact(&self) -> Option<EdgeExact> {
        let iv = scx_num::extent1d::Extent1d::new(self.interval[0], self.interval[1])?;
        let made = exact::curve(&self.curve, iv).ok()?;
        Some(EdgeExact { curve: made.curve, form: None, interval: made.interval.unwrap_or(self.interval) })
    }
}

pub(crate) fn edge_curve(b: &ScxBody, edge: u64) -> Option<Result<Box<dyn HeldCurve>, BackendError>> {
    let e = usize::try_from(edge).ok().and_then(|i| b.edge_of_record.get(i).copied().flatten())?;
    let e = b.body.edge(e)?;
    let EdgeShape::Curve { curve, interval, .. } = &e.geometry().shape else { return None };
    let (lo, hi) = (interval.min(), interval.max());
    // The edge must run from its start vertex at `lo` to its end at `hi`, as the record's does.
    let [a, z] = e.ends();
    let (pa, pz) = (b.body.vertex(a)?.point(), b.body.vertex(z)?.point());
    let tol = b.body.resolution().zone().mm().max(1e-9) * 10.0;
    if (curve.point(lo) - pa).length() > tol || (curve.point(hi) - pz).length() > tol {
        return None;
    }
    Some(Ok(Box::new(ScxCurve { curve: curve.clone(), interval: [lo, hi] })))
}

pub(crate) fn store(b: &ScxBody) -> Option<Result<StoredBody, BackendError>> {
    Some(store::write(b))
}

pub(crate) fn face_exact(b: &ScxBody, face: u64) -> Option<Result<FaceExact, BackendError>> {
    let f = face_id(b, face).ok()?;
    let face = b.body.face(f)?;
    let surface = exact::surface(face, b.body.resolution().zone().mm()).ok()?.surface;
    Some(Ok(FaceExact { surface, form: None }))
}

pub(crate) fn face_sense(b: &ScxBody, face: u64) -> Option<Result<bool, BackendError>> {
    let f = face_id(b, face).ok()?;
    let face = b.body.face(f)?;
    let agrees = exact::surface(face, b.body.resolution().zone().mm()).ok()?.agrees;
    let sign = outward(face)?;
    // Out of the material along the exchange surface's natural normal.
    Some(Ok((sign > 0.0) == agrees))
}

pub(crate) fn edge_tolerance(b: &ScxBody, edge: u64) -> Option<Result<f64, BackendError>> {
    // The tolerance the record holds (the contract's): the assembler set it from scx's.
    let e = usize::try_from(edge).ok().and_then(|i| b.record.edges.get(i))?;
    Some(Ok(e.tolerance))
}

pub(crate) fn vertex_tolerance(b: &ScxBody, vertex: u64) -> Option<Result<f64, BackendError>> {
    let v = usize::try_from(vertex).ok().and_then(|i| b.record.vertices.get(i))?;
    Some(Ok(v.tolerance))
}

pub(crate) fn moved(b: &ScxBody, matrix: [[f64; 4]; 4]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let m = matrix;
    if m.iter().flatten().any(|v| !v.is_finite()) || m[0][3] != 0.0 || m[1][3] != 0.0 || m[2][3] != 0.0 || m[3][3] != 1.0 {
        return None;
    }
    let col = |j: usize| XVec3::new(m[j][0], m[j][1], m[j][2]);
    let a = scx_num::math::Affine::from_axes(col(0), col(1), col(2), Point3::new(m[3][0], m[3][1], m[3][2]));
    if !a.is_rigid(1e-9) || col(0).cross(col(1)).dot(col(2)) < 0.0 {
        return None;
    }
    let made = (|| -> Result<ScxBody, BackendError> {
        let doc = scx_brep::Document::default();
        let mut draft = b.body.edit();
        draft.transform(&a, &doc).map_err(|e| failed("move", e))?;
        let (body, _) = draft.finish(&doc).map_err(|e| failed("move", e))?;
        let moved = ScxBody::hold(body)?;
        // Numbered as before, or the move's history would not be the identity.
        if moved.face_of_record != b.face_of_record || moved.edge_of_record != b.edge_of_record || moved.record.vertices.len() != b.record.vertices.len() {
            return Err(unsupported("the moved body's record is numbered otherwise"));
        }
        Ok(moved)
    })();
    Some(made.map(crate::held))
}

pub(crate) fn mass(b: &ScxBody) -> Option<Result<HeldMass, BackendError>> {
    Some((|| -> Result<HeldMass, BackendError> {
        let accuracy = scx_mass::RelAccuracy::new(1e-9).map_err(|e| failed("mass", e))?;
        let spec = scx_mass::MassSpec::new(accuracy);
        let (mut budget, stop) = work();
        let mut scratch = scx_brep::op::Scratch::new();
        let m = scx_mass::mass(&b.body, &spec, &mut scratch, &mut budget, &stop).map_err(|e| failed("mass", e))?;
        let solid = m.volume.abs() > 0.0;
        let centroid = if solid { m.centroid() } else { m.area_centroid() }.ok_or_else(|| unsupported("a body with no volume or area"))?;
        Ok(HeldMass { volume: m.volume, area: m.area, centroid: pt(centroid) })
    })())
}

pub(crate) fn check(b: &ScxBody, faces: Option<&[u64]>, rigor: Rigor) -> Option<Result<Validity, BackendError>> {
    let _ = (faces, rigor);
    // scx's full check of its own result: a clean body is valid; anything found, or a check
    // that did not finish, has the record checked as before (no feature refused on scx's word).
    let found = with_cx(|cx| scx_check::check(&b.body, cx, scx_check::Scope::Full)).ok()?;
    found.is_clean().then_some(Ok(Validity::Valid))
}

pub(crate) fn prove(b: &ScxBody, faces: Option<&[u64]>) -> Option<Result<Vec<(u64, Certainty)>, BackendError>> {
    // scx builds no face by sampling: every face it holds is exact or proved as built.
    let all: Vec<u64> = match faces {
        Some(f) => f.to_vec(),
        None => (0..b.face_of_record.len() as u64).collect(),
    };
    Some(Ok(all.into_iter().map(|f| (f, Certainty::Proved)).collect()))
}

/// The model cache's form of an scx body: scx's own record of the body, and the SolidCraft
/// record with the maps between their ids (the record is made when the body is held, so it is
/// stored beside it rather than assembled again).
mod store {
    use super::*;

    /// What this adapter writes, and reads back only from itself.
    pub(super) const VERSION: &str = concat!("scx-adapter ", env!("CARGO_PKG_VERSION"), " scx-record 1");
    const MAGIC: &[u8; 8] = b"SCXHELD1";

    fn put(out: &mut Vec<u8>, bytes: &[u8]) -> Result<(), BackendError> {
        let n = u64::try_from(bytes.len()).map_err(|_| invalid("too long to store"))?;
        out.extend_from_slice(&n.to_le_bytes());
        out.extend_from_slice(bytes);
        Ok(())
    }

    fn take<'a>(input: &mut &'a [u8]) -> Result<&'a [u8], BackendError> {
        let bad = || invalid("a stored body cut short");
        let (n, rest) = input.split_at_checked(8).ok_or_else(bad)?;
        let n = usize::try_from(u64::from_le_bytes(n.try_into().map_err(|_| bad())?)).map_err(|_| bad())?;
        let (body, rest) = rest.split_at_checked(n).ok_or_else(bad)?;
        *input = rest;
        Ok(body)
    }

    /// Ids as `u32`, `u32::MAX` for none.
    fn ids(v: impl Iterator<Item = Option<u32>>) -> Vec<u8> {
        v.flat_map(|i| i.unwrap_or(u32::MAX).to_le_bytes()).collect()
    }

    fn read_ids(bytes: &[u8]) -> Result<Vec<Option<u32>>, BackendError> {
        if bytes.len() % 4 != 0 {
            return Err(invalid("stored ids"));
        }
        Ok(bytes.chunks_exact(4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).map(|i| (i != u32::MAX).then_some(i)).collect())
    }

    pub(super) fn write(b: &ScxBody) -> Result<StoredBody, BackendError> {
        use solidcraft_kernel_api::record::brep::envelope::{Metadata, VERSION as RECORD};
        use solidcraft_kernel_api::record::native;
        let scx = scx_record::encode(&b.body).map_err(|e| failed("store: scx_record", e))?;
        let saved = native::Saved {
            solid: b.record.clone(),
            metadata: Metadata { version: RECORD, color: None, paint: None, boundaries: None, face_sources: None, history: None, preserve_boundaries: false },
            runtime: native::Runtime { size: 0.0, coarse_missing: None },
        };
        let record = native::encode(&saved).map_err(|e| failed("store: record", e))?;
        let mut out = MAGIC.to_vec();
        put(&mut out, &scx)?;
        put(&mut out, &record)?;
        put(&mut out, &ids(b.face_of_record.iter().map(|f| f.map(|f| f.raw()))))?;
        put(&mut out, &ids(b.edge_of_record.iter().map(|e| e.map(|e| e.raw()))))?;
        Ok(StoredBody { version: VERSION.to_owned(), bytes: out })
    }

    pub(super) fn read(stored: &StoredBody) -> Result<ScxBody, BackendError> {
        use solidcraft_kernel_api::record::native;
        if stored.version != VERSION {
            return Err(invalid(format!("a body stored by {}, not {VERSION}", stored.version)));
        }
        let mut input = stored.bytes.strip_prefix(MAGIC.as_slice()).ok_or_else(|| invalid("not a stored scx body"))?;
        let (scx, record, faces, edges) = (take(&mut input)?, take(&mut input)?, take(&mut input)?, take(&mut input)?);
        if !input.is_empty() {
            return Err(invalid("a stored body with bytes past its end"));
        }
        let doc = scx_brep::Document::default();
        let body = scx_record::decode(scx, &doc, scx_record::Limits::DEFAULT).map_err(|e| failed("restore: scx_record", e))?;
        let record = native::decode(record).map_err(|e| failed("restore: record", e))?.solid;
        let faces: Vec<Option<FaceId>> = read_ids(faces)?.into_iter().map(|i| i.map(FaceId::from_raw)).collect();
        let edges: Vec<Option<EdgeId>> = read_ids(edges)?.into_iter().map(|i| i.map(EdgeId::from_raw)).collect();
        if faces.len() != record.faces.len() || edges.len() != record.edges.len() {
            return Err(invalid("a stored body whose maps do not fit its record"));
        }
        if faces.iter().flatten().any(|&f| body.face(f).is_none()) || edges.iter().flatten().any(|&e| body.edge(e).is_none()) {
            return Err(invalid("a stored body whose maps name what it does not have"));
        }
        Ok(ScxBody::indexed(Arc::new(body), record, faces, edges))
    }
}
