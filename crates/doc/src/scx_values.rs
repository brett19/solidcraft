//! SolidCraft's vectors as scx's and back, and the small reads of an scx body the document
//! makes where it walks one.

use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

/// The kernel's converters, by the short names the document uses: scx's point and vector as
/// SolidCraft's (`sp`, `sv`), SolidCraft's as scx's (`xp`, `xv`).
pub(crate) use solidcraft_kernel::scx_values::{of_point3 as sp, of_vector3 as sv, point3 as xp, vector3 as xv};

/// An edge's curve and the interval it runs over, `[start, end]`; `None` for a collapsed edge.
pub(crate) fn edge_curve<'a>(edge: scx_brep::Edge<'a>) -> Option<(&'a scx_curve::Curve, [f64; 2])> {
    match edge.geometry().shape {
        scx_brep::EdgeShape::Curve { ref curve, interval } => Some((curve, [interval.min(), interval.max()])),
        scx_brep::EdgeShape::Collapsed => None,
    }
}

/// An scx body with its faces, edges and vertices numbered as SolidCraft numbers them (their
/// position in id order, as `Body::face_id` and the kernel's `Query` number them).
pub(crate) struct Walk<'a> {
    pub(crate) b: &'a scx_brep::Brep,
    faces: Vec<scx_brep::FaceId>,
    edges: Vec<scx_brep::EdgeId>,
}

impl<'a> Walk<'a> {
    /// `b`, numbered.
    pub(crate) fn new(b: &'a scx_brep::Brep) -> Walk<'a> {
        Walk { b, faces: b.faces().map(|f| f.id()).collect(), edges: b.edges().map(|e| e.id()).collect() }
    }

    /// `body`'s scx body, numbered; `None` for a body with none (a mesh body).
    pub(crate) fn of(body: &'a solidcraft_kernel::Body) -> Option<Walk<'a>> {
        body.scx().ok().map(Walk::new)
    }

    /// The scx body a kernel query reads, numbered.
    pub(crate) fn of_query(q: &solidcraft_kernel::query::Query<'a>) -> Option<Walk<'a>> {
        q.brep().map(Walk::new)
    }

    pub(crate) fn face_count(&self) -> usize {
        self.faces.len()
    }

    /// Face `f`.
    pub(crate) fn face(&self, f: usize) -> Option<scx_brep::Face<'a>> {
        self.b.face(*self.faces.get(f)?)
    }

    /// Edge `e`.
    pub(crate) fn edge(&self, e: usize) -> Option<scx_brep::Edge<'a>> {
        self.b.edge(*self.edges.get(e)?)
    }

    /// Edge `e`'s curve and the interval it runs over; `None` for a collapsed edge.
    pub(crate) fn edge_curve(&self, e: usize) -> Option<(&'a scx_curve::Curve, [f64; 2])> {
        edge_curve(self.edge(e)?)
    }

    pub(crate) fn edge_index(&self, e: scx_brep::EdgeId) -> Option<usize> {
        self.edges.binary_search(&e).ok()
    }

    /// Face `f`'s loops, outer first, each its uses in order as (edge index, whether the loop runs
    /// with the edge). Uses of collapsed edges are left out, and a loop of nothing else (a pole)
    /// is left out whole. `None` past the faces.
    pub(crate) fn loops(&self, f: usize) -> Option<Vec<Vec<(usize, bool)>>> {
        let face = self.face(f)?;
        let mut out = Vec::with_capacity(face.loops().len());
        for l in face.loops() {
            let mut uses = Vec::with_capacity(l.len());
            for u in l.uses() {
                let rec = u.record();
                let Some(e) = self.b.edge(rec.edge) else { return None };
                if matches!(e.geometry().shape, scx_brep::EdgeShape::Collapsed) {
                    continue;
                }
                uses.push((self.edge_index(rec.edge)?, rec.sense == scx_num::frame::Sense::Forward));
            }
            if !uses.is_empty() {
                out.push(uses);
            }
        }
        Some(out)
    }

    /// Which way face `f` faces: `true` when its surface's natural normal points out of the
    /// material (as `Body::face_sense`). `None` past the faces.
    pub(crate) fn face_sense(&self, f: usize) -> Option<bool> {
        let face = self.face(f)?;
        let solid = |s: scx_brep::ShellId| self.b.shell(s).is_some_and(|s| s.region().is_solid());
        let [front, back] = face.record().sides;
        Some(!solid(front) || solid(back))
    }

    /// Face `f`'s loops as [`Walk::loops`] reads them, or [`crate::DocError::Missing`] past the
    /// faces.
    pub(crate) fn face_loops(&self, f: usize) -> crate::Result<Vec<Vec<(usize, bool)>>> {
        self.loops(f).ok_or(crate::DocError::Missing { what: "face", index: f, count: self.face_count() })
    }
}

/// The line from `start` at `t = 0` to `end` at `t = 1`; `None` for ends that make no line.
pub(crate) fn line_through(start: Vec3, end: Vec3) -> Option<scx_curve::Curve> {
    scx_curve::Line::through(xp(start), xp(end)).ok().map(scx_curve::Curve::Line)
}

/// The circle `centre + radius (cos t x + sin t y)` for square unit `x` and `y`; `None` for axes
/// or a radius that make no circle.
pub(crate) fn circle(centre: Vec3, x: Vec3, y: Vec3, radius: f64) -> Option<scx_curve::Curve> {
    use scx_num::frame::{Frame, Sense};
    let frame = Frame::new(xp(centre), xv(x.cross(y)), xv(x))?;
    let circle = scx_curve::Circle::new(frame, scx_num::units::Length::from_mm(radius), Sense::Forward).ok()?;
    Some(scx_curve::Curve::Circle(circle))
}

/// The angle at which the circle `arc` (as `solidcraft_kernel::curves::arc_through` makes it,
/// `t = 0` at its first point) reaches `end`, in `(0, 2π]`; `None` for a curve that is not a
/// circle or a point off its plane's centre.
pub(crate) fn arc_end(arc: &scx_curve::Curve, end: [f64; 3]) -> Option<f64> {
    let scx_curve::Curve::Circle(c) = arc else { return None };
    let f = c.frame();
    let d = scx_num::vector3d::Point3::new(end[0], end[1], end[2]) - f.origin();
    let (x, y) = (d.dot(f.x().as_vec()), d.dot(f.y().as_vec()) * c.sense().sign());
    if x == 0.0 && y == 0.0 {
        return None;
    }
    let t = y.atan2(x).rem_euclid(std::f64::consts::TAU);
    Some(if t == 0.0 { std::f64::consts::TAU } else { t })
}

/// The point of the arc of circle `arc` from angle 0 to `end` nearest the half-line from `origin`
/// along `direction`, within `tol`: its angle and point. Only the arc is searched, never the rest
/// of its circle. `Err` names what scx refused.
pub(crate) fn arc_nearest_ray(arc: &scx_curve::Curve, end: f64, origin: [f64; 3], direction: [f64; 3], tol: f64) -> Result<(f64, [f64; 3], f64), String> {
    let over = scx_num::extent1d::Extent1d::new(0.0, end).ok_or("an arc with no extent")?;
    let o = scx_num::vector3d::Point3::new(origin[0], origin[1], origin[2]);
    let d = scx_num::vector3d::Vec3::new(direction[0], direction[1], direction[2]);
    let ray = scx_curve::Line::new(o, d).map_err(|e| format!("{e:?}"))?;
    let tol = if tol.is_finite() && tol > 0.0 { tol } else { scx_num::consts::ZONE_DEFAULT };
    let mut budget = scx_num::budget::Budget::new(1 << 24);
    let stop = scx_num::budget::Stop::new();
    let r = arc.nearest_to_ray(over, &ray, tol, &mut budget, &stop).map_err(|e| format!("{e:?}"))?;
    Ok((r.at, [r.point.x, r.point.y, r.point.z], r.distance))
}

/// scx's curves of saved sketch pieces, each over its interval; `None` when one has no scx form
/// (an older design's intersection curve, or numbers that make no curve).
pub(crate) fn scx_pieces(pieces: &[solidcraft_sketch::WireCurve]) -> Option<Vec<(scx_curve::Curve, [f64; 2])>> {
    pieces.iter().map(|w| Some((w.curve.to_scx()?, w.interval))).collect()
}

/// The saved form of scx pieces; `None` when one has none (a parabola or a hyperbola).
pub(crate) fn wire_pieces(pieces: &[(scx_curve::Curve, [f64; 2])]) -> Option<Vec<solidcraft_sketch::WireCurve>> {
    pieces.iter().map(|(c, interval)| Some(solidcraft_sketch::WireCurve { curve: solidcraft_sketch::ExactCurve::of_scx(c)?, interval: *interval })).collect()
}

/// The rigid matrix `t` (by columns, translation in `t[3]`, as [`crate::Mat`]) as scx's affine map.
pub(crate) fn affine_of(t: &[[f64; 4]; 4]) -> scx_num::math::Affine {
    let col = |j: usize| scx_num::vector3d::Vec3::new(t[j][0], t[j][1], t[j][2]);
    scx_num::math::Affine::from_axes(col(0), col(1), col(2), scx_num::vector3d::Point3::new(t[3][0], t[3][1], t[3][2]))
}
