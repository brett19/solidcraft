//! Questions about a body that main's router answers as `Body` methods, on scx: many points at once
//! against its faces, what its edges and round walls may reach, a borrowed look at an exact curve or
//! surface, and the image of one edge use in its face's parameters.

use std::sync::Arc;

use scx_brep::{Brep, EdgeShape, Entity, FaceId, FaceSide, UseGeom};
use scx_curve::{Curve, Curve2};
use scx_num::budget::Budget;
use scx_num::extent1d::Extent1d;
use scx_num::extent3d::Extent3d;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use scx_surface::{Aim, Short, Surface};
use scx_tess::MeshTolerance;
use solidcraft_geom::prelude::*;
use solidcraft_geom::{Aabb3, Mesh};
use solidcraft_kernel_api::{UseCurveInfo, UseCurveKind};
use solidcraft_values::Vec3;

use crate::body::{Body, bodyq_error, exact_boxes_separate, work};
use crate::{KernelError, Result};

/// Each edge's faces, each once, and the points of its polyline ([`Body::edge_faces_and_points`]).
pub type EdgeSamples = Vec<(Vec<u32>, Vec<Vec3>)>;

/// The most points asked about under one work allowance, and by one thread at a time.
const PART: usize = 512;
/// The most threads many points are asked about on.
const THREADS: usize = 16;
/// The work of a proof that is only worth little: that one point has no nearer face, or that two
/// bodies are apart ([`Body::apart_by`]).
const LITTLE: u64 = 1 << 18;
/// The share of the body's tolerance a distance is told to where the caller allows less.
const FINEST: f64 = 1e-2;
/// How square to a face (the cosine's shortfall) the way from it to a point is for the face to tell
/// which side the point lies on.
const SQUARE: f64 = 1e-6;

fn p3(v: Vec3) -> Point3 {
    crate::scx::point([v.x, v.y, v.z])
}

fn v3(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// Why a query of one point ends the whole call: a stop, or the work spent.
fn ends_the_call(e: &scx_bodyq::BodyqError) -> bool {
    matches!(e, scx_bodyq::BodyqError::Cancelled | scx_bodyq::BodyqError::Exhausted { .. })
}

/// [`KernelError::Stopped`] once the work over this thread is stopped.
fn unless_stopped(what: &str) -> Result<()> {
    crate::scx::call_stop().check().map_err(|_| KernelError::Stopped(format!("{what} cancelled")))
}

/// `ask` for `points` in parts of [`PART`] on several threads, each with the index of its first
/// point, and the answers in the points' order.
fn in_parts<T: Send>(what: &str, points: &[Vec3], ask: impl Fn(usize, &[Vec3]) -> Result<Vec<T>> + Sync) -> Result<Vec<T>> {
    if points.iter().any(|p| !p.is_finite()) {
        return Err(KernelError::Invalid(format!("{what}: a point is not finite")));
    }
    let parts: Vec<(usize, &[Vec3])> = points.chunks(PART).enumerate().map(|(i, part)| (i * PART, part)).collect();
    let mut out = Vec::with_capacity(points.len());
    for answered in crate::par::map_on_threads(&parts, THREADS, |(from, part)| crate::guard(what, || ask(*from, part))) {
        out.extend(answered.unwrap_or_else(|| Err(KernelError::Internal(format!("{what}: a worker failed"))))?);
    }
    Ok(out)
}

/// The place on a body nearest a point, and the face it is on (`None` where an edge or a vertex
/// alone was told).
struct NearPlace {
    at: Point3,
    face: Option<FaceId>,
}

/// The place of `body` nearest `p`, no more than `slack` farther than the nearest there is, proved:
/// scx's own nearest where that is the least, else one found by its contact search of a stretch of
/// `slack` round `p`. `None` where neither proves it.
fn nearest_proved(body: &Brep, near: &scx_bodyq::Nearest, p: Point3, slack: f64) -> Result<Option<NearPlace>> {
    let found = NearPlace { at: near.point, face: if let Entity::Face(f) = near.member { Some(f) } else { None } };
    if near.exact {
        return Ok(Some(found));
    }
    let half = XVec3::new(0.25 * slack, 0.0, 0.0);
    let reach = near.distance.mm() + slack;
    let corner = XVec3::new(reach, reach, reach);
    let (Ok(line), Some(over), Some(around)) =
        (scx_curve::Line::through(p - half, p + half), Extent1d::new(0.0, 1.0), Extent3d::spanning(p - corner, p + corner))
    else {
        return Ok(None);
    };
    let faces: Vec<FaceId> = body.faces_meeting(around).map(|f| f.id()).collect();
    let (mut budget, stop) = (Budget::new(LITTLE), crate::scx::call_stop());
    let gap = match scx_bodyq::curve_contact(&Curve::Line(line), over, body, &faces, &[], Aim::Width(0.5 * slack), &mut budget, &stop) {
        Ok(gap) => gap,
        Err(scx_bodyq::ContactError::Short { why: Short::Stopped, .. }) => return Err(KernelError::Stopped("the nearest face cancelled".into())),
        Err(scx_bodyq::ContactError::Short { reached, .. }) => reached,
        Err(scx_bodyq::ContactError::Query(_)) => return Ok(None),
    };
    // The point is on the stretch, so the body is no nearer it than the stretch.
    let proved = |q: Point3| q.distance(p) - gap.gap.lower() <= slack;
    if proved(found.at) {
        return Ok(Some(found));
    }
    Ok(gap
        .witness
        .map(|w| w.on_body)
        .filter(|foot| proved(foot.point))
        .map(|foot| NearPlace { at: foot.point, face: if let Entity::Face(f) = foot.entity { Some(f) } else { None } }))
}

/// Whether `p` lies in the material, as the face it is nearest tells it: by the side of the face `p`
/// is square off. `None` on the face, off an edge, and for a face with material on both sides or on
/// neither.
fn side_told(body: &Brep, near: &NearPlace, p: Point3, budget: &mut Budget, stop: &crate::scx::CallStop) -> Result<Option<bool>> {
    let Some(face) = near.face.and_then(|f| body.face(f)) else { return Ok(None) };
    let solid = |side| face.shell(side).region().is_solid();
    if solid(FaceSide::Front) == solid(FaceSide::Back) {
        return Ok(None);
    }
    let off = p - near.at;
    let far = off.length();
    if far <= body.resolution().zone().mm() {
        return Ok(None);
    }
    match scx_bodyq::face_normal_at(body, face.id(), near.at, budget, stop) {
        Ok(Some(n)) => {
            let along = off.dot(n) / far;
            Ok((along.abs() >= 1.0 - SQUARE).then_some(along < 0.0))
        }
        Err(e) if ends_the_call(&e) => Err(bodyq_error("the nearest face's side", e)),
        Ok(None) | Err(_) => Ok(None),
    }
}

/// The image of use `use_index` of loop `loop_index` of `face`, and its edge's interval. The uses are
/// counted as the body's topology counts them, which leaves out an edge collapsed to a point.
fn use_image(body: &Brep, face: FaceId, loop_index: usize, use_index: usize) -> Option<(&Curve2, Extent1d, Extent1d)> {
    let uses = body.face(face)?.loops().nth(loop_index)?;
    let (found, edge_interval) = uses
        .uses()
        .filter_map(|u| match u.edge().shape() {
            EdgeShape::Curve { interval, .. } => Some((u, *interval)),
            EdgeShape::Collapsed => None,
        })
        .nth(use_index)?;
    match found.geom() {
        UseGeom::Pcurve { curve, interval } => Some((curve, *interval, edge_interval)),
        UseGeom::Point(_) => None,
    }
}

/// [`Body::use_curve_info`] of a face by its id.
pub(crate) fn use_curve_info(body: &Brep, face: FaceId, loop_index: usize, use_index: usize) -> Option<UseCurveInfo> {
    let (curve, interval, edge) = use_image(body, face, loop_index, use_index)?;
    let kind = match curve {
        Curve2::Line(_) => UseCurveKind::Line,
        Curve2::Nurbs(c) => UseCurveKind::Spline { knots: c.knots().len(), controls: c.points().len(), rational: c.is_rational() },
        _ => UseCurveKind::Other,
    };
    Some(UseCurveInfo { kind, edge_interval: [edge.min(), edge.max()], interval: Some([interval.min(), interval.max()]) })
}

/// [`Body::use_curve_uv`] of a face by its id.
pub(crate) fn use_curve_uv(body: &Brep, face: FaceId, loop_index: usize, use_index: usize, parameter: f64) -> Option<[f64; 2]> {
    let (curve, interval, _) = use_image(body, face, loop_index, use_index)?;
    if !(parameter >= interval.min() && parameter <= interval.max()) {
        return None;
    }
    let uv = curve.point(parameter);
    (uv.x.is_finite() && uv.y.is_finite()).then_some([uv.x, uv.y])
}

impl Body {
    /// The distance from each of `points` to the nearest face, at most `slack` more than the exact
    /// least (or a hundredth of the body's tolerance, where `slack` is less), and whether the point
    /// lies in the material where that face tells it; `None` where the nearest face is not known. For
    /// the many points of another body's surface ([`Body::area_samples`]), wherever they lie. In parts
    /// on several threads; the parts depend on the points alone, never on the threads. Stops with the
    /// work over this thread.
    ///
    /// # Errors
    /// [`KernelError::Invalid`] for a mesh body, a point or `slack` that is not finite or a `slack`
    /// below zero; [`KernelError::Stopped`] for a stop; the work allowed spent.
    pub fn surface_distances(&self, points: &[Vec3], slack: f64) -> Result<Vec<Option<(f64, Option<bool>)>>> {
        const WHAT: &str = "surface distances";
        if !(slack.is_finite() && slack >= 0.0) {
            return Err(KernelError::Invalid(format!("{WHAT}: the slack is not a length")));
        }
        self.require_brep(WHAT)?;
        let body = self.scx()?;
        let slack = slack.max(FINEST * self.tolerance());
        let faces: Vec<FaceId> = body.faces().map(|f| f.id()).collect();
        in_parts(WHAT, points, |_, part| {
            let (mut budget, stop) = work();
            let at: Vec<Point3> = part.iter().map(|p| p3(*p)).collect();
            let found = scx_bodyq::closest_to_points(body, &faces, &at, &mut budget, &stop).map_err(|e| bodyq_error(WHAT, e))?;
            at.iter()
                .zip(found)
                .map(|(p, near)| {
                    let Ok(Some(near)) = near else { return Ok(None) };
                    let Some(near) = nearest_proved(body, &near, *p, slack)? else { return Ok(None) };
                    Ok(Some((near.at.distance(*p), side_told(body, &near, *p, &mut budget, &stop)?)))
                })
                .collect()
        })
    }

    /// Whether each of `points` lies in the material, `None` for one scx cannot tell (on a face, say),
    /// where `clear` holds for each a distance no face is nearer than: a point nearer than that to the
    /// one before it shares its answer. For the many points of another body's surface, in parts as
    /// [`Body::surface_distances`].
    ///
    /// # Errors
    /// [`KernelError::Invalid`] for a mesh body, a point that is not finite or a `clear` that does not
    /// hold a distance for each; [`KernelError::Stopped`] for a stop; the work allowed spent.
    pub fn material_at_points(&self, points: &[Vec3], clear: &[f64]) -> Result<Vec<Option<bool>>> {
        const WHAT: &str = "material at points";
        if clear.len() != points.len() {
            return Err(KernelError::Invalid(format!("{WHAT}: not a clear distance for each point")));
        }
        self.require_brep(WHAT)?;
        let body = self.scx()?;
        in_parts(WHAT, points, |from, part| {
            let mut out = Vec::with_capacity(part.len());
            // The last point classified, how far round it is clear of faces, and its answer.
            let mut last: Option<(Vec3, f64, Option<bool>)> = None;
            for (p, clear) in part.iter().zip(clear.iter().skip(from)) {
                if let Some((q, free, told)) = last
                    && told.is_some()
                    && p.dist(q) < free
                {
                    out.push(told);
                    continue;
                }
                let (mut budget, stop) = work();
                let class = scx_bodyq::classify_point(body, p3(*p), &mut budget, &stop);
                let told = scx_bodyq::classified_material(body, class).map_err(|e| bodyq_error(WHAT, e))?;
                last = Some((*p, *clear, told));
                out.push(told);
            }
            Ok(out)
        })
    }

    /// Whether the two exact bodies are proved further apart than `reach`, neither holding the other,
    /// where that is worth asking: their boxes show it, or one has a spline face (the faces whose
    /// closest points cost most) and a little work proves it. `false` otherwise.
    ///
    /// # Errors
    /// Those of [`Body::meets`], and a `reach` not finite and positive.
    pub fn apart_by(&self, other: &Body, reach: f64) -> Result<bool> {
        const WHAT: &str = "contact test";
        if !(reach.is_finite() && reach > 0.0) {
            return Err(KernelError::Invalid("the reach is finite and positive".into()));
        }
        self.require_brep(WHAT)?;
        other.require_brep(WHAT)?;
        if exact_boxes_separate(self, other, reach, 0.0) {
            return Ok(true);
        }
        let (a, b) = (self.scx()?, other.scx()?);
        let spline = |body: &Brep| body.faces().any(|f| matches!(f.surface(), Surface::Nurbs(_) | Surface::Procedural(_)));
        if !spline(a) && !spline(b) {
            return Ok(false);
        }
        let (mut budget, stop) = (Budget::new(LITTLE), crate::scx::call_stop());
        match crate::guard(WHAT, || Ok(scx_bodyq::contact(a, b, Aim::near(reach), &mut budget, &stop)))? {
            Ok(found) => Ok(found.meets(reach) == Some(false)),
            Err(scx_bodyq::ContactError::Short { why: Short::Stopped, .. }) => Err(KernelError::Stopped(format!("{WHAT} cancelled"))),
            Err(scx_bodyq::ContactError::Short { .. }) => Ok(false),
            Err(scx_bodyq::ContactError::Query(e)) => Err(bodyq_error(WHAT, e)),
        }
    }

    /// For each of `points`, in order, the faces within `reach` of it by the exact distance to the
    /// trimmed face, in face order: [`Body::faces_within`] for many points at once. Only the faces
    /// `among` are looked at, and of those only the ones whose box comes within reach.
    ///
    /// # Errors
    /// For a mesh body, a point or reach that is not finite, and when a distance can't be measured.
    pub fn faces_within_each(&self, points: &[Vec3], among: &[usize], reach: f64) -> Result<Vec<Vec<usize>>> {
        const WHAT: &str = "faces near points";
        self.require_brep(WHAT)?;
        if !reach.is_finite() {
            return Err(KernelError::Invalid(format!("{WHAT}: the reach is not finite")));
        }
        let body = self.scx()?;
        let mut wanted = vec![false; self.face_count()];
        for face in among {
            if let Some(slot) = wanted.get_mut(*face) {
                *slot = true;
            }
        }
        let corner = XVec3::new(reach.abs(), reach.abs(), reach.abs());
        in_parts(WHAT, points, |_, part| {
            part.iter()
                .map(|p| {
                    let p = p3(*p);
                    let around = Extent3d::spanning(p - corner, p + corner)
                        .ok_or_else(|| KernelError::Invalid(format!("{WHAT}: the point and reach must be finite")))?;
                    let (mut budget, stop) = work();
                    let mut found = Vec::new();
                    for face in body.faces_meeting(around) {
                        let Some(index) = self.face_index(face.id()).filter(|i| wanted.get(*i) == Some(&true)) else { continue };
                        let near = scx_bodyq::closest_to_point(body, &[face.id()], &[], p, &mut budget, &stop).map_err(|e| bodyq_error(WHAT, e))?;
                        if near.is_some_and(|n| n.distance.mm() <= reach) {
                            found.push(index);
                        }
                    }
                    found.sort_unstable();
                    Ok(found)
                })
                .collect()
        })
    }

    /// Every edge within `reach` of `p`, by its exact distance to the edge's own curve between its
    /// ends, in edge order: the seam a round face closes along is one of them. A point on a vertex
    /// is within reach of each edge that ends there. None for a mesh body, which has no edges, and
    /// for a point that is not finite. An edge is ruled out by the box that holds its curve, never by
    /// points along it.
    ///
    /// # Errors
    /// scx's refusal to measure an edge that can be within reach, or its stop.
    pub fn edges_within(&self, p: Vec3, reach: f64) -> Result<Vec<(usize, f64)>> {
        const WHAT: &str = "edges near a point";
        if self.is_mesh() || !p.is_finite() {
            return Ok(Vec::new());
        }
        let body = self.scx()?;
        let (mut budget, stop) = work();
        let mut near = Vec::new();
        for edge in 0..self.edge_count() {
            let id = self.edge_id(edge)?;
            let clear = body.edge(id).and_then(|e| e.bounding_box()).is_some_and(|b| {
                let (lo, hi) = (b.min(), b.max());
                Aabb3 { min: v3(lo), max: v3(hi) }.distance_to(p) > reach
            });
            if clear {
                continue;
            }
            let found = scx_bodyq::closest_to_point(body, &[], &[id], p3(p), &mut budget, &stop).map_err(|e| bodyq_error(WHAT, e))?;
            near.extend(found.map(|n| (edge, n.distance.mm())).filter(|(_, off)| *off <= reach));
        }
        Ok(near)
    }

    /// For each of `faces`, a point inside it ([`Body::point_inside_face`]) with the face's outward
    /// normal there ([`Body::face_normal_at`]); `None` for a face without one of the two.
    ///
    /// # Errors
    /// A face the body does not have, and a stop.
    pub fn points_inside_faces(&self, faces: &[usize]) -> Result<Vec<Option<(Vec3, Vec3)>>> {
        const WHAT: &str = "points inside the faces";
        if !self.is_mesh()
            && let Some(past) = faces.iter().find(|f| **f >= self.face_count())
        {
            return Err(KernelError::Invalid(format!("{WHAT}: no face {past}")));
        }
        let one = |face: usize| self.point_inside_face(face).and_then(|p| Ok(self.face_normal_at(face, p)?.map(|n| (p, n))));
        faces
            .iter()
            .map(|&face| {
                unless_stopped(WHAT)?;
                match one(face) {
                    Err(e @ KernelError::Stopped(_)) => Err(e),
                    other => Ok(other.ok().flatten()),
                }
            })
            .collect()
    }

    /// The point of each pair's face nearest the pair's point with the face's outward unit normal
    /// there, in order. No normal where the face has none. `None` for a pair scx finds no point for.
    ///
    /// # Errors
    /// [`KernelError::Invalid`] for a mesh body, a face the body does not have or a point that is not
    /// finite; [`KernelError::Stopped`] when the work over this thread stops.
    pub fn closest_on_faces_with_normals(&self, pairs: &[(usize, Vec3)]) -> Result<Vec<Option<(Vec3, Option<Vec3>)>>> {
        const WHAT: &str = "closest on faces";
        self.require_brep(WHAT)?;
        let body = self.scx()?;
        pairs
            .iter()
            .map(|&(face, p)| {
                let id = self.face_id(face)?;
                if !p.is_finite() {
                    return Err(KernelError::Invalid(format!("{WHAT}: a point is not finite")));
                }
                let (mut budget, stop) = work();
                let near = match scx_bodyq::closest_to_point(body, &[id], &[], p3(p), &mut budget, &stop) {
                    Ok(Some(near)) => near,
                    Err(e @ scx_bodyq::BodyqError::Cancelled) => return Err(bodyq_error(WHAT, e)),
                    Ok(None) | Err(_) => return Ok(None),
                };
                let at = v3(near.point);
                match self.face_normal_at(face, at) {
                    Err(e @ KernelError::Stopped(_)) => Err(e),
                    normal => Ok(Some((at, normal.ok().flatten()))),
                }
            })
            .collect()
    }

    /// Whether a circular edge of the body, or the centre of one, may lie within `reach` of `p`, as
    /// [`crate::circle_edge_at`] measures them: `false` only when none does. An arc's own box does not
    /// hold its centre, so that is asked for on its own. `true` for a mesh body and where no box is
    /// known.
    #[must_use]
    pub fn circle_edges_may_reach(&self, p: Vec3, reach: f64) -> bool {
        // The rounding of a distance at these coordinates, and the tolerance a centre is known to.
        let margin = self.tolerance() + 1e-12 * p.len();
        self.edges_may_reach(p, reach)
            || (0..self.edge_count()).any(|e| {
                crate::edge_circle(self, e).is_some_and(|c| {
                    let far = c.center.dist(p);
                    !far.is_finite() || far <= reach + margin
                })
            })
    }

    /// Whether a cylindrical wall of the body may lie within `reach` of `p`: `false` only when none
    /// does. Each straight line of such a wall ends on its face's edges, so the wall is in the box that
    /// holds them, each grown by its accuracy. `true` where no box is known.
    #[must_use]
    pub fn cylinder_walls_may_reach(&self, p: Vec3, reach: f64) -> bool {
        self.edges_may_reach(p, reach + self.tolerance())
    }

    /// How many corners face `face` has, where face `other_face` of `other` has as many and each corner
    /// of this one lies within `tol` of one of that one's, and the other way
    /// ([`solidcraft_math::close_points::each_within`]): the two faces stand on the same points, however
    /// their surfaces run between them. A corner is an end of one of the face's own edges. `None` where
    /// the corners differ, for a face past either body's faces, and where a corner has no point.
    #[must_use]
    pub fn face_corners_match(&self, face: usize, other: &Body, other_face: usize, tol: f64) -> Option<usize> {
        let (here, there) = (self.face_corners(face)?, other.face_corners(other_face)?);
        solidcraft_math::close_points::each_within(&here, &there, tol).then_some(here.len())
    }

    /// The points of the ends of face `face`'s own edges, each once, in vertex order.
    fn face_corners(&self, face: usize) -> Option<Vec<Vec3>> {
        let topology = self.topology();
        let mut ends = std::collections::BTreeSet::new();
        for (edge, _) in topology.face_edge_loops(face)?.into_iter().flatten() {
            ends.extend(topology.edge_vertices(edge as usize)?);
        }
        ends.into_iter().map(|v| self.vertex_point(v as usize)).collect()
    }

    /// The same samples as [`Body::edge_faces_and_points`], for a read that can be cancelled and is held
    /// to `left` points in all, at least one counted for each edge. `None` past either, and for a mesh
    /// body: never a part of the samples.
    pub fn bounded_edge_faces_and_points(&self, mut left: usize, cancelled: impl Fn() -> bool) -> Option<Arc<EdgeSamples>> {
        if cancelled() || self.is_mesh() || self.edge_count() > left {
            return None;
        }
        let ids = self.ids()?;
        let chord = self.edge_faces_chord();
        let topology = self.topology();
        let sampler = self.edge_sampler(chord);
        let mut out = Vec::with_capacity(ids.edges.len());
        for (i, &e) in ids.edges.iter().enumerate() {
            if cancelled() {
                return None;
            }
            let points = self.edge_points_by(e, chord, sampler.as_ref()).ok()?;
            left = left.checked_sub(points.len().max(1))?;
            out.push((topology.edge_faces(i).into_iter().filter_map(|f| u32::try_from(f).ok()).collect(), points));
        }
        Some(Arc::new(out))
    }

    /// Look at edge `edge`'s exact curve and interval ([`Body::edge_exact`]) without copying it, so that
    /// a caller can bound its work before it copies any. The second curve is main's parameter form: scx
    /// has one curve, so always `None`. `None` past the edges or for an edge collapsed to a point.
    pub fn with_edge_exact<T>(&self, edge: usize, read: impl FnOnce(&Curve, Option<&Curve>, [f64; 2]) -> T) -> Option<T> {
        match self.scx().ok()?.edge(self.edge_id(edge).ok()?)?.shape() {
            EdgeShape::Curve { curve, interval } => Some(read(curve, None, [interval.min(), interval.max()])),
            EdgeShape::Collapsed => None,
        }
    }

    /// Look at face `face`'s exact surface ([`Body::face_exact`]) without copying it. The second surface
    /// is main's parameter form: always `None`. `None` past the faces.
    pub fn with_face_exact<T>(&self, face: usize, read: impl FnOnce(&Surface, Option<&Surface>) -> T) -> Option<T> {
        Some(read(self.scx().ok()?.face(self.face_id(face).ok()?)?.surface(), None))
    }

    /// The curve of one edge use in its face's parameters: its kind, its size and its interval, by face,
    /// loop and position in [`crate::topology::BodyTopology::face_loops`]. `None` past any of them.
    #[must_use]
    pub fn use_curve_info(&self, face: usize, loop_index: usize, use_index: usize) -> Option<UseCurveInfo> {
        use_curve_info(self.scx().ok()?, self.face_id(face).ok()?, loop_index, use_index)
    }

    /// Where the edge's parameter `parameter` lies in the face's parameters, by the same use as
    /// [`Body::use_curve_info`], whichever way the loop runs along it: on this use's own side of a seam.
    /// `None` outside the use's interval.
    #[must_use]
    pub fn use_curve_uv(&self, face: usize, loop_index: usize, use_index: usize, parameter: f64) -> Option<[f64; 2]> {
        use_curve_uv(self.scx().ok()?, self.face_id(face).ok()?, loop_index, use_index, parameter)
    }

    /// [`Body::mesh_plan_and_mesh`] to `finer` where the body comes near the box `within`, for a view
    /// close up on a part of it, and to `t` elsewhere; never kept. scx plans a body to one tolerance, so
    /// the whole body is made to `finer` when its box meets `within`, and to `t` when it doesn't.
    ///
    /// # Errors
    /// As [`Body::mesh_plan_and_mesh`].
    pub fn mesh_plan_and_mesh_finer_in(&self, t: &MeshTolerance, finer: &MeshTolerance, within: &Aabb3) -> Result<(Arc<scx_tess::TessPlan>, Mesh)> {
        let clear = self.exact_bounds().is_ok_and(|b| !b.meets(within));
        self.mesh_plan_and_mesh(if clear { t } else { finer })
    }

    /// `query`'s answer, asked only of a body with exact faces.
    ///
    /// # Errors
    /// [`KernelError::Invalid`] for a mesh body; the body's own error where scx has none of it; `query`'s.
    pub fn brep_query<T>(&self, what: &str, query: impl FnOnce() -> Result<T>) -> Result<T> {
        self.require_brep(what)?;
        self.scx()?;
        crate::guard(what, query)
    }
}

#[cfg(test)]
#[path = "body_questions_tests.rs"]
mod tests;
