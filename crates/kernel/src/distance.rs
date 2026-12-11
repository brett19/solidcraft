//! The minimum distance between two bodies, on their exact faces and edges.
//!
//! The display meshes find where the bodies come nearest and prune pairs that are far apart:
//! the meshes lie within their chord tolerance of the faces, so a mesh distance bounds the exact
//! one from both sides. The answer itself comes from the exact geometry. Near the nearest mesh
//! points, each body offers the face there and the edges of that face that pass close by; the
//! points are moved in turn to the nearest point of one feature from the other (alternating
//! projection) until they settle, on surfaces by scx's point inversion and on edges by
//! `scx_bodyq::closest_to_point`. A point that settles off its face (past the face's boundary)
//! is dropped: the face's edges, offered too, then carry the minimum. The named measurements
//! ([`edges_closest`] and the rest) are scx_bodyq's contact searches.

use solidcraft_geom::prelude::*;
use std::collections::HashMap;
use std::sync::OnceLock;

use scx_brep::{Brep, EdgeId, EdgeShape, FaceId};
use scx_num::budget::Budget;
use scx_num::extent1d::Extent1d;
use scx_num::vector2d::Point2;
use scx_num::vector3d::Point3;
use solidcraft_geom::mesh_distance::{MeshClosest, TriangleSet};
use solidcraft_geom::{Aabb3, Mesh};
use solidcraft_values::Vec3;

use crate::body::{Body, PointClass};
use crate::{KernelError, Result, guard};

/// Work for one scx query.
const WORK: u64 = 1 << 28;

fn p3(v: Vec3) -> Point3 {
    crate::scx::point([v.x, v.y, v.z])
}

fn v3(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// The minimum distance between two bodies and the points where it is reached.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDistance {
    pub distance: f64,
    /// On the first body.
    pub from: Vec3,
    /// On the second body.
    pub to: Vec3,
    /// Measured on the exact faces and edges (false: on the meshes, for a mesh body or where the
    /// exact geometry gave no answer).
    pub exact: bool,
}

/// A body made ready for distance queries: its mesh's triangles under a hierarchy, and its faces
/// and edges initialized lazily as individual exact queries need them. Share one between the
/// queries that involve its body.
pub struct DistanceShape<'a> {
    body: &'a Body,
    mesh: &'a Mesh,
    /// Optional column-major rigid transform mapping `mesh` into `body`'s world frame (`None`:
    /// identity), so placed occurrences share one definition mesh without cloning it.
    mesh_transform: Option<[[f64; 4]; 4]>,
    set: TriangleSet,
    chord: f64,
    /// The body's scx ids in its face and edge order, read once an exact query runs.
    ids: OnceLock<Option<(Vec<FaceId>, Vec<EdgeId>)>>,
}

/// Most face pairs near the nearest mesh points whose exact distance is worked out.
const MAX_FACE_PAIRS: usize = 128;
/// Most projection rounds for one pair of features.
const MAX_ROUNDS: usize = 400;

/// Column-major 4x4 affine point transform.
fn apply_point(m: &[[f64; 4]; 4], p: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * p.x + m[1][0] * p.y + m[2][0] * p.z + m[3][0],
        m[0][1] * p.x + m[1][1] * p.y + m[2][1] * p.z + m[3][1],
        m[0][2] * p.x + m[1][2] * p.y + m[2][2] * p.z + m[3][2],
    )
}

impl<'a> DistanceShape<'a> {
    /// `mesh` is `body`'s mesh, within `chord` (mm) of its faces.
    pub fn new(body: &'a Body, mesh: &'a Mesh, chord: f64) -> DistanceShape<'a> {
        Self::with_triangle_set(body, mesh, None, TriangleSet::new(mesh), chord)
    }

    /// Creates a [`DistanceShape`] from a prebuilt [`TriangleSet`] (for example one built fallibly
    /// in world coordinates from a shared definition mesh and rigid placement `mesh_transform`).
    /// Does not read the body's B-rep until an exact face or edge query runs.
    pub fn with_triangle_set(
        body: &'a Body,
        mesh: &'a Mesh,
        mesh_transform: Option<[[f64; 4]; 4]>,
        set: TriangleSet,
        chord: f64,
    ) -> DistanceShape<'a> {
        let chord = if chord.is_finite() && chord > 0.0 { chord } else { 0.0 };
        DistanceShape { body, mesh, mesh_transform, set, chord, ids: OnceLock::new() }
    }

    /// The box around the body: its mesh's, grown by the chord tolerance.
    pub fn bounds(&self) -> Aabb3 {
        self.set.bounds().inflated(self.chord)
    }

    /// The uninflated box around the mesh's finite triangles in world space.
    pub fn mesh_bounds(&self) -> Aabb3 {
        self.set.bounds()
    }

    /// Rough heap footprint of this shape's triangle hierarchy and id tables in bytes.
    pub fn estimated_bytes(&self) -> usize {
        let ids = self.ids.get().and_then(Option::as_ref).map_or(0, |(f, e)| {
            f.capacity().saturating_mul(std::mem::size_of::<FaceId>()).saturating_add(e.capacity().saturating_mul(std::mem::size_of::<EdgeId>()))
        });
        self.set.estimated_bytes().saturating_add(ids)
    }

    /// How far the mesh may lie from the faces (mm).
    pub fn chord(&self) -> f64 {
        self.chord
    }

    /// The nearest points of the two meshes, if they come within `limit`.
    pub fn mesh_closest(&self, other: &DistanceShape, limit: f64) -> Option<MeshClosest> {
        self.set.closest(&other.set, limit)
    }

    fn brep(&self) -> Option<&Brep> {
        self.body.scx().ok()
    }

    fn face_id(&self, face: usize) -> Option<FaceId> {
        self.ids.get_or_init(|| self.body.ids().map(|ids| (ids.faces.clone(), ids.edges.clone()))).as_ref()?.0.get(face).copied()
    }

    fn edge_id(&self, edge: usize) -> Option<EdgeId> {
        self.ids.get_or_init(|| self.body.ids().map(|ids| (ids.faces.clone(), ids.edges.clone()))).as_ref()?.1.get(edge).copied()
    }

    /// A projected point belongs to a face only when its distance to the trimmed face is
    /// within rounding tolerance. The kernel query respects the outer loop and every hole;
    /// nearby display triangles cannot establish membership at a concave corner.
    fn on_face(&self, face: u32, p: Vec3) -> Result<bool> {
        let unavailable = || KernelError::Failed("body distance: exact face query unavailable".into());
        let brep = self.brep().ok_or_else(unavailable)?;
        let id = self.face_id(face as usize).ok_or_else(unavailable)?;
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        let near = scx_bodyq::closest_to_point(brep, &[id], &[], p3(p), &mut budget, &stop)
            .map_err(|e| KernelError::Failed(format!("body distance: trimmed face: {e}")))?;
        let tiny = (1e-9 * self.body.size().max(1.0)).max(self.body.tolerance());
        Ok(near.is_some_and(|n| n.distance.mm() <= tiny))
    }

    /// The features near mesh point `p` on face `face`: the face, and its edges within twice the chord.
    fn features(&self, face: u32, p: Vec3) -> Vec<Feature> {
        let mut out = vec![Feature::Face(face as usize)];
        let reach = 2.0 * self.chord + 1e-9 * self.body.size().max(1.0);
        let edge_count = self.body.edge_count();
        let pt = |v: Vec3| match self.mesh_transform {
            Some(m) => apply_point(&m, v),
            None => v,
        };
        for e in self.mesh.face_edges(face) {
            let Some(line) = self.mesh.edges.get(e) else { continue };
            let near = match line.as_slice() {
                [one] => pt(*one).dist(p),
                _ => line.windows(2).map(|w| p.dist_to_segment(pt(w[0]), pt(w[1]))).fold(f64::INFINITY, f64::min),
            };
            if near <= reach && e < edge_count {
                out.push(Feature::Edge(e));
            }
        }
        out
    }

    /// The point of `f` nearest `p`, with the parameter hint for the next call: a face's
    /// surface's foot (untrimmed), an edge's nearest point over its interval.
    fn project(&self, f: Feature, p: Vec3, hint: &mut Hint) -> Option<Vec3> {
        let brep = self.brep()?;
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        match f {
            Feature::Face(i) => {
                let face = brep.face(self.face_id(i)?)?;
                let foot = face.surface().invert(p3(p), hint.uv, None, &mut budget, &stop).ok()?.into_foot();
                hint.uv = Some(foot.at);
                let q = v3(foot.point);
                q.is_finite().then_some(q)
            }
            Feature::Edge(i) => {
                let near = scx_bodyq::closest_to_point(brep, &[], &[self.edge_id(i)?], p3(p), &mut budget, &stop).ok()??;
                let q = v3(near.point);
                q.is_finite().then_some(q)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Feature {
    Face(usize),
    Edge(usize),
}

#[derive(Clone, Copy, Default)]
struct Hint {
    uv: Option<Point2>,
}

/// Settle a pair of points on features `fa` of `a` and `fb` of `b`, starting from `pb` on `b`.
fn settle(a: &DistanceShape, fa: Feature, b: &DistanceShape, fb: Feature, pb: Vec3) -> Option<(f64, Vec3, Vec3)> {
    let (mut ha, mut hb) = (Hint::default(), Hint::default());
    let scale = a.body.size().max(b.body.size()).max(pb.len()).max(1.0);
    let mut q = b.project(fb, pb, &mut hb)?;
    let mut p = a.project(fa, q, &mut ha)?;
    for _ in 0..MAX_ROUNDS {
        let q2 = b.project(fb, p, &mut hb)?;
        let p2 = a.project(fa, q2, &mut ha)?;
        let moved = p2.dist(p).max(q2.dist(q));
        p = p2;
        q = q2;
        if moved <= 1e-12 * scale {
            break;
        }
    }
    let d = p.dist(q);
    d.is_finite().then_some((d, p, q))
}

/// The minimum distance between the bodies of `a` and `b`, when it may be within `limit` (mm;
/// `f64::INFINITY` for any): `None` when the meshes show it is not. Overlapping bodies are not
/// told apart from touching ones here (both give 0 or the distance between their surfaces):
/// an intersection says whether they share volume.
pub fn body_distance(a: &DistanceShape, b: &DistanceShape, limit: f64) -> Result<Option<BodyDistance>> {
    let slack = 2.0 * (a.chord + b.chord);
    let Some(m) = a.mesh_closest(b, if limit.is_finite() { limit + slack } else { f64::INFINITY }) else { return Ok(None) };
    let mesh = BodyDistance { distance: m.distance, from: m.a, to: m.b, exact: false };
    if a.body.is_mesh() || b.body.is_mesh() {
        return Ok(Some(mesh));
    }
    // The face pairs near the nearest mesh points, each with its nearest triangle pair.
    let mut seeds: HashMap<(u32, u32), MeshClosest> = HashMap::new();
    a.set.within(&b.set, m.distance + slack, |c| {
        let (Some(fa), Some(fb)) = (a.set.face(c.tri_a), b.set.face(c.tri_b)) else { return };
        let e = seeds.entry((fa, fb)).or_insert(c);
        if c.distance < e.distance {
            *e = c;
        }
    });
    let mut seeds: Vec<((u32, u32), MeshClosest)> = seeds.into_iter().collect();
    seeds.sort_by(|x, y| x.1.distance.total_cmp(&y.1.distance).then(x.0.cmp(&y.0)));
    seeds.truncate(MAX_FACE_PAIRS);
    let contact_tol = 1e-12 * a.body.size().max(b.body.size()).max(1.0);
    let best = guard("body distance", || {
        let mut best: Option<BodyDistance> = None;
        let mut tried = std::collections::HashSet::new();
        'search: for ((fa, fb), c) in &seeds {
            for xa in a.features(*fa, c.a) {
                for xb in b.features(*fb, c.b) {
                    if !tried.insert((xa, xb)) {
                        continue;
                    }
                    let Some((d, p, q)) = settle(a, xa, b, xb, c.b) else { continue };
                    let holds = |s: &DistanceShape, f: Feature, x: Vec3| match f {
                        Feature::Face(i) => s.on_face(i as u32, x),
                        Feature::Edge(_) => Ok(true),
                    };
                    if holds(a, xa, p)? && holds(b, xb, q)? && best.is_none_or(|bd| d < bd.distance) {
                        best = Some(BodyDistance { distance: d, from: p, to: q, exact: true });
                        if d <= contact_tol {
                            break 'search;
                        }
                    }
                }
            }
        }
        Ok(best)
    })?;
    // The exact minimum lies within the chords of the mesh's; an answer outside that went astray.
    let chords = a.chord + b.chord + 1e-9 * a.body.size().max(b.body.size()).max(1.0);
    Ok(Some(match best {
        Some(e) if e.distance <= m.distance + chords && e.distance >= m.distance - chords => e,
        _ => mesh,
    }))
}

/// The faces of `body` (indices in its face order) that can hold a point within `reach` (mm) of
/// `other`: those whose certified boxes meet the region where the two bodies' certified boxes,
/// each grown by `reach`, overlap. In id order; empty where the boxes are farther apart than
/// `reach`. `None` (take every face) for a mesh body, a body the kernel can't take or box, or a
/// `reach` that is not finite and non-negative.
///
/// Nothing within `reach` is missed: scx's body box holds every face, edge and vertex grown by
/// its accuracy, and a face's box holds the face and its rim, so for points `p` of `body` and `q`
/// of `other` with `|p - q| <= reach`, `p` lies in `body`'s box and in `other`'s grown by `reach`,
/// so in the region; and `Brep::faces_meeting` gives every face with a point within the
/// resolution of the region (and every face with no box), the face holding `p` among them.
pub fn faces_near(body: &Body, other: &Body, reach: f64) -> Result<Option<Vec<usize>>> {
    if body.is_mesh() || other.is_mesh() || !(reach.is_finite() && reach >= 0.0) {
        return Ok(None);
    }
    let (Ok(a), Ok(b)) = (body.scx(), other.scx()) else { return Ok(None) };
    let (Some(box_a), Some(box_b)) = (a.bounding_box(), b.bounding_box()) else { return Ok(None) };
    let (Some(grown_a), Some(grown_b)) = (box_a.expanded(reach), box_b.expanded(reach)) else { return Ok(None) };
    let Some(region) = grown_a.intersect(grown_b) else { return Ok(Some(Vec::new())) };
    let Some(ids) = body.ids() else { return Ok(None) };
    let mut faces = Vec::new();
    for face in a.faces_meeting(region) {
        match ids.face_index(face.id()) {
            Some(i) => faces.push(i),
            // A face the body's order does not have: take every face rather than guess.
            None => return Ok(None),
        }
    }
    faces.sort_unstable();
    faces.dedup();
    Ok(Some(faces))
}

/// Exact point witness proving two closed solids share interior volume, for catching a boolean
/// intersection that falsely returned empty (for example, a rib piercing a curved wall without
/// placing any vertex strictly inside the other solid).
///
/// Every returned point is verified by exact kernel point classification: either an exact vertex
/// or edge point of one solid that classifies strictly [`PointClass::Inside`] the other, or a
/// candidate point that classifies strictly [`PointClass::Inside`] both solids. Touching-only
/// solids never produce a witness.
pub fn overlap_witness(a: &DistanceShape, b: &DistanceShape) -> Result<Option<Vec3>> {
    if a.body.is_mesh() || b.body.is_mesh() || a.body.is_surface() || b.body.is_surface() {
        return Ok(None);
    }
    let box_a = a.body.exact_bounds()?;
    let box_b = b.body.exact_bounds()?;
    let shared = box_a.intersection(&box_b);
    if shared.is_empty() {
        return Ok(None);
    }

    // Pass 1: exact boundary points (vertices and edge samples) of one solid strictly inside the
    // other. Any boundary point of a closed solid strictly away from the other solid's boundary
    // guarantees positive shared 3D volume (never triggered by coplanar/touching faces).
    const MAX_BOUNDARY_SAMPLES: usize = 512;
    const MAX_VERIFY_HITS: usize = 32;
    for (source, other) in [(a, b), (b, a)] {
        let samples = boundary_samples_in(source, &shared, MAX_BOUNDARY_SAMPLES);
        if samples.is_empty() {
            continue;
        }
        let classes = other.body.classify_points(&samples)?;
        for (&point, _) in samples.iter().zip(classes).filter(|(_, c)| *c == PointClass::Inside).take(MAX_VERIFY_HITS) {
            if away_from_boundary(point, other.body)? {
                return Ok(Some(point));
            }
        }
    }

    // Pass 2: interior candidates near crossing/touching mesh triangles and in the shared box,
    // requiring strict `Inside` and positive exact boundary distance on BOTH bodies (catches
    // face-interior-only penetrations with zero false positives on touching faces or chord error).
    const MAX_INTERIOR_SAMPLES: usize = 512;
    let candidates = interior_candidates(a, b, &shared, MAX_INTERIOR_SAMPLES);
    if candidates.is_empty() {
        return Ok(None);
    }
    let classes_a = a.body.classify_points(&candidates)?;
    let inside_a: Vec<Vec3> = candidates.into_iter().zip(classes_a).filter_map(|(p, c)| (c == PointClass::Inside).then_some(p)).collect();
    if inside_a.is_empty() {
        return Ok(None);
    }
    let classes_b = b.body.classify_points(&inside_a)?;
    for (point, _) in inside_a.into_iter().zip(classes_b).filter(|(_, c)| *c == PointClass::Inside).take(MAX_VERIFY_HITS) {
        if away_from_boundary(point, a.body)? && away_from_boundary(point, b.body)? {
            return Ok(Some(point));
        }
    }
    Ok(None)
}

/// Whether `p` lies strictly away from `body`'s exact boundary (beyond tolerance), preventing
/// touching-face points whose raw point classification fluctuates near a boundary from being
/// misread as interior overlap witnesses.
fn away_from_boundary(p: Vec3, body: &Body) -> Result<bool> {
    let faces: Vec<usize> = (0..body.face_count()).collect();
    if faces.is_empty() {
        return Ok(false);
    }
    let tol = (body.tolerance() * 4.0).max(body.size() * 1e-7).max(1e-6);
    Ok(point_closest(p, body, Members::Faces(&faces))?.is_some_and(|d| d.distance > tol))
}

/// Exact vertices and exact edge curve samples of `shape` that lie inside `region`.
fn boundary_samples_in(shape: &DistanceShape, region: &Aabb3, cap: usize) -> Vec<Vec3> {
    let Some(brep) = shape.brep() else { return Vec::new() };
    let mut out = Vec::new();
    for v in brep.vertices() {
        if out.len() >= cap {
            return out;
        }
        let p = v3(v.point());
        if p.is_finite() && region.contains(p) {
            out.push(p);
        }
    }
    for edge in brep.edges() {
        if out.len() >= cap {
            break;
        }
        let EdgeShape::Curve { curve, interval } = edge.shape() else { continue };
        let (t0, t1) = (interval.min(), interval.max());
        if let scx_curve::Curve::Line(_) = curve {
            let (p0, p1) = (v3(curve.point(t0)), v3(curve.point(t1)));
            if p0.is_finite()
                && p1.is_finite()
                && let Some((u0, u1)) = clip_segment_to_box(p0, p1, region)
            {
                let d = p1 - p0;
                for frac in [0.25, 0.5, 0.75] {
                    if out.len() >= cap {
                        break;
                    }
                    let u = u0 + (u1 - u0) * frac;
                    let p = p0 + d * u;
                    if p.is_finite() && region.contains(p) {
                        out.push(p);
                    }
                }
            }
            continue;
        }
        const CURVE_STEPS: u8 = 8;
        for step in 1..CURVE_STEPS {
            if out.len() >= cap {
                break;
            }
            let t = t0 + (t1 - t0) * (f64::from(step) / f64::from(CURVE_STEPS));
            let p = v3(curve.point(t));
            if p.is_finite() && region.contains(p) {
                out.push(p);
            }
        }
    }
    out
}

/// Parameter sub-interval `[t0, t1]` in `[0, 1]` where segment `p0..p1` lies inside `bx`.
fn clip_segment_to_box(p0: Vec3, p1: Vec3, bx: &Aabb3) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    let axes = [(p0.x, p1.x - p0.x, bx.min.x, bx.max.x), (p0.y, p1.y - p0.y, bx.min.y, bx.max.y), (p0.z, p1.z - p0.z, bx.min.z, bx.max.z)];
    for (o, d, lo, hi) in axes {
        if d.abs() <= 1e-15 {
            if o < lo || o > hi {
                return None;
            }
            continue;
        }
        let inv = 1.0 / d;
        let (a, b) = ((lo - o) * inv, (hi - o) * inv);
        let (enter, exit) = if a <= b { (a, b) } else { (b, a) };
        t0 = t0.max(enter);
        t1 = t1.min(exit);
        if t0 > t1 {
            return None;
        }
    }
    Some((t0, t1))
}

/// Candidate points in `region` near close/crossing mesh triangles and at the shared box centres.
fn interior_candidates(a: &DistanceShape, b: &DistanceShape, region: &Aabb3, cap: usize) -> Vec<Vec3> {
    let mut out = Vec::new();
    let push = |out: &mut Vec<Vec3>, p: Vec3| {
        if out.len() < cap && p.is_finite() && region.contains(p) {
            out.push(p);
        }
    };
    let center = region.center();
    push(&mut out, center);
    let quarter = region.size() * 0.25;
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                push(&mut out, Vec3::new(center.x + sx * quarter.x, center.y + sy * quarter.y, center.z + sz * quarter.z));
            }
        }
    }
    let slack = 2.0 * (a.chord + b.chord);
    let mut pairs = 0usize;
    const MAX_TRI_PAIRS: usize = 64;
    a.set.within(&b.set, slack, |c| {
        if pairs >= MAX_TRI_PAIRS || out.len() >= cap {
            return;
        }
        pairs += 1;
        let mid = (c.a + c.b) * 0.5;
        push(&mut out, mid);
        if let Some([p0, p1, p2]) = a.set.triangle(c.tri_a) {
            push(&mut out, (p0 + p1 + p2) * (1.0 / 3.0));
            push(&mut out, (mid + p0) * 0.5);
            push(&mut out, (mid + p1) * 0.5);
            push(&mut out, (mid + p2) * 0.5);
        }
        if let Some([q0, q1, q2]) = b.set.triangle(c.tri_b) {
            push(&mut out, (q0 + q1 + q2) * (1.0 / 3.0));
            push(&mut out, (mid + q0) * 0.5);
            push(&mut out, (mid + q1) * 0.5);
            push(&mut out, (mid + q2) * 0.5);
        }
    });
    out
}

/// Faces or edges of a body, by their index in the body's face or edge order: what one item of a
/// measurement is on the body's exact B-rep ([`edges_closest`], [`point_closest`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Members<'a> {
    Faces(&'a [usize]),
    Edges(&'a [usize]),
}

/// The closest points of edges `edges` of `a` (over each edge's own interval) and the faces (as
/// they are trimmed) or edges `to` of `b`, on the exact curves and surfaces: the kernel's
/// minimum-distance solve of each edge's curve against `to`, never a tessellation. Between two
/// arcs that is the curve/curve minimum over both arcs, so a witness point lies on each arc, at
/// one of its ends where the curves come nearest past it. `None` when either body is a mesh body,
/// whose triangles are its geometry.
///
/// # Errors
///
/// [`KernelError::Failed`] for a B-rep body the kernel can't take, and when the kernel finds no
/// closest points or refuses the solve.
pub fn edges_closest(a: &Body, edges: &[usize], b: &Body, to: Members) -> Result<Option<BodyDistance>> {
    let (Some(ra), Some(rb)) = (exact_body(a)?, exact_body(b)?) else { return Ok(None) };
    let (faces, to_edges) = members(b, to)?;
    let mut best: Option<BodyDistance> = None;
    for &edge in edges {
        let id = a.edge_id(edge)?;
        let Some(EdgeShape::Curve { curve, interval }) = ra.edge(id).map(|e| e.shape()) else {
            return Err(KernelError::Invalid(format!("measure: edge {edge} has no curve")));
        };
        let found = curve_closest(curve, *interval, rb, &faces, &to_edges, a.size().max(b.size()))?;
        if best.is_none_or(|bd| found.distance < bd.distance) {
            best = Some(found);
        }
    }
    Ok(best)
}

/// The closest points of `curve` over `over` and the faces and edges of `body`.
pub(crate) fn curve_closest(curve: &scx_curve::Curve, over: Extent1d, body: &Brep, faces: &[FaceId], edges: &[EdgeId], size: f64) -> Result<BodyDistance> {
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let gap = match scx_bodyq::curve_contact(curve, over, body, faces, edges, aim(size), &mut budget, &stop) {
        Ok(g) | Err(scx_bodyq::ContactError::Short { reached: g, .. }) => g,
        Err(scx_bodyq::ContactError::Query(e)) => return Err(failed(&e)),
    };
    let w = gap.witness.ok_or_else(|| KernelError::Failed("measure: the kernel found no closest points".into()))?;
    let (from, to) = polished(curve, over, body, &w).unwrap_or((w.on_curve, w.on_body.point));
    let (from, to) = (v3(from), v3(to));
    Ok(BodyDistance { distance: from.dist(to), from, to, exact: true })
}

/// Most Newton steps of [`polished`].
const POLISH_STEPS: usize = 50;

/// `t`, a parameter of `c`, as the parameter of the same point nearest `over`: a closed curve's
/// (a circle's, an ellipse's) turned by whole turns toward it, then held to it.
fn into_interval(c: &scx_curve::Curve, t: f64, over: Extent1d) -> f64 {
    let turn = std::f64::consts::TAU;
    let t = if matches!(c, scx_curve::Curve::Circle(_) | scx_curve::Curve::Ellipse(_)) && t.is_finite() {
        let below = over.min() + ((t - over.min()) / turn).floor() * turn;
        // The two turns of `t` either side of the interval's start: the one in it, or nearer it.
        let (a, b) = (below, below + turn);
        let gap = |x: f64| if x < over.min() { over.min() - x } else if x > over.max() { x - over.max() } else { 0.0 };
        if gap(a) <= gap(b) { a } else { b }
    } else {
        t
    };
    t.clamp(over.min(), over.max())
}

/// The witness `w` of a curve contact settled onto the exact closest points near it, where the
/// body's point is on an edge or a vertex: the contact search brackets the distance, but where
/// the distance is flat (two curves running nearly parallel) its witness can sit well off the
/// closest points. To a vertex: the curve's foot on it (its inversion, or an end of its
/// interval); to an edge: the pair of curve parameters where the squared distance is least
/// (Newton's method from the witness, each parameter held to its interval). Kept only when no
/// farther apart than the witness, so it is a witness too. `None` (the witness stands) for a
/// face's point, a curve scx cannot invert, a step that does not settle, or a farther pair.
fn polished(c1: &scx_curve::Curve, i1: Extent1d, body: &Brep, w: &scx_bodyq::CurveWitness) -> Option<(Point3, Point3)> {
    use scx_nurbs::Approach;
    let d0 = w.on_curve.distance(w.on_body.point);
    let found = match w.on_body.entity {
        scx_brep::Entity::Vertex(v) => {
            let q = body.vertex(v)?.point();
            let foot = c1.invert(q, Some(&i1)).ok()?;
            let mut feet = vec![c1.point(i1.min()), c1.point(i1.max())];
            if let scx_num::invert::Inversion::Inside(f) = foot {
                feet.push(f.point);
            }
            let p = feet.into_iter().min_by(|a, b| a.distance(q).total_cmp(&b.distance(q)))?;
            (p, q)
        }
        scx_brep::Entity::Edge(e) => {
            let EdgeShape::Curve { curve: c2, interval: i2 } = body.edge(e)?.shape() else { return None };
            let (c2, i2) = (c2, *i2);
            let s0 = c2.invert(w.on_body.point, Some(&i2)).ok()?.foot().at;
            let (mut t, mut s) = (into_interval(c1, w.at, i1), into_interval(c2, s0, i2));
            let mut settled = false;
            for _ in 0..POLISH_STEPS {
                let (a, b) = (c1.jet::<2>(t, Approach::Above), c2.jet::<2>(s, Approach::Above));
                let d = a.point - b.point;
                let (a1, a2, b1, b2) = (a.d[0], a.d[1], b.d[0], b.d[1]);
                // The gradient and Hessian of |C1(t) - C2(s)|^2 / 2.
                let (gt, gs) = (d.dot(a1), -d.dot(b1));
                let (htt, hss, hts) = (a1.dot(a1) + d.dot(a2), b1.dot(b1) - d.dot(b2), -a1.dot(b1));
                let det = htt * hss - hts * hts;
                if !(det > 0.0 && htt > 0.0) {
                    return None;
                }
                let (nt, ns) = (t - (hss * gt - hts * gs) / det, s - (htt * gs - hts * gt) / det);
                let held = |x: f64, i: Extent1d| x < i.min() || x > i.max();
                // A parameter the step takes past its interval stays at the end; the other
                // takes its own step along its curve alone.
                let (nt, ns) = match (held(nt, i1), held(ns, i2)) {
                    (false, false) => (nt, ns),
                    (true, false) => (nt.clamp(i1.min(), i1.max()), s - gs / hss),
                    (false, true) => (t - gt / htt, ns.clamp(i2.min(), i2.max())),
                    (true, true) => (nt, ns),
                };
                let (nt, ns) = (nt.clamp(i1.min(), i1.max()), ns.clamp(i2.min(), i2.max()));
                let moved = (nt - t).abs().max((ns - s).abs());
                (t, s) = (nt, ns);
                if moved <= 1e-15 * (1.0 + t.abs().max(s.abs())) {
                    settled = true;
                    break;
                }
            }
            if !settled {
                return None;
            }
            (c1.point(t), c2.point(s))
        }
        _ => return None,
    };
    // No farther than the witness, but for the rounding of its own distance (a few ulps of the
    // coordinates): the witness's pair can come out a hair nearer than the exact one.
    let d = found.0.distance(found.1);
    let scale = [found.0, found.1, w.on_curve, w.on_body.point].iter().map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs())).fold(1.0, f64::max);
    (d.is_finite() && d <= d0 + 64.0 * f64::EPSILON * scale).then_some(found)
}

/// How fine a contact search brackets the distance: 1e-13 of the bodies' size (a few hundred
/// ulps of their coordinates); a search that can cut no finer ends short with what it reached.
fn aim(size: f64) -> scx_surface::Aim {
    scx_surface::Aim::Width(1e-13 * size.max(1.0))
}

/// The closest points between trimmed faces of two B-rep bodies, including their exact
/// boundary curves and vertices. `None` for a mesh body, whose triangles are its geometry.
///
/// # Errors
/// [`KernelError::Failed`] when the kernel cannot take either body or answer the solve.
pub fn faces_closest(a: &Body, faces: &[usize], b: &Body, to: &[usize]) -> Result<Option<BodyDistance>> {
    let (Some(ra), Some(rb)) = (exact_body(a)?, exact_body(b)?) else { return Ok(None) };
    let fa = faces.iter().map(|&f| a.face_id(f)).collect::<Result<Vec<_>>>()?;
    let fb = to.iter().map(|&f| b.face_id(f)).collect::<Result<Vec<_>>>()?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let gap = match scx_bodyq::faces_contact(ra, &fa, rb, &fb, aim(a.size().max(b.size())), &mut budget, &stop) {
        Ok(g) | Err(scx_bodyq::ContactError::Short { reached: g, .. }) => g,
        Err(scx_bodyq::ContactError::Query(e)) => return Err(failed(&e)),
    };
    let w = gap.witness.ok_or_else(|| KernelError::Failed("measure: the kernel found no closest points".into()))?;
    let (from, to) = (v3(w.a.point), v3(w.b.point));
    Ok(Some(BodyDistance { distance: from.dist(to), from, to, exact: true }))
}

/// The closest points of `p` and the faces or edges `to` of `b`, as [`edges_closest`] measures
/// them; `from` is `p`. `None` for a mesh body.
///
/// # Errors
///
/// [`KernelError::Failed`] for a B-rep body the kernel can't take, and when the kernel finds no
/// closest point or refuses the solve.
pub fn point_closest(p: Vec3, b: &Body, to: Members) -> Result<Option<BodyDistance>> {
    let Some(rb) = exact_body(b)? else { return Ok(None) };
    let (faces, edges) = members(b, to)?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let c = scx_bodyq::closest_to_point(rb, &faces, &edges, p3(p), &mut budget, &stop).map_err(|e| failed(&e))?;
    let c = c.ok_or_else(|| KernelError::Failed("measure: the kernel found no closest point".into()))?;
    Ok(Some(BodyDistance { distance: c.distance.mm(), from: p, to: v3(c.point), exact: true }))
}

/// The closest points of a bounded line segment and the selected faces or edges of a body.
/// `from` lies on the segment, including its ends. A mesh body gives `None`.
///
/// # Errors
///
/// [`KernelError::Failed`] when the kernel cannot take the body or measure the segment.
pub fn segment_closest(start: Vec3, end: Vec3, body: &Body, to: Members) -> Result<Option<BodyDistance>> {
    let Some(rb) = exact_body(body)? else { return Ok(None) };
    let Ok(line) = scx_curve::Line::new(p3(start), crate::scx::vector([end.x - start.x, end.y - start.y, end.z - start.z])) else {
        // Too short to have a direction: a point.
        return point_closest(start, body, to);
    };
    let (faces, edges) = members(body, to)?;
    let over = Extent1d::new(0.0, 1.0).ok_or_else(|| KernelError::Failed("measure: segment range".into()))?;
    curve_closest(&scx_curve::Curve::Line(line), over, rb, &faces, &edges, body.size()).map(Some)
}

/// Certified non-boolean test for whether two solid B-rep bodies share no interior volume
/// (pure contact or disjoint, never penetrating).
///
/// Returns `Some(true)` when certified disjoint or flush contact with no interior overlap,
/// `Some(false)` when real interior overlap is proved, and `None` for mesh bodies, bodies the
/// kernel can't take, or undecided geometry.
pub fn interiors_disjoint(a: &Body, b: &Body) -> Option<bool> {
    let (Some(ra), Some(rb)) = (exact_body(a).ok()?, exact_body(b).ok()?) else {
        return None;
    };
    // scx's interference answers this very question for two solids (PF2681): apart, touching
    // within the coincidence (a pin a hair off its hole), or overlapping. Where it can't say
    // (a sheet, a gap at the coincidence itself), the contact query below decides.
    match crate::scx::with_cx(|cx| scx_boolean::interference(ra, rb, cx)) {
        Ok(scx_boolean::Interference::Apart { .. } | scx_boolean::Interference::Touch { .. }) => return Some(true),
        Ok(scx_boolean::Interference::Overlap { .. }) => return Some(false),
        Err(_) => {}
    }
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let contact = scx_bodyq::contact(ra, rb, aim(a.size().max(b.size())), &mut budget, &stop).ok()?;
    match contact.interiors {
        scx_bodyq::Interiors::Disjoint => Some(true),
        scx_bodyq::Interiors::Overlap => Some(false),
        scx_bodyq::Interiors::Undecided => None,
    }
}

/// `body`'s exact B-rep for a measurement: `None` for a mesh body, whose triangles are its
/// geometry, and an error for a B-rep body the kernel can't take, which is never measured on its
/// display mesh instead.
fn exact_body(body: &Body) -> Result<Option<&Brep>> {
    if body.is_mesh() {
        return Ok(None);
    }
    body.scx().map(Some)
}

/// The scx face and edge ids of `to`.
fn members(body: &Body, to: Members) -> Result<(Vec<FaceId>, Vec<EdgeId>)> {
    Ok(match to {
        Members::Faces(faces) => (faces.iter().map(|&f| body.face_id(f)).collect::<Result<_>>()?, Vec::new()),
        Members::Edges(edges) => (Vec::new(), edges.iter().map(|&e| body.edge_id(e)).collect::<Result<_>>()?),
    })
}

fn failed(e: &scx_bodyq::BodyqError) -> KernelError {
    KernelError::Failed(format!("measure: {e}"))
}
