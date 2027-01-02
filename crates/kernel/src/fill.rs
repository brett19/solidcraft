//! Filling a closed loop of a body's open edges: `scx_repair::patch_loop` patches the hole with
//! the faces round it (a plane when the loop is certified on one, a Coons or n-sided patch
//! otherwise, made tangent to the planes and cylinders round it at G1 and G2). The result is the
//! body with its hole closed; its history is over `[body]` from scx's changes.
//!
//! Points to pass through, a crown and orders up to G4 go to scx as asked. Orders that differ edge
//! to edge are not supported yet.

mod path;

pub use path::patch_path;

use solidcraft_geom::Vec3Geom as _;
use solidcraft_math::det::DetMath as _;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::bridge::Continuity;
use crate::failure::location::Site;
use crate::scx::told::not_yet;
use crate::{KernelError, Result};

/// How far (degrees) a G1 … G4 patch's normal may turn from its neighbour's along the loop.
pub const PATCH_ANGLE_TOL_DEG: f64 = 0.05;

/// What a patch on a loop of edges must do besides filling it.
#[derive(Clone, Debug, PartialEq)]
pub struct PatchSpec {
    /// How every edge's neighbour is met (G0 … G4).
    pub continuity: Continuity,
    /// Edges met otherwise: a point on the edge and its continuity.
    pub edges: Vec<(Vec3, Continuity)>,
    /// Points the patch passes through.
    pub points: Vec<Vec3>,
    /// How full the patch's middle is, `crown` times the loop's size (−0.9…3).
    pub crown: f64,
}

impl Default for PatchSpec {
    fn default() -> PatchSpec {
        PatchSpec { continuity: Continuity::G0, edges: Vec::new(), points: Vec::new(), crown: 0.0 }
    }
}

impl PatchSpec {
    /// Whether this is the plain patch of [`patch_edges_crowned`]: G0 everywhere, no points.
    pub fn is_plain(&self) -> bool {
        self.continuity == Continuity::G0 && self.edges.iter().all(|(_, g)| *g == Continuity::G0) && self.points.is_empty()
    }
}

/// What a patch achieved. A figure the fill does not report is `None`, never 0.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PatchReport {
    /// Whether the patch is not a plane (a Coons, n-sided or tangent patch).
    pub general: bool,
    /// How far (mm) the patch may lie from the loop: the largest accuracy recorded on its rim
    /// ([`rim_gap`]), at least the body's resolution (an edge that records none is known to that, and no finer).
    /// `None` where nothing was measured.
    pub gap: Option<f64>,
    /// The largest angle (degrees) between the patch's normal and a neighbour's it is asked to be smooth with, at the
    /// fill's stations away from corners where the neighbours themselves disagree, and at all of them.
    pub normal_deviation_deg: Option<f64>,
    pub normal_deviation_all_deg: Option<f64>,
    /// The largest angle (degrees) by which the patch's normal misses a neighbour's beyond the
    /// loop edge's own lean out of that neighbour's tangent plane.
    pub normal_excess_deg: Option<f64>,
    /// `jumps[k]`, k = 2 … 4: the largest jump across the edges asked for order k or more of the
    /// k-th derivative across the seam; scx reports the curvature jump (k = 2) of a G2 patch, for a
    /// matched or general fill clear of the loop's corners.
    pub jumps: [Option<f64>; solidcraft_geom::linkage::MAX_CONTINUITY + 1],
    /// The farthest point to pass through from the surface (0 with none); `None` where nothing was
    /// measured.
    pub point_gap: Option<f64>,
    /// The corners near which the patch is only tangent (G1) where curvature (G2) or more was asked,
    /// because an edge beside it asked only for position. None here: scx takes one continuity for
    /// the whole loop.
    pub tangent_corners: usize,
    /// How far a plain patch leaves the heights of its loop.
    pub past: PastHeights,
}

impl PatchReport {
    /// The farthest the patch is from its loop and from the points it passes through: `None` where
    /// one of the two isn't known.
    #[must_use]
    pub fn farthest(&self) -> Option<f64> {
        Some(self.gap?.max(self.point_gap?))
    }
}

/// How far a patch leaves the heights of its loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum PastHeights {
    /// It was not looked at: a neighbour's tangent plane or a point may ask for it.
    #[default]
    NotMeasured,
    /// By nothing worth telling.
    Within,
    /// By this much.
    Past(PastLoop),
}

/// A surface that leaves the heights of its loop (over the loop's mean plane).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PastLoop {
    /// How far it runs above the loop's highest point or below its lowest, the larger of the two.
    pub distance: f64,
    /// The loop's own height.
    pub height: f64,
}

/// [`crate::patch_edges`] meeting the faces beside the loop with the continuity `spec` asks for;
/// a plain spec is exactly [`patch_edges_crowned`]. The patch alone, as a sheet on `body`'s
/// edges ([`patch_alone`]): its history is over `[body]`, its faces new, its edges `body`'s.
pub fn patch_edges_with(body: &Body, at: &[Vec3], spec: &PatchSpec) -> Result<Body> {
    let (closed, _) = patch_edges_report(body, at, spec)?;
    patch_alone(body, &closed)
}

/// [`patch_edges_with`] on a loop whose picks may lie on several surfaces (each surface of a ring
/// made by separate blends, #23659). `bodies[0]` is the body the patch names; the others are the
/// surfaces a pick may also lie on. When some pick lies on an edge of another surface and not of
/// the first, those surfaces and the first are sewn together (tolerance 0) and the loop is filled
/// on that; otherwise, or with per-edge continuity (whose edges are the first body's), on the first.
/// With it, what the fill achieved, and how far a plain patch leaves its loop's heights
/// ([`PatchReport::past`]).
pub fn patch_edges_across(bodies: &[&Body], at: &[Vec3], spec: &PatchSpec) -> Result<(Body, PatchReport)> {
    let first = *bodies.first().ok_or_else(|| KernelError::Invalid("a patch needs a body".into()))?;
    if spec.edges.is_empty()
        && let Some(owners) = loop_owners(bodies, at)
    {
        let parts: Vec<&Body> = owners.iter().filter_map(|k| bodies.get(*k).copied()).collect();
        let joined = crate::surfaces::stitch(&parts, 0.0)?;
        return patch_told(&joined, at, spec);
    }
    patch_told(first, at, spec)
}

/// [`patch_edges_across`] on picks that may lie on several closed loops apart from each other: a
/// patch for each loop, in the order of the loops' first picks (main's #15922). `spec`'s edges with
/// a continuity of their own go to the loop they are on, and its crown is each loop's own.
///
/// # Errors
/// Those of [`patch_edges_across`], and points to pass through with several loops: they name none.
pub fn patch_loops_across(bodies: &[&Body], at: &[Vec3], spec: &PatchSpec) -> Result<Vec<(Body, PatchReport)>> {
    // One loop first, so what is one loop to the fill stays one.
    let refused = match patch_edges_across(bodies, at, spec) {
        Ok(made) => return Ok(vec![made]),
        Err(refused) => refused,
    };
    let Some(loops) = separate_loops(bodies, at, &spec.edges)? else { return Err(refused) };
    if !spec.points.is_empty() {
        return Err(KernelError::Invalid("points to pass through need a patch on one loop of edges: patch the other loops on their own".into()));
    }
    loops.into_iter().map(|(at, edges)| patch_edges_across(bodies, &at, &PatchSpec { edges, ..spec.clone() })).collect()
}

/// The picks of one loop, and its edges with a continuity of their own.
type LoopPicks = (Vec<Vec3>, Vec<(Vec3, Continuity)>);

/// The picks `at` and the edges `own`, parted where their edges have no vertex in common, in the
/// order of `at`; `None` where they are all of one piece, or a pick is on no edge (the fill then
/// says so). An edge of `own` that no part holds goes to the first, where the fill refuses it.
fn separate_loops(bodies: &[&Body], at: &[Vec3], own: &[(Vec3, Continuity)]) -> Result<Option<Vec<LoopPicks>>> {
    let most = scx_surfacing::fill::MAX_PICKS;
    let Some(&first) = bodies.first().filter(|_| (2..=most).contains(&at.len()) && own.len() <= most) else { return Ok(None) };
    let sewn = match loop_owners(bodies, at) {
        Some(owners) => {
            let parts: Vec<&Body> = owners.iter().filter_map(|k| bodies.get(*k).copied()).collect();
            Some(crate::surfaces::stitch(&parts, 0.0)?)
        }
        None => None,
    };
    let body = sewn.as_ref().unwrap_or(first);
    body.require_brep("patch")?;
    let ends = |p: Vec3| picked_edge(body, p).ok().and_then(|e| body.topology().edge_vertices(e));
    // Each part's vertices beside its picks; a pick that touches several parts makes them one.
    let mut parts: Vec<(Vec<u32>, LoopPicks)> = Vec::new();
    for p in at {
        let Some(vertices) = ends(*p) else { return Ok(None) };
        let (touching, mut apart): (Vec<_>, Vec<_>) = parts.into_iter().enumerate().partition(|(_, (v, _))| vertices.iter().any(|x| v.contains(x)));
        let place = touching.first().map_or(apart.len(), |(k, _)| *k);
        let mut held = (Vec::new(), (Vec::new(), Vec::new()));
        for (_, (v, (picks, _))) in touching {
            held.0.extend(v);
            held.1.0.extend(picks);
        }
        held.0.extend(vertices);
        held.1.0.push(*p);
        apart.insert(place.min(apart.len()), (place, held));
        parts = apart.into_iter().map(|(_, part)| part).collect();
    }
    if parts.len() < 2 {
        return Ok(None);
    }
    for (p, g) in own {
        let holds = |(v, _): &(Vec<u32>, LoopPicks)| ends(*p).is_some_and(|ends| ends.iter().all(|x| v.contains(x)));
        let k = parts.iter().position(holds).unwrap_or(0);
        if let Some((_, (_, edges))) = parts.get_mut(k) {
            edges.push((*p, *g));
        }
    }
    Ok(Some(parts.into_iter().map(|(_, picks)| picks).collect()))
}

/// [`patch_edges_with`], with what the fill achieved and how far a plain patch leaves its loop.
fn patch_told(body: &Body, at: &[Vec3], spec: &PatchSpec) -> Result<(Body, PatchReport)> {
    let (closed, mut report) = patch_edges_report(body, at, spec)?;
    let patch = patch_alone(body, &closed)?;
    // A neighbour's tangent plane or a point may ask the fill to leave the loop's heights.
    if spec.is_plain() {
        report.past = past_loop(&patch)?.map_or(PastHeights::Within, PastHeights::Past);
    }
    Ok((patch, report))
}

/// A surface that leaves its loop's heights by less than this share of them isn't reported: a soap
/// film never leaves them, and of main's 255 least-bending sheets over random loops 241 left them by
/// under 0.07 of them (`solidcore_nurbs::loop_bulge`).
const WORTH_TELLING: f64 = 0.1;

/// At how many parameters of each side of a loop its heights are read.
const HEIGHT_POINTS: u32 = 64;

/// The open edges of `patch`, a sheet inside one loop, in the loop's order, each with whether the loop
/// runs along it.
fn rim(patch: &Body) -> Result<Vec<(usize, bool)>> {
    let topology = patch.topology();
    let mut left: Vec<usize> = (0..patch.edge_count()).filter(|e| topology.edge_uses(*e).is_some_and(|uses| uses.count() == 1)).collect();
    let mut out = Vec::with_capacity(left.len());
    let Some(first) = left.pop() else { return Ok(out) };
    out.push((first, true));
    let mut end = crate::bridge::edge_ends(patch, first)?[1];
    while !left.is_empty() {
        let mut next = None;
        for (k, e) in left.iter().enumerate() {
            let [a, z] = crate::bridge::edge_ends(patch, *e)?;
            if a == end || z == end {
                next = Some((k, a == end, if a == end { z } else { a }));
                break;
            }
        }
        // (a second loop: a patch has one)
        let Some((k, forward, to)) = next else { break };
        out.push((left.swap_remove(k), forward));
        end = to;
    }
    Ok(out)
}

/// How far the plain patch `patch` leaves the heights of its loop, read over the loop's mean plane
/// (main's `PatchReport::past`): `None` for a flat one, and under a tenth of the loop's height, or
/// under what tilts the surface by [`PATCH_ANGLE_TOL_DEG`].
fn past_loop(patch: &Body) -> Result<Option<PastLoop>> {
    let mut points = Vec::new();
    for (e, forward) in rim(patch)? {
        let (curve, [t0, t1]) = crate::bridge::edge_curve(patch, e)?;
        let (from, to) = if forward { (t0, t1) } else { (t1, t0) };
        points.extend(
            (0..HEIGHT_POINTS).filter_map(|i| crate::bridge::curve_point(&curve, from + (to - from) * f64::from(i) / f64::from(HEIGHT_POINTS))),
        );
    }
    let count = points.len().max(1) as f64;
    let middle = points.iter().fold(Vec3::ZERO, |sum, p| sum + *p) * (1.0 / count);
    let next = points.iter().cycle().skip(1);
    let area = points.iter().zip(next).fold(Vec3::ZERO, |sum, (a, b)| sum + (*a - middle).cross(*b - middle));
    let Some(normal) = area.normalized() else { return Ok(None) };
    let (low, high) = points.iter().map(|p| (*p - middle).dot(normal)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x), h.max(x)));
    let height = high - low;
    if !(height > 0.0) {
        return Ok(None);
    }
    let reach = points.iter().map(|p| p.dist(middle)).fold(0.0, f64::max);
    let least = (WORTH_TELLING * height).max(reach * PATCH_ANGLE_TOL_DEG.to_radians().det_tan());
    let [bottom, top] = crate::levels_along_direction(patch, middle, normal)?;
    let distance = (low - bottom).max(top - high);
    Ok((distance > least).then_some(PastLoop { distance, height }))
}

/// How far from an edge of `body` a pick may lie and still be that edge's: the features before
/// the patch may build the edge a little away from where it was when the design was saved.
fn pick_reach(body: &Body) -> f64 {
    body.size() * 0.05 + 1e-6
}

/// The drawing tolerance edges are sampled to for picks.
fn drawn(b: &Body) -> f64 {
    (b.size() * 1e-4).max(1e-6)
}

/// The bodies (indices into `bodies`, the first among them) holding the edges picked at `at`,
/// when some pick is on another body than the first; `None` when every pick is on the first, or
/// one is on none (the fill then reports it).
fn loop_owners(bodies: &[&Body], at: &[Vec3]) -> Option<Vec<usize>> {
    let nearest = |b: &Body, p: Vec3, tol: f64| b.nearest_edge(p, tol).ok().flatten().map(|(_, d)| d);
    let first = bodies.first()?;
    let mut owners = vec![0];
    for p in at {
        // A pick within ten times the drawing tolerance of an edge's polyline lies on that edge.
        let tol = drawn(first);
        if nearest(first, *p, tol).is_some_and(|d| d <= tol * 10.0) {
            continue;
        }
        // The first of the nearest wins a tie, so the first body before any other.
        let within = |(k, b): (usize, &&Body)| nearest(b, *p, drawn(b)).filter(|d| *d <= pick_reach(b)).map(|d| (k, d));
        let (k, _) = bodies.iter().enumerate().filter_map(within).min_by(|a, b| a.1.total_cmp(&b.1))?;
        if !owners.contains(&k) {
            owners.push(k);
        }
    }
    (owners.len() > 1).then_some(owners)
}

/// The edge of `body` picked by `p`: the nearest within [`pick_reach`], and where a seam meets a rim,
/// the rim ([`crate::surfaces::rim_for_seam`]).
fn picked_edge(body: &Body, p: Vec3) -> Result<usize> {
    if !p.is_finite() {
        return Err(KernelError::Invalid(format!("no edge at {p}")));
    }
    match body.nearest_edge(p, drawn(body))? {
        Some((e, d)) if d <= pick_reach(body) => Ok(crate::surfaces::rim_for_seam(body, e, p)),
        _ => Err(KernelError::Invalid(format!("no edge at {p}"))),
    }
}

/// The fill of [`patch_edges_with`] and what it achieved, as `body` with its hole closed
/// (scx's `patch_loop` edits the sheet it is given): [`patch_alone`] takes the patch out of it.
pub fn patch_edges_report(body: &Body, at: &[Vec3], spec: &PatchSpec) -> Result<(Body, PatchReport)> {
    if at.is_empty() || at.len() > scx_surfacing::fill::MAX_PICKS {
        return Err(KernelError::Invalid("pick the edges of a closed loop".into()));
    }
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&spec.crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    if spec.edges.len() > scx_surfacing::fill::MAX_PICKS || spec.edges.iter().any(|(p, _)| !p.is_finite()) {
        return Err(KernelError::Invalid("pick at most 10000 edges, each by a finite point, for their continuity".into()));
    }
    let max_points = scx_surfacing::fill::MAX_FILL_POINTS;
    if spec.points.len() > max_points || spec.points.iter().any(|p| !p.is_finite()) {
        return Err(KernelError::Invalid(format!("a patch passes through at most {max_points} finite points")));
    }
    body.require_brep("patch")?;
    let mut picked: Vec<usize> = Vec::with_capacity(at.len());
    for p in at {
        let e = picked_edge(body, *p)?;
        if !picked.contains(&e) {
            picked.push(e);
        }
    }
    let mut orders = vec![spec.continuity; picked.len()];
    for (p, g) in &spec.edges {
        let e = picked_edge(body, *p)?;
        let k = picked.iter().position(|c| *c == e).ok_or_else(|| KernelError::Invalid("a continuity pick is not on an edge of the loop".into()))?;
        if let Some(slot) = orders.get_mut(k) {
            *slot = *g;
        }
    }
    let order = orders.first().copied().unwrap_or(spec.continuity);
    if orders.iter().any(|g| *g != order) {
        return Err(KernelError::from(not_yet("a patch whose edges ask different continuity")));
    }
    let continuity = match order {
        Continuity::G0 => scx_repair::Continuity::G0,
        Continuity::G1 => scx_repair::Continuity::G1,
        Continuity::G2 => scx_repair::Continuity::G2,
        Continuity::G3 => scx_repair::Continuity::G3,
        Continuity::G4 => scx_repair::Continuity::G4,
    };
    let points: Vec<scx_num::vector3d::Point3> = spec.points.iter().map(|p| scx_num::vector3d::Point3::new(p.x, p.y, p.z)).collect();
    patched(body, &picked, continuity, &points, spec.crown)
}

/// The hole of `body` bounded by its edges `edges` (indices) patched with `continuity`, through
/// `points` and raised by `crown` (scx refuses what it does not build).
fn patched(
    body: &Body,
    edges: &[usize],
    continuity: scx_repair::Continuity,
    points: &[scx_num::vector3d::Point3],
    crown: f64,
) -> Result<(Body, PatchReport)> {
    let held = body.scx_held()?;
    let ids = edges.iter().map(|e| body.edge_id(*e)).collect::<Result<Vec<_>>>()?;
    let done = crate::scx::with_cx(|cx| scx_repair::patch_loop(held.brep(), &ids, continuity, points, crown, cx));
    #[cfg(test)]
    crate::test_repro::call(
        "patch_loop",
        &[("body", held.brep())],
        &format!(
            "scx_repair::patch_loop(body, &edges, {continuity:?}, &points, {crown}, cx) on with_cx (PlainCx::with_budget(work_budget()))\nedges = {ids:?}\npoints = {points:?}\n{}\n",
            match &done {
                Ok(d) => format!("Ok: {} faces; holes {:#?}", d.done.body.faces().count(), d.holes),
                Err(e) => format!("Err: {e}\n{e:#?}"),
            }
        ),
    );
    let done = done.map_err(|e| refused("cannot patch the loop", &e))?;
    let mut report = PatchReport { point_gap: Some(0.0), ..PatchReport::default() };
    let asked = continuity.order();
    for hole in &done.holes {
        report.gap = larger(report.gap, rim_gap(&done.done.body, &hole.faces)?);
        if !points.is_empty() && hole.matched.is_none() && hole.iso.is_none() {
            return Err(KernelError::Failed("the patch does not say how near its points it passes".into()));
        }
        report.general |= !matches!(hole.fill, scx_repair::Fill::Plane);
        if let Some(m) = &hole.matched {
            report.point_gap = larger(report.point_gap, m.points);
            // A matched fill gives its curvature miss here and leaves `Hole::jumps` empty. Where no
            // curvature was asked its tolerance is infinite, and the miss says nothing.
            if m.curvature_tol.is_finite()
                && let Some(slot) = report.jumps.get_mut(2)
            {
                *slot = larger(*slot, m.curvature);
            }
            // Asked no tangent planes, the stations read no angle.
            if asked >= 1 {
                report.normal_deviation_deg = larger(report.normal_deviation_deg, m.angle.to_degrees());
            }
        }
        if let Some(iso) = &hole.iso {
            report.point_gap = larger(report.point_gap, iso.point_deviation);
            if asked >= 1 {
                report.normal_deviation_deg = larger(report.normal_deviation_deg, iso.normal_deviation.to_degrees());
                report.normal_deviation_all_deg = larger(report.normal_deviation_all_deg, iso.normal_deviation_all.to_degrees());
                report.normal_excess_deg = larger(report.normal_excess_deg, iso.normal_excess.to_degrees());
            }
            for (slot, jump) in report.jumps.iter_mut().zip(iso.jumps).take(asked + 1).skip(2) {
                *slot = larger(*slot, jump);
            }
        }
        for j in &hole.jumps {
            let jump = match *j {
                scx_make::CurvatureJump::Within { jump, .. } => jump,
                scx_make::CurvatureJump::Unbounded { sampled } => sampled,
                #[allow(unreachable_patterns)]
                _ => f64::INFINITY,
            };
            if let Some(slot) = report.jumps.get_mut(2) {
                *slot = larger(*slot, jump);
            }
        }
    }
    let warnings = one_crease(&done.done.report.warnings);
    let made = Body::held(crate::scx::made(done.done.body, &done.done.changes, &[held]).map_err(KernelError::from)?);
    // The edges a crease is on are the patch's own, so they are named on what was made.
    crate::scx::warned::say_all("patch", Some(&made), &warnings);
    Ok((made, report))
}

/// The larger of a figure so far, if any, and `new`.
fn larger(so_far: Option<f64>, new: f64) -> Option<f64> {
    Some(so_far.map_or(new, |s| s.max(new)))
}

/// How far (mm) the patch `faces` of `body` may lie from its rim: the largest [`scx_brep::Face::rim_accuracy`] of them, at
/// least the body's resolution, within which nothing is recorded. It holds the faces' own uses of their edges, where scx
/// records a patch's gap, the edges, and their end vertices: a curve may end anywhere within its vertex's record, so a
/// loose corner shows on neither. An upper bound: a record may come from the body as it was before the patch, or from an
/// edge between two of the patch's faces.
fn rim_gap(body: &scx_brep::Brep, faces: &[scx_brep::FaceId]) -> Result<f64> {
    let mut gap = body.resolution().zone().mm();
    for id in faces {
        let face = body.face(*id).ok_or_else(|| KernelError::Failed("the patch made no face".into()))?;
        gap = gap.max(face.rim_accuracy().map_or(0.0, |a| a.length().mm()));
    }
    Ok(gap)
}

/// Why scx made no patch, in the user's words: scx's own text of a patch's cause is only its name for the kind
/// ("patch_iso_rim_corner"), which goes to the log. `what` failed; the error is at the point scx names, if any.
fn refused(what: &str, e: &scx_repair::RepairError) -> KernelError {
    use scx_repair::{PatchCause, RepairCause, RepairError};
    // (main's words: scx's name the vertex by its number)
    if let RepairError::Cause(RepairCause::Patch(PatchCause::NotALoop { .. })) = e {
        log::info!("patch refused: {e}");
        return KernelError::Invalid("the edges do not form a closed loop".into());
    }
    if let RepairError::Cause(RepairCause::Patch(PatchCause::Obstructed { at, .. })) = e {
        log::info!("patch refused: {e}");
        let through = "and the patch would run through it: patch the opening before that part is made, or divide the opening";
        return match at {
            Some(p) => KernelError::Invalid(format!(
                "{what}: another part of the body stands in the opening at ({:.3}, {:.3}, {:.3}), {through}",
                p.x, p.y, p.z
            ))
            .at(Site::at([p.x, p.y, p.z])),
            None => KernelError::Invalid(format!("{what}: another part of the body stands in the opening, {through}")),
        };
    }
    KernelError::Invalid(format!("{what}: {}", refused_words(e)))
}

/// The words of [`refused`] for a cause that names no point.
fn refused_words(e: &scx_repair::RepairError) -> String {
    use scx_make::{PatchError, PatchRefusal, PatchUnsupported};
    use scx_repair::{PatchCause, RepairCause, RepairError};
    let RepairError::Cause(RepairCause::Patch(PatchCause::Patch { edges, cause })) = e else { return e.to_string() };
    log::info!("patch refused: {e}");
    match cause {
        PatchError::Refused(PatchRefusal::Count { given }) if *given < 3 => format!(
            "its {} edges don't lie in one plane, and a patch that only touches them needs at least three: give it a point to pass through",
            edges.len()
        ),
        PatchError::Unsupported(PatchUnsupported::IsoRimCorner { turn }) => format!(
            "the rim turns by {:.1}° at a corner between two faces that stand up from it, and a patch smooth to both would rise far off the rim: \
             ask for a patch that only touches the edges (G0), through a point",
            turn.to_degrees()
        ),
        PatchError::Unsupported(PatchUnsupported::IsoStrays { past }) => {
            format!("a patch smooth to the faces beside it would bulge {past:.3} mm past the rim")
        }
        PatchError::Unsupported(PatchUnsupported::IsoSingular) => {
            "no sound patch was found over this rim: where one side of it is made of several edges and turns out of its plane, the patch can fold over itself. \
             Leave out the points it passes through, or divide the opening"
                .into()
        }
        PatchError::Unsupported(PatchUnsupported::IsoShort { folded: true, .. }) => "every patch tried folds over itself".into(),
        PatchError::Unsupported(PatchUnsupported::IsoShort { angle, points, .. }) => format!(
            "no patch came close enough: the nearest is {:.2}° off the faces beside it and {points:.4} mm off its points",
            angle.to_degrees()
        ),
        PatchError::Refused(_) | PatchError::Unsupported(_) => "this version can't make a patch from these edges with these settings: try another continuity, other points, or divide the opening".into(),
        _ => e.to_string(),
    }
}

/// `warnings` with the largest crease only (scx PF11841): a patch folds at several corners alike, and one place is enough
/// to look at.
fn one_crease(warnings: &[scx_brep::op::Warning]) -> Vec<scx_brep::op::Warning> {
    let crease = |w: &scx_brep::op::Warning| match w.kind {
        scx_brep::op::WarningKind::PatchCreased { angle } => Some(angle.rad()),
        _ => None,
    };
    let largest = warnings.iter().enumerate().filter_map(|(i, w)| Some((i, crease(w)?))).max_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| i);
    warnings.iter().enumerate().filter(|(i, w)| crease(w).is_none() || Some(*i) == largest).map(|(_, w)| *w).collect()
}

/// The patch's own faces of `closed` (a body [`patched`] from `body`), as a sheet on `body`'s
/// edges: what the patch commands make (scx's `patch_loop` returns `body` with its hole closed).
/// Its history is over `[body]`: its faces new, its edges `body`'s.
pub fn patch_alone(body: &Body, closed: &Body) -> Result<Body> {
    let history = closed.history().ok_or_else(|| KernelError::Failed("the patch has no history".into()))?;
    let kept: Vec<usize> = history.faces.iter().enumerate().filter(|(_, f)| f.change != crate::history::Change::Generated).map(|(i, _)| i).collect();
    if kept.len() == closed.face_count() {
        return Err(KernelError::Failed("the patch made no face".into()));
    }
    // Every face is the patch's own (scx returns the patch alone when the loop is a solid's rim,
    // not a hole, PF2701): `closed` already is the sheet, its history over `[body]`.
    if kept.is_empty() {
        return Ok(closed.clone());
    }
    let faces = crate::surfaces::remove_faces(closed, &kept)?;
    let over = faces.history().ok_or_else(|| KernelError::Failed("the patch's faces have no history".into()))?.clone().substituted(0, history)?;
    faces.with_history(over, &[body])
}

/// [`crate::patch_edges`] with a crown: refused unless `crown` is 0, which is the plain patch.
/// Its history is over `[body]`.
pub fn patch_edges_crowned(body: &Body, at: &[Vec3], crown: f64) -> Result<Body> {
    body.require_brep("patch")?;
    if at.is_empty() || at.len() > 10_000 {
        return Err(KernelError::Invalid("pick the edges of a closed loop".into()));
    }
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    patch_loop(body, at, crown)
}

/// A one-face sheet — the flat patch of a loop of three or four sketch curves (Surface › Boundary,
/// #34060) — raised to a dome over its loop (`scx_repair::crown_sheet`): its highest point is
/// `crown` times the loop's size from the loop's plane, along the plane's normal (its largest
/// component positive), and the dome has the loop's own shape (#37200). Along the loop it keeps
/// the plane to the highest of `orders`, at least the tangent plane. The face is on the sheet's
/// own edges and keeps the sheet's side. `crown` 0 gives the sheet back as it is. Its history is
/// over `[sheet]`: the face is new, its edges the sheet's own.
///
/// # Errors
/// A crown out of -0.9…3, a mesh body, a sheet of more than one face or with a hole, or a loop
/// scx finds no raised face for.
pub fn crown_loop_sheet(sheet: &Body, crown: f64, orders: &[Continuity]) -> Result<Body> {
    use scx_repair::{PatchCause, RepairCause, RepairError};
    sheet.require_brep("crown")?;
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    if crown == 0.0 {
        return Ok(sheet.clone());
    }
    let contact = match orders.iter().map(|g| g.order()).max().unwrap_or(1) {
        0 | 1 => scx_repair::Continuity::G1,
        2 => scx_repair::Continuity::G2,
        3 => scx_repair::Continuity::G3,
        _ => scx_repair::Continuity::G4,
    };
    let held = sheet.scx_held()?;
    let done = crate::scx::with_cx(|cx| scx_repair::crown_sheet(held.brep(), crown, contact, cx)).map_err(|e| match e {
        RepairError::Cause(RepairCause::Patch(PatchCause::NotOneLoop { .. })) => {
            KernelError::Invalid("not supported yet: a crown on a sheet that is not one face inside one loop".into())
        }
        e => refused("cannot crown the loop", &e),
    })?;
    crate::scx::warned::say_all("patch", None, &done.done.report.warnings);
    Ok(Body::held(crate::scx::made(done.done.body, &done.done.changes, &[held]).map_err(KernelError::from)?))
}

/// The patch on the closed loop of `body`'s edges picked by `at`, crowned by `crown`: what
/// `crate::patch_edges` makes with `crown` 0.
pub(crate) fn patch_loop(body: &Body, at: &[Vec3], crown: f64) -> Result<Body> {
    patch_edges_with(body, at, &PatchSpec { crown, ..PatchSpec::default() })
}

/// The patch filling the hole of `body` bounded by `chain` (its edges, each with whether the face
/// beside it runs it forwards) meeting every face beside it with G2 (`scx_repair::patch_loop`).
/// `curvature_tol` bounds the curvature jump scx reports across the seams; past it the patch is
/// refused. The body is `body` with the hole closed, its history over `[body]`.
pub(crate) fn matched_patch(body: &Body, chain: &[(usize, bool)], curvature_tol: f64) -> Result<(Body, PatchReport)> {
    body.require_brep("patch")?;
    if chain.len() < 2 {
        return Err(KernelError::Invalid("a patch needs a loop of two or more edges".into()));
    }
    let edges: Vec<usize> = chain.iter().map(|(e, _)| *e).collect();
    let (made, report) = patched(body, &edges, scx_repair::Continuity::G2, &[], 0.0)?;
    let jump = report.jumps.get(2).copied().flatten();
    if curvature_tol.is_finite() && jump.is_none() {
        return Err(KernelError::Failed("a G2 patch does not say how far its curvature jumps across the hole's edges".into()));
    }
    if let Some(jump) = jump.filter(|j| *j > curvature_tol) {
        return Err(KernelError::Invalid(format!(
            "a G2 patch's curvature jumps {jump:e} /mm across the hole's edges, more than the {curvature_tol:e} /mm allowed"
        )));
    }
    Ok((made, report))
}

#[cfg(test)]
#[path = "fill_general_tests.rs"]
mod general_tests;

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]
#[path = "crown_loop_tests.rs"]
mod crown_loop_tests;
