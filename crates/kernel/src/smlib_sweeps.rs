//! Extrusions, revolutions, sweeps, lofts and screw sweeps of numbered profile pieces, built by
//! scx: each goes to the scx adapter's operation of its kind ([`crate::scx::ops`]) or to
//! `scx_make` directly, and the result comes back as an scx body with its history.
//!
//! History is in the builders' vocabulary ([`FaceOrigin::Profile`], [`FaceOrigin::Cap`]), read
//! from scx's typed record of the faces by role. A wall the adapter names by its place in the
//! profile it was handed is renamed here by the drawn segments its piece stands for
//! ([`Piece::numbers`]).

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use scx_brep::FaceId;
use scx_num::frame::{Frame, Sense};
use scx_num::units::Length;
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use scx_planar::Segment;
use solidcraft_geom::prelude::*;
use solidcraft_kernel_api::history::{Change, EdgeOrigin, FaceOrigin as Origin, FaceProv};
use solidcraft_kernel_api::{BackendError, HeldBody, HeldHistory, SweepOptions};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::body::Body;
use crate::numbered::{NumberedLoop, NumberedRegion};
use crate::scx::gaps::{Gap, unported};
use crate::scx::ops::{profile as xprofile, sweep as xsweep};
use crate::scx::{ScxBody, ScxKernel, with_cx};
use crate::{KernelError, Result};

/// A profile segment as a sweep gets it, with the profile segments it stands for.
#[derive(Clone)]
pub(crate) struct Piece {
    pub seg: Seg2,
    pub numbers: Vec<usize>,
    /// The segment as drawn that names it: itself, or for collinear lines joined into one, the
    /// first of them.
    pub drawn: Seg2,
    /// It carries on the piece before it as one curve (pieces of one ellipse or spline).
    pub joins_previous: bool,
}

/// The segments of `loops` as pieces, loop after loop.
pub(crate) fn pieces<'a>(loops: impl IntoIterator<Item = &'a NumberedLoop>) -> Vec<Piece> {
    loops
        .into_iter()
        .flat_map(|l| l.lp.segs.iter().enumerate().map(|(i, s)| Piece { seg: *s, numbers: l.numbers(i).to_vec(), drawn: *s, joins_previous: false }))
        .collect()
}

/// The pieces of `joined` (`drawn` with collinear lines joined): outer loop, then holes, each
/// joined line named by the first line drawn under it.
pub(crate) fn region_pieces(joined: &NumberedRegion, drawn: &NumberedRegion) -> Vec<Piece> {
    let firsts: Vec<Seg2> = drawn.loops().flat_map(|l| l.lp.segs.iter().copied()).collect();
    pieces(joined.loops())
        .into_iter()
        .map(|mut x| {
            if x.numbers.len() > 1
                && let Some(first) = firsts.iter().find(|d| d.start() == x.seg.start())
            {
                x.drawn = *first;
            }
            x
        })
        .collect()
}

fn not_supported(what: &str) -> KernelError {
    KernelError::Failed(format!("not supported yet: {what}"))
}

/// How an extrusion's walls lean.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Draft {
    /// Radians; positive grows the profile (as [`crate::extrude_tapered`] takes it).
    pub taper: f64,
    /// A height (less than the distance) the walls first stand straight for, before they slope
    /// on to the same far end ([`crate::extrude_tapered_between`]'s foot).
    pub foot: f64,
    /// How the sharp corners close.
    pub corner: crate::DraftCorner,
}

/// Refuses what no sweep does, before any work.
pub(crate) fn refuse(what: &str) -> KernelError {
    not_supported(what)
}

/// The adapter's answer as a kernel result; `None` (the adapter does not take it) is unported.
fn adapter(made: Option<std::result::Result<Arc<dyn HeldBody>, BackendError>>, what: &str) -> Result<Arc<dyn HeldBody>> {
    match made {
        Some(r) => r.map_err(KernelError::from),
        None => Err(KernelError::from(unported(Gap::Sweeps, format!("{what}: the scx adapter does not take it")))),
    }
}

/// An scx constructor's refusal, named for the gap list.
fn refused(what: &str, e: impl std::fmt::Display) -> KernelError {
    KernelError::from(unported(Gap::ScxRefuses, format!("{what}: {e}")))
}

/// How close a profile's pieces must meet to close a loop.
fn meets(a: Vec2, b: Vec2) -> bool {
    a.dist(b) <= 1e-9 * (1.0 + a.len().max(b.len()))
}

/// The closed loops `pieces` run in, in order: each loop ends where its first piece starts.
fn loops_of(pieces: &[Piece]) -> Result<Vec<Loop2>> {
    let mut out = Vec::new();
    let mut lp: Vec<Seg2> = Vec::new();
    for x in pieces {
        lp.push(x.seg);
        if let Some(first) = lp.first()
            && meets(x.seg.end(), first.start())
        {
            out.push(Loop2 { segs: std::mem::take(&mut lp) });
        }
    }
    if !lp.is_empty() || out.is_empty() {
        return Err(KernelError::Invalid("the profile's pieces do not close".into()));
    }
    Ok(out)
}

/// The region `pieces` bound: the first loop outer, the rest holes.
fn region_of(pieces: &[Piece]) -> Result<Region2> {
    let mut loops = loops_of(pieces)?.into_iter();
    let outer = loops.next().ok_or_else(|| KernelError::Invalid("the profile has no loop".into()))?;
    Ok(Region2 { outer, holes: loops.collect() })
}

/// The one loop `pieces` close.
fn loop_of(pieces: &[Piece]) -> Result<Loop2> {
    match <[Loop2; 1]>::try_from(loops_of(pieces)?) {
        Ok([l]) => Ok(l),
        Err(_) => Err(KernelError::Invalid("the section is not one closed loop".into())),
    }
}

fn numbers_of<'a>(pieces: impl IntoIterator<Item = &'a Piece>) -> Vec<Vec<usize>> {
    pieces.into_iter().map(|x| x.numbers.clone()).collect()
}

/// The scx body the adapter made, its walls renamed from their place in the profile it was handed
/// (`Profile { segment: i }`) to the drawn segments `numbers[i]`; with `flip_caps` the start and
/// end caps change places (a loft built from the section given last).
fn renamed(what: &str, made: Arc<dyn HeldBody>, numbers: Option<&[Vec<usize>]>, flip_caps: bool) -> Result<Body> {
    let b = crate::scx::ours(&*made).map_err(KernelError::from)?;
    let mut history = b.history.clone();
    if let Some(h) = &mut history {
        for (_, prov) in &mut h.faces {
            let mut out = Vec::with_capacity(prov.origins.len());
            for o in &prov.origins {
                match *o {
                    Origin::Profile { segment } => match numbers.and_then(|n| n.get(segment)) {
                        Some(ns) => out.extend(ns.iter().map(|n| Origin::Profile { segment: *n })),
                        None => out.push(*o),
                    },
                    Origin::Cap { end } if flip_caps => out.push(Origin::Cap { end: !end }),
                    _ => out.push(*o),
                }
            }
            out.sort_unstable();
            out.dedup();
            prov.origins = out;
        }
    }
    made_from_nothing(what, Body::of_scx(ScxBody { body: Arc::clone(b.shared()), history, ids: std::sync::OnceLock::new() }))
}

/// `body`, `what` made from no operands, with the history scx gave it as the body's own
/// ([`Body::history`]), checked over no operands (a history that does not hold is refused),
/// and the body checked as the evaluation's validation mode says ([`crate::validation`]).
fn made_from_nothing(what: &str, body: Body) -> Result<Body> {
    let body = match body.kernel_history(Some(&[])) {
        Some(Ok(history)) => body.with_history(history, &[])?,
        Some(Err(e)) => return Err(e),
        None => body,
    };
    crate::validation::check_step(what, body)
}

/// The history of a body made from no operands: each face's roles, in the body's face order.
/// A face no role names is refused: the body is not the operation's.
fn made_history(body: &scx_brep::Brep, roles: &HashMap<FaceId, Vec<Origin>>) -> Result<HeldHistory> {
    let mut faces = Vec::new();
    for (i, f) in body.faces().enumerate() {
        let mut origins = roles.get(&f.id()).cloned().unwrap_or_default();
        if origins.is_empty() {
            return Err(KernelError::Failed(format!("scx: face {i} has no role in scx's record of the faces")));
        }
        origins.sort_unstable();
        origins.dedup();
        faces.push((i as u64, FaceProv { origins, change: Change::Generated }));
    }
    let edges = (0..body.edges().count()).map(|j| (j as u64, Vec::<EdgeOrigin>::new())).collect();
    Ok(HeldHistory { operands: 0, faces, edges })
}

fn point(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn vector(v: Vec3) -> XVec3 {
    XVec3::new(v.x, v.y, v.z)
}

/// `plane`'s frame: its origin, z its normal, x its x, so sketch coordinates are the frame's.
fn frame_of(plane: &Plane) -> Result<Frame> {
    Frame::new(point(plane.origin), vector(plane.x.cross(plane.y)), vector(plane.x)).ok_or_else(|| KernelError::Invalid("the profile's plane is degenerate".into()))
}

/// A sketch segment as scx's, in its plane's frame ([`frame_of`]): the frame's coordinates are the
/// sketch's.
pub(crate) fn segment(s: &Seg2) -> Result<Segment> {
    let p = |q: Vec2| Point2::new(q.x, q.y);
    let sense = |ccw: bool| if ccw { Sense::Forward } else { Sense::Reversed };
    Ok(match *s {
        Seg2::Line { a, b } => Segment::line(p(a), p(b)),
        Seg2::Arc { center, radius, start, sweep } => {
            let tau = std::f64::consts::TAU;
            if !(radius.is_finite() && radius > 0.0 && sweep.is_finite() && sweep != 0.0 && sweep.abs() <= tau + 1e-9) {
                return Err(KernelError::Invalid("a profile arc of no radius or sweep".into()));
            }
            let at = |a: f64| Vec2::new(center.x + radius * a.cos(), center.y + radius * a.sin());
            if (sweep.abs() - tau).abs() <= 1e-9 {
                let seam = (p(at(start)) - p(center)).normalized().ok_or_else(|| KernelError::Invalid("a profile circle with no seam".into()))?;
                Segment::circle_from(p(center), radius, seam, sense(sweep > 0.0))
            } else {
                Segment::arc(p(center), p(at(start)), p(at(start + sweep)), sense(sweep > 0.0))
            }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => Segment::cubic(p(p0), p(p1), p(p2), p(p3)),
        Seg2::Conic { a, apex, b, w } => {
            Segment::conic(p(a), p(apex), p(b), w).ok_or_else(|| KernelError::Invalid(format!("a profile conic of weight {w} scx does not read")))?
        }
        Seg2::Bezier { n, p: pts } => crate::scx::ops::bezier(n, &pts, p).map_err(KernelError::from)?,
    })
}

/// `pieces` on `plane` as scx's checked region.
fn scx_region(pieces: &[Piece], res: scx_num::units::Resolution) -> Result<scx_planar::Region> {
    let mut loops = loops_of(pieces)?.into_iter().map(|l| l.segs.iter().map(segment).collect::<Result<Vec<_>>>());
    let outer = loops.next().ok_or_else(|| KernelError::Invalid("the profile has no loop".into()))??;
    let holes = loops.collect::<Result<Vec<_>>>()?;
    scx_planar::Region::new(outer, holes, res).map_err(|e| refused("scx_planar::Region::new", e))
}

/// The segment as a curve in space on `plane`, on its interval.
pub(crate) fn curve(plane: &Plane, s: &Seg2) -> Result<(scx_curve::Curve, [f64; 2])> {
    crate::point_path::sketch_record_curve(plane, s).ok_or_else(|| KernelError::Invalid("a profile segment that is not finite".into()))
}

/// A path segment as a curve in space, exactly, on its interval.
pub(crate) fn path_curve(s: &crate::PathSeg) -> Result<(scx_curve::Curve, [f64; 2])> {
    let bad = |what: &str| KernelError::Invalid(format!("a path {what}"));
    Ok(match *s {
        crate::PathSeg::Line { a, b } => {
            (scx_curve::Curve::Line(scx_curve::Line::through(point(a), point(b)).map_err(|e| bad(&format!("line: {e}")))?), [0.0, 1.0])
        }
        crate::PathSeg::Arc { a, center, axis, angle } => {
            let k = axis.normalized().ok_or_else(|| bad("arc's axis"))?;
            let (k, turn) = if angle < 0.0 { (k * -1.0, -angle) } else { (k, angle) };
            let r = a - center;
            let frame = Frame::new(point(center), vector(k), vector(r)).ok_or_else(|| bad("arc's radius"))?;
            let circle = scx_curve::Circle::new(frame, Length::from_mm(r.len()), Sense::Forward).map_err(|e| bad(&format!("arc: {e}")))?;
            (scx_curve::Curve::Circle(circle), [0.0, turn])
        }
        crate::PathSeg::Curve { plane, seg } => curve(&plane, &seg)?,
        crate::PathSeg::Bezier(b) => {
            let degree = b.degree();
            let ctrl = b.ctrl();
            let knots = std::iter::repeat_n(0.0, degree + 1).chain(std::iter::repeat_n(1.0, degree + 1)).collect();
            let knots = scx_nurbs::KnotVector::new(degree, knots).map_err(|e| bad(&format!("span: {e}")))?;
            let points = ctrl.iter().map(|q| [q.x / q.w, q.y / q.w, q.z / q.w]).collect();
            let weights = ctrl.iter().map(|q| q.w).collect();
            let c = scx_nurbs::NurbsCurve::new(knots, points, Some(weights)).map_err(|e| bad(&format!("span: {e}")))?;
            (scx_curve::Curve::Nurbs(Arc::new(c)), [0.0, 1.0])
        }
    })
}

/// The cylinder of radius `radius` on `plane` from `lo` to `hi` along its normal: the extrusion
/// of `region`, its one circle.
pub(crate) fn cylinder(plane: &Plane, radius: f64, lo: f64, hi: f64, region: &Region2) -> Result<Body> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err(KernelError::Invalid("cylinder radius".into()));
    }
    let numbered = crate::numbered::number_regions(std::slice::from_ref(region)).pop().ok_or_else(|| KernelError::Invalid("cylinder profile".into()))?;
    extrude(plane, &pieces(numbered.loops()), Some(region), lo, hi - lo, 1.0, None)
}

/// A body every face of which comes from segment 0 of the profile a revolved primitive turns.
fn revolved_primitive(what: &str, body: scx_brep::Brep) -> Result<Body> {
    let roles: HashMap<FaceId, Vec<Origin>> = body.faces().map(|f| (f.id(), vec![Origin::Profile { segment: 0 }])).collect();
    let history = made_history(&body, &roles)?;
    made_from_nothing(what, Body::of_scx(ScxBody::hold_with(body, Some(history))))
}

/// A frame at `center` with z along the world's Z.
fn upright(center: Vec3) -> Result<Frame> {
    Frame::new(point(center), XVec3::new(0.0, 0.0, 1.0), XVec3::new(1.0, 0.0, 0.0)).ok_or_else(|| KernelError::Invalid("a centre that is not finite".into()))
}

/// The sphere about `center`, each face swept from the arc (segment 0) of the half disc a sphere
/// revolves.
pub(crate) fn sphere(center: Vec3, radius: f64) -> Result<Body> {
    let frame = upright(center)?;
    let made = with_cx(|cx| scx_make::sphere(&frame, Length::from_mm(radius), cx)).map_err(|e| refused("scx_make::sphere", e))?;
    revolved_primitive("a sphere", made.body)
}

/// The torus about the Z axis through `center`, each face swept from the circle (segment 0) a
/// torus revolves.
pub(crate) fn torus(center: Vec3, major: f64, minor: f64) -> Result<Body> {
    let frame = upright(center)?;
    let made = with_cx(|cx| scx_make::torus(&frame, Length::from_mm(major), Length::from_mm(minor), cx)).map_err(|e| refused("scx_make::torus", e))?;
    revolved_primitive("a torus", made.body)
}

/// The profile `pieces` (of `region` as drawn, where given) on `plane`, moved `from` along its
/// normal and extruded `distance` along `sign` × the normal, its walls leaning by `draft`.
pub(crate) fn extrude(plane: &Plane, pieces: &[Piece], region: Option<&Region2>, from: f64, distance: f64, sign: f64, draft: Option<Draft>) -> Result<Body> {
    let k = ScxKernel;
    let sign = if sign < 0.0 { -1.0 } else { 1.0 };
    let (drawn, numbers) = match region {
        Some(r) => (r.clone(), None),
        None => (region_of(pieces)?, Some(numbers_of(pieces))),
    };
    if let Some(d) = draft {
        let taper =
            solidcraft_kernel_api::Taper { from, to: from + distance, foot: d.foot, dir_sign: sign, angle: d.taper, corner: d.corner };
        let made = adapter(xprofile::extrude_tapered(&k, plane, &drawn, &taper), "a tapered extrusion")?;
        return renamed("a tapered extrusion", made, numbers.as_deref(), false);
    }
    let joins = |s: &Seg2, t: &Seg2| pieces.windows(2).any(|w| matches!(w, [a, b] if b.joins_previous && a.seg == *s && b.seg == *t));
    let whole = region.is_some() && pieces.iter().any(|x| x.numbers.len() > 1 || x.joins_previous);
    let sides = if whole { solidcraft_kernel_api::ExtrudeSides::Whole(&joins) } else { solidcraft_kernel_api::ExtrudeSides::AsDrawn };
    let made = xprofile::extrude(&k, plane, std::slice::from_ref(&drawn), from, from + sign * distance, sides)
        .map(|r| r.and_then(|mut v| v.pop().ok_or_else(|| BackendError::Failed("scx: the extrusion made no body".into()))));
    let body = renamed("an extrusion", adapter(made, "an extrusion")?, numbers.as_deref(), false)?;
    let Some(region) = region.filter(|_| sign > 0.0) else { return Ok(body) };
    let Some(sources) = body.history().map(|h| extrusion_sources(h, plane, pieces, region, from, distance)).transpose()? else { return Ok(body) };
    Ok(body.with_face_sources(Some(Arc::new(sources))))
}

/// What a face of a swept body is.
#[derive(Clone, Debug, PartialEq)]
enum Role {
    Start,
    End,
    /// A wall, swept from these pieces.
    Wall(BTreeSet<usize>),
    Unknown,
}

/// The construction sources [`extrude`] gives its faces, for a straight extrusion of `pieces` (as
/// [`crate::build::extrusion_plans`] plans it) from `from` by `distance`, read from its history
/// (each wall's profile segments, each cap's end): a face whose history is none of those has none.
pub(crate) fn extrusion_sources(
    history: &crate::history::History,
    plane: &Plane,
    pieces: &[Piece],
    region: &Region2,
    from: f64,
    distance: f64,
) -> Result<Vec<Option<crate::FaceSource>>> {
    use crate::history::FaceOrigin;
    let base = plane.offset(from);
    let top = plane.offset(from + distance);
    let roles: Vec<Role> = history
        .faces
        .iter()
        .map(|f| match f.origins[..] {
            [FaceOrigin::Cap { end: false }] => Role::Start,
            [FaceOrigin::Cap { end: true }] => Role::End,
            ref origins => {
                let segments: BTreeSet<usize> =
                    origins.iter().map_while(|o| if let FaceOrigin::Profile { segment } = o { Some(*segment) } else { None }).collect();
                if segments.is_empty() || segments.len() != origins.len() {
                    return Role::Unknown;
                }
                // The pieces swept from those segments, and from no other.
                let set: BTreeSet<usize> = pieces
                    .iter()
                    .enumerate()
                    .filter(|(_, x)| !x.numbers.is_empty() && x.numbers.iter().all(|n| segments.contains(n)))
                    .map(|(i, _)| i)
                    .collect();
                if set.is_empty() { Role::Unknown } else { Role::Wall(set) }
            }
        })
        .collect();
    Ok(extrude_sources(&roles, pieces, Some(region), plane, &base, &top))
}

/// The construction sources of a straight extrusion's faces along the normal of `sketch`: each cap
/// the region at its end (both caps found once each), each wall swept from one piece that piece
/// as drawn, a line's with the wall's plane.
fn extrude_sources(roles: &[Role], pieces: &[Piece], region: Option<&Region2>, sketch: &Plane, base: &Plane, top: &Plane) -> Vec<Option<crate::FaceSource>> {
    let once = |role: &Role| roles.iter().filter(|r| *r == role).count() == 1;
    let caps = region.filter(|r| once(&Role::Start) && once(&Role::End) && numbered_segments(r) <= 4096);
    roles
        .iter()
        .map(|role| match role {
            Role::Start => {
                caps.map(|r| crate::FaceSource::ExtrudeCap { high: false, region: r.clone(), plane: Plane { origin: base.origin, x: sketch.x, y: -sketch.y } })
            }
            Role::End => caps.map(|r| crate::FaceSource::ExtrudeCap { high: true, region: r.clone(), plane: *top }),
            Role::Wall(set) if set.len() == 1 => set.first().and_then(|i| pieces.get(*i)).map(|x| {
                let plane = match x.seg {
                    Seg2::Line { a, b } => (b - a).normalized().and_then(|d| {
                        let foot = a - d * a.dot(d);
                        Plane::new(sketch.to_world(foot), sketch.dir_to_world(d), sketch.normal())
                    }),
                    _ => None,
                };
                crate::FaceSource::ExtrudeSide { segment: x.drawn, plane, coalesced: false }
            }),
            // The one wall over a whole run of pieces of one curve: named by its first piece.
            Role::Wall(set) if run_starts(pieces, set).is_some() => run_starts(pieces, set)
                .and_then(|i| pieces.get(i))
                .map(|x| crate::FaceSource::ExtrudeSide { segment: x.drawn, plane: None, coalesced: false }),
            _ => None,
        })
        .collect()
}

/// The first piece of the run of joined pieces `set` is exactly (all of it, and nothing else).
fn run_starts(pieces: &[Piece], set: &BTreeSet<usize>) -> Option<usize> {
    let (&first, &last) = (set.first()?, set.last()?);
    let run = pieces.get(first..=last)?;
    let whole = last - first + 1 == set.len()
        && run.first().is_some_and(|x| !x.joins_previous)
        && run.iter().skip(1).all(|x| x.joins_previous)
        && pieces.get(last + 1).is_none_or(|x| !x.joins_previous);
    (set.len() > 1 && whole).then_some(first)
}

fn numbered_segments(r: &Region2) -> usize {
    r.outer.segs.len() + r.holes.iter().map(|h| h.segs.len()).sum::<usize>()
}

/// A drafted extrusion of a region with holes: `outer` and `holes` the loops' pieces, `all` the
/// region's pieces in their numbering (outer, then the holes), which the walls' roles name. scx's
/// tapered extrusion takes the holes with the outline: each wall leans by the taper on the
/// material's side.
#[allow(clippy::too_many_arguments)]
pub(crate) fn extrude_drafted_with_holes(
    plane: &Plane,
    outer: &[Piece],
    holes: &[Vec<Piece>],
    all: &[Piece],
    from: f64,
    distance: f64,
    sign: f64,
    draft: Draft,
) -> Result<Body> {
    let mut loops: Vec<Piece> = outer.to_vec();
    for h in holes {
        loops.extend(h.iter().cloned());
    }
    if loops.len() != all.len() {
        return Err(KernelError::Invalid("a drafted extrusion's loops and numbering differ".into()));
    }
    let named: Vec<Piece> = loops.into_iter().zip(all).map(|(x, a)| Piece { numbers: a.numbers.clone(), ..x }).collect();
    extrude(plane, &named, None, from, distance, sign, Some(draft))
}

/// The profile `pieces` on `plane` turned `angle` radians (signed, right-handed about `axis`)
/// about the axis through `origin` (both in the plane). Segments on the axis sweep nothing.
pub(crate) fn revolve(plane: &Plane, pieces: &[Piece], origin: Vec3, axis: Vec3, angle: f64, join_arcs: bool) -> Result<Body> {
    let local = |v: Vec3| Vec2::new(v.dot(plane.x), v.dot(plane.y));
    let axis2 = solidcraft_kernel_api::Axis2 { origin: local(origin - plane.origin), dir: local(axis) };
    let sides = if join_arcs { solidcraft_kernel_api::RevolveSides::JoinArcs } else { solidcraft_kernel_api::RevolveSides::AsDrawn };
    let region = region_of(pieces)?;
    // `angle` is already turned toward the sketch normal ([`crate::build`] flips it for a
    // profile on the side where the axis turns it away): right-handed about `axis`. The held
    // kernel's revolve takes the angle as drawn and makes that same flip itself, so it is undone
    // here; flipped twice, a partial revolve would come out mirrored.
    let far = pieces
        .iter()
        .flat_map(|x| [0.0, 0.5, 1.0].map(|t| plane.to_world(x.seg.point_at(t))))
        .map(|q| {
            let w = q - origin;
            w - axis * (w.dot(axis) / axis.dot(axis))
        })
        .max_by(|a, b| a.len().total_cmp(&b.len()));
    let flipped = far.is_some_and(|radial| axis.cross(radial).dot(plane.normal()) < 0.0);
    let angle = if flipped { -angle } else { angle };
    let made = xprofile::revolve(&ScxKernel, plane, std::slice::from_ref(&region), axis2, angle, false, sides)
        .map(|r| r.and_then(|mut v| v.pop().ok_or_else(|| BackendError::Failed("scx: the revolution made no body".into()))));
    renamed("a revolution", adapter(made, "a revolution")?, Some(&numbers_of(pieces)), false)
}

fn plain_options(orientation: crate::SweepOrientation) -> SweepOptions {
    SweepOptions { orientation, twist: 0.0, scale: 1.0, rails: Vec::new(), rail_fit: crate::RailFit::Scale }
}

/// The profile `pieces` on `plane` swept along `path`, turning with it, or only moving along it
/// when `translate`.
pub(crate) fn sweep(plane: &Plane, pieces: &[Piece], path: &[crate::PathSeg], translate: bool) -> Result<Body> {
    let orientation = if translate { crate::SweepOrientation::Parallel } else { crate::SweepOrientation::Perpendicular };
    swept(plane, pieces, path, &plain_options(orientation))
}

/// The profile `region` on `plane` swept along `path` by the sweep options `ctl` (orientation,
/// twist, end scale, guide rails).
pub(crate) fn sweep_controlled(plane: &Plane, region: &NumberedRegion, path: &[crate::PathSeg], ctl: &crate::SweepControl) -> Result<Body> {
    swept(plane, &pieces(region.loops()), path, &crate::sweep_api::options(ctl))
}

fn swept(plane: &Plane, pieces: &[Piece], path: &[crate::PathSeg], options: &SweepOptions) -> Result<Body> {
    let region = region_of(pieces)?;
    let made = xsweep::sweep(&ScxKernel, plane, &region, &crate::sweep_api::spans(path), options);
    renamed("a sweep", adapter(made, "a sweep")?, Some(&numbers_of(pieces)), false)
}

/// Refused unless a loft has 1…[`crate::MAX_LOFT_RAILS`] guide rails.
pub(crate) fn check_rail_count(n: usize) -> Result<()> {
    let most = crate::MAX_LOFT_RAILS;
    if (1..=most).contains(&n) { Ok(()) } else { Err(KernelError::Invalid(format!("a loft takes 1…{most} guide rails"))) }
}

/// A loft from the section `pieces` on `plane` to `apex`: the base is the start cap, each wall
/// comes from the segment it stands on.
pub(crate) fn loft_to_point(plane: &Plane, pieces: &[Piece], apex: Vec3) -> Result<Body> {
    let made = xsweep::loft_to_point(&ScxKernel, plane, &loop_of(pieces)?, apex, &[], crate::RailFit::Scale);
    renamed("a loft to a point", adapter(made, "a loft to a point")?, Some(&numbers_of(pieces)), false)
}

/// [`loft_to_point`] with a tangent tip: a dome.
pub(crate) fn loft_to_point_tangent(plane: &Plane, pieces: &[Piece], apex: Vec3) -> Result<Body> {
    let made = xsweep::loft_to_point_tangent(&ScxKernel, plane, &loop_of(pieces)?, apex);
    renamed("a dome loft", adapter(made, "a dome loft")?, Some(&numbers_of(pieces)), false)
}

/// [`loft_to_point`] following one or two guide `rails` (polylines from the section to the apex).
pub(crate) fn loft_to_point_with_rails(plane: &Plane, pieces: &[Piece], apex: Vec3, rails: &[Vec<Vec3>], fit: crate::RailFit) -> Result<Body> {
    if rails.is_empty() || rails.len() > 2 {
        return Err(KernelError::Invalid("a loft to a point takes one or two guide rails".into()));
    }
    let made = xsweep::loft_to_point(&ScxKernel, plane, &loop_of(pieces)?, apex, rails, fit);
    renamed("a loft to a point along rails", adapter(made, "a loft to a point along rails")?, Some(&numbers_of(pieces)), false)
}

/// Whether the section's pieces lie in one half-plane through the axis: scx's screw's own test
/// (`scx_make::screw_holds_axis`).
pub(crate) fn screw_holds_axis(plane: &Plane, pieces: &[Piece], origin: Vec3, axis: Vec3) -> Result<bool> {
    let frame = frame_of(plane)?;
    with_cx(|cx| {
        let region = scx_region(pieces, cx.doc.resolution())?;
        scx_make::screw_holds_axis(&region, &frame, scx_make::ScrewAxis { origin: point(origin), direction: vector(axis) }).map_err(|e| match e {
            // A section across the axis is the user's to change, not a gap: refused as such.
            scx_make::MakeError::Refused(scx_make::Refusal::Screw(scx_make::ScrewFault::Axis { .. })) => {
                KernelError::Invalid(format!("the profile crosses the axis: {e}"))
            }
            e => refused("scx_make::screw_holds_axis", e),
        })
    })
}

/// The profile `pieces` on `plane` carried by a screw motion about the axis through `origin`
/// along `axis`: `turns` right-handed turns, rising `pitch` per turn.
pub(crate) fn screw(plane: &Plane, pieces: &[Piece], origin: Vec3, axis: Vec3, pitch: f64, turns: f64) -> Result<Body> {
    screw_radial(plane, pieces, origin, axis, pitch, turns, &[], false)
}

/// [`screw`] with the profile moved `offset(t)` mm off the axis at turn t (negative: towards it),
/// piecewise linear through `law`'s (turn, offset) pairs: a groove fading over a runout.
#[allow(clippy::too_many_arguments)]
pub(crate) fn screw_radial(
    plane: &Plane,
    pieces: &[Piece],
    origin: Vec3,
    axis: Vec3,
    pitch: f64,
    turns: f64,
    law: &[(f64, f64)],
    continuous_flanks: bool,
) -> Result<Body> {
    let region = region_of(pieces)?;
    let helix = solidcraft_kernel_api::Helix { origin, axis, pitch, turns, law: (!law.is_empty()).then_some(law), continuous_flanks };
    let made = xsweep::sweep_helix(&ScxKernel, plane, &region, &helix);
    renamed("a screw sweep", adapter(made, "a screw sweep")?, Some(&numbers_of(pieces)), false)
}

/// Directions of travel read along each path segment, to find the nearest point.
const CROSSING_SAMPLES: usize = 32;

/// Which segment of `path` holds the point nearest `q`, and how far (0…1) along it.
pub(crate) fn nearest_on_chain(path: &[crate::PathSeg], q: Vec3) -> Option<(usize, f64)> {
    let mut best: Option<(usize, f64, f64)> = None;
    for (k, s) in path.iter().enumerate() {
        let dist = |f: f64| seg_at(s, f).map_or(f64::INFINITY, |(p, _)| p.dist(q));
        let n = CROSSING_SAMPLES as f64;
        let Some(i) = (0..=CROSSING_SAMPLES).min_by(|a, b| dist(*a as f64 / n).total_cmp(&dist(*b as f64 / n))) else { continue };
        let (mut lo, mut hi) = (((i as f64) - 1.0).max(0.0) / n, ((i as f64) + 1.0).min(n) / n);
        for _ in 0..60 {
            let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if dist(a) < dist(b) {
                hi = b;
            } else {
                lo = a;
            }
        }
        let f = 0.5 * (lo + hi);
        if let Some((p, _)) = seg_at(s, f)
            && best.is_none_or(|(_, _, d)| p.dist(q) < d)
        {
            best = Some((k, f, p.dist(q)));
        }
    }
    best.map(|(k, f, _)| (k, f))
}

/// The point `f` (0…1) of the way along a path segment by length, and the unit direction of travel
/// there.
fn seg_at(s: &crate::PathSeg, f: f64) -> Option<(Vec3, Vec3)> {
    match *s {
        crate::PathSeg::Line { a, b } => Some((a.lerp(b, f), (b - a).normalized()?)),
        crate::PathSeg::Arc { a, center, axis, angle } => {
            let k = axis.normalized()?;
            let q = crate::build::rotate_about(a, center, k, angle * f);
            Some((q, (k.cross(q - center) * angle.signum()).normalized()?))
        }
        // The parameter whose length from the start is that share of the curve's.
        crate::PathSeg::Curve { plane, seg } => {
            let want = seg.length() * f;
            let (mut lo, mut hi) = (0.0f64, 1.0f64);
            for _ in 0..48 {
                let t = 0.5 * (lo + hi);
                if seg.split_at(t).0.length() < want {
                    lo = t;
                } else {
                    hi = t;
                }
            }
            let t = 0.5 * (lo + hi);
            Some((plane.to_world(seg.point_at(t)), plane.dir_to_world(seg.derivative(t)).normalized()?))
        }
        crate::PathSeg::Bezier(b) => b.along(f),
    }
}
