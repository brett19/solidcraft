//! Sketch-based solids: extrude (every variant) and revolve, from SolidCraft profiles (`Region2`) on a plane.
//!
//! Each function answers the `HeldKernel`/`HeldBody` method of its name; `None` falls back to
//! solidcore (counted).
//!
//! The profile is planned as solidcore plans it (`solidcraft_kernel::numbered`: segments numbered
//! per region, outer loop then holes, loops oriented, collinear lines joined where the caller
//! asks), handed to scx as a `scx_planar::Region` in a frame on the sketch plane, and built by
//! `scx_make::extrude` / `scx_make::revolve` / `scx_taper::extrude`. scx names each face by its
//! role (the wall of each segment, the caps), which gives the body the history solidcore gives
//! its own (`FaceOrigin::Profile { segment }`, `FaceOrigin::Cap { end }`, every edge new): the
//! router names the faces' construction sources from it.
//!
//! What scx builds differently from solidcore is refused, not returned: a wall over a run of
//! free-form pieces joined as one curve, arcs of one circle that scx joins into one wall where
//! solidcore keeps a face each, circles whose seams cannot all be put where solidcore puts them.

mod convert;

use crate::gaps::{Gap, unported};
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::Arc;

use scx_brep::FaceId;
use scx_num::frame::Frame;
use scx_num::units::Length;
use scx_planar::{Region, Segment};
use solidcraft_kernel::numbered::{NumberedLoop, NumberedRegion, number_regions};
use solidcraft_kernel_api::record::brep::history::{Change, FaceOrigin, FaceProv};
use solidcraft_kernel_api::{
    Axis2, BackendError, DraftCorner, ExtrudeSides, HeldBody, HeldHistory, Plane, Region2, RevolveSides, Seg2, Taper, Vec2, Vec3,
};
use solidcraft_math::prelude::*;

use crate::{ScxBody, ScxKernel, held, point, vector, with_cx};
use convert::Map2;

fn invalid(what: impl Into<String>) -> BackendError {
    BackendError::Invalid(what.into())
}

/// A finite, orthonormal sketch frame (solidcore's `build::frame_ok`).
fn frame_ok(plane: &Plane) -> bool {
    plane.origin.is_finite()
        && plane.x.is_finite()
        && plane.y.is_finite()
        && (plane.x.len2() - 1.).abs() <= 1e-8
        && (plane.y.len2() - 1.).abs() <= 1e-8
        && plane.x.dot(plane.y).abs() <= 1e-8
}

fn finite(x: f64, what: &str) -> Result<f64, BackendError> {
    if x.is_finite() && x.abs() < 1e7 { Ok(x) } else { Err(invalid(format!("{what} = {x}"))) }
}

/// Solidcore's `build::region_ok`.
fn region_ok(r: &Region2) -> Result<(), BackendError> {
    if r.area().abs() < 1e-9 {
        return Err(invalid("profile has no area"));
    }
    Ok(())
}

fn numbered(r: &Region2) -> Result<NumberedRegion, BackendError> {
    number_regions(std::slice::from_ref(r)).pop().ok_or_else(|| invalid("profile"))
}

/// The profile segments `loops` sweep, as scx's region in the frame `map` places, each segment's
/// numbers beside it in the order given.
struct Planned {
    region: Region,
    numbers: Vec<Vec<Vec<usize>>>,
}

fn plan(loops: &[&NumberedLoop], map: &Map2) -> Result<Planned, BackendError> {
    let mut segs: Vec<Vec<Segment>> = Vec::with_capacity(loops.len());
    let mut numbers = Vec::with_capacity(loops.len());
    for l in loops {
        segs.push(l.lp.segs.iter().map(|s| convert::segment(s, map)).collect::<Result<_, _>>()?);
        numbers.push((0..l.lp.segs.len()).map(|i| l.numbers(i).to_vec()).collect());
    }
    let mut it = segs.into_iter();
    let outer = it.next().ok_or_else(|| invalid("a profile with no loop"))?;
    let region = Region::new(outer, it.collect(), scx_num::units::Resolution::default())
        .map_err(|e| unported(Gap::ScxRefuses, format!("scx_planar::Region::new refuses a profile solidcore takes ({e})")))?;
    Ok(Planned { region, numbers })
}

/// The face provenance of each record face of `body` from scx's roles, as solidcore's history
/// of a body made from a profile: every face generated, every edge new.
fn history(body: &ScxBody, roles: &HashMap<FaceId, FaceProv>) -> Result<HeldHistory, BackendError> {
    let faces = body
        .face_of_record
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let prov = f.and_then(|f| roles.get(&f)).cloned();
            prov.map(|p| (i as u64, p)).ok_or_else(|| BackendError::Failed(format!("scx profile solid: record face {i} has no role")))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let edges = (0..body.edge_of_record.len()).map(|j| (j as u64, Vec::new())).collect();
    Ok(HeldHistory { operands: 0, faces, edges })
}

fn profile_prov(numbers: &[usize]) -> FaceProv {
    let mut n = numbers.to_vec();
    n.sort_unstable();
    n.dedup();
    FaceProv { origins: n.into_iter().map(|segment| FaceOrigin::Profile { segment }).collect(), change: Change::Generated }
}

fn cap_prov(end: bool) -> FaceProv {
    FaceProv { origins: vec![FaceOrigin::Cap { end }], change: Change::Generated }
}

fn hold(body: scx_brep::Brep, roles: &HashMap<FaceId, FaceProv>) -> Result<Arc<dyn HeldBody>, BackendError> {
    let mut b = ScxBody::hold(body)?;
    b.history = Some(history(&b, roles)?);
    Ok(held(b))
}

/// The roles of an extrusion's (or tapered extrusion's) faces.
fn wall_roles(
    walls: &[Vec<FaceId>],
    numbers: &[Vec<Vec<usize>>],
    start: FaceId,
    end: Option<FaceId>,
) -> Result<HashMap<FaceId, FaceProv>, BackendError> {
    let mut roles: HashMap<FaceId, FaceProv> = HashMap::new();
    let mut put = |f: FaceId, p: FaceProv| {
        if roles.insert(f, p).is_some() { Err(unported(Gap::Profiles, "one scx face for two profile roles")) } else { Ok(()) }
    };
    put(start, cap_prov(false))?;
    if let Some(end) = end {
        put(end, cap_prov(true))?;
    }
    for (l, ws) in walls.iter().enumerate() {
        for (i, w) in ws.iter().enumerate() {
            let n = numbers.get(l).and_then(|l| l.get(i)).ok_or_else(|| BackendError::Failed("scx extrude: more walls than segments".into()))?;
            put(*w, profile_prov(n))?;
        }
    }
    Ok(roles)
}

/// A whole circle's seam angle shared by every whole circle of `loops` (the frame's x axis is
/// turned there, as scx seams its circles on its frame's x axis); refused where two differ.
fn seam_angle(loops: &[&NumberedLoop]) -> Result<f64, BackendError> {
    let starts: Vec<f64> = loops.iter().flat_map(|l| l.lp.segs.iter().filter_map(convert::circle_start)).collect();
    let Some(&first) = starts.first() else { return Ok(0.0) };
    let same = |a: f64| {
        let d = (a - first).rem_euclid(TAU);
        d.min(TAU - d) <= 1e-12
    };
    if starts.iter().all(|a| same(*a)) {
        Ok(first)
    } else {
        Err(unported(
            Gap::CircleSeamAngle,
            "scx_planar::Segment::Circle is seamed on the frame's x axis: whole circles of one profile seamed at different angles cannot all keep solidcore's seams (needs a seam angle on Segment::Circle)",
        ))
    }
}

/// Refused when two neighbouring free-form segments of a loop are pieces of one curve: solidcore
/// sweeps the run into one wall over one B-spline, scx one wall per segment.
fn refuse_free_form_runs(loops: &[&NumberedLoop], one_curve: &dyn Fn(&Seg2, &Seg2) -> bool) -> Result<(), BackendError> {
    let joins = |s: &Seg2, t: &Seg2| convert::free_form_degree(s).is_some_and(|d| convert::free_form_degree(t) == Some(d)) && one_curve(s, t);
    for l in loops {
        let n = l.lp.segs.len();
        for i in 0..n {
            if let (Some(s), Some(t)) = (l.lp.segs.get((i + n - 1) % n), l.lp.segs.get(i))
                && n > 1
                && joins(s, t)
            {
                return Err(unported(
                    Gap::WallOverRun,
                    "no wall over a run of free-form pieces of one curve (an ellipse's quarters, a spline's spans) joined as one B-spline: scx_make::extrude/revolve make one wall per segment",
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn extrude(
    _k: &ScxKernel,
    plane: &Plane,
    regions: &[Region2],
    start: f64,
    end: f64,
    sides: ExtrudeSides<'_>,
) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    Some((|| {
        if !frame_ok(plane) {
            return Err(invalid("extrude frame is not finite and orthonormal"));
        }
        let (start, end) = (finite(start, "start")?, finite(end, "end")?);
        let (lo, hi) = if end >= start { (start, end) } else { (end, start) };
        if hi - lo < 1e-6 {
            return Err(invalid("extrude distance is zero"));
        }
        if regions.is_empty() {
            return Err(invalid("no profile selected"));
        }
        let one_curve = match sides {
            ExtrudeSides::AsDrawn => None,
            ExtrudeSides::Whole(f) => Some(f),
        };
        regions.iter().map(|r| extrude_region(plane, r, lo, hi, one_curve)).collect()
    })())
}

fn extrude_region(
    plane: &Plane,
    r: &Region2,
    lo: f64,
    hi: f64,
    one_curve: Option<&dyn Fn(&Seg2, &Seg2) -> bool>,
) -> Result<Arc<dyn HeldBody>, BackendError> {
    region_ok(r)?;
    let mut n = numbered(r)?.oriented();
    if let Some(one_curve) = one_curve {
        n = n.map_loops(|l| l.merged_lines(solidcraft_kernel::build::continues_straight));
        let loops: Vec<&NumberedLoop> = n.loops().collect();
        refuse_free_form_runs(&loops, one_curve)?;
    }
    let loops: Vec<&NumberedLoop> = n.loops().collect();
    let theta = seam_angle(&loops)?;
    let map = Map2::turned(theta);
    let planned = plan(&loops, &map)?;
    let (s, c) = theta.sin_cos();
    let x = plane.x * c + plane.y * s;
    let z = plane.x.cross(plane.y);
    let frame = Frame::new(point(arr(plane.origin)), vector(arr(z)), vector(arr(x))).ok_or_else(|| invalid("extrude frame"))?;
    let span = scx_make::Span::new(Length::from_mm(lo), Length::from_mm(hi));
    let made = with_cx(|cx| scx_make::extrude(&planned.region, &frame, span, cx))
        .map_err(|e| unported(Gap::ScxRefuses, format!("scx_make::extrude: {e}")))?;
    let roles = wall_roles(&made.faces.walls, &planned.numbers, made.faces.start, Some(made.faces.end))?;
    hold(made.body, &roles)
}

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The material of overlapping regions merged needs a planar union of the regions with the
/// segments each piece came from; solidcore's own path extrudes the merged regions through the
/// router (so on scx) and unites them there. Not taken here.
pub(crate) fn extrude_material(
    _k: &ScxKernel,
    _plane: &Plane,
    _regions: &[Region2],
    _start: f64,
    _end: f64,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    Some(Err(unported(Gap::PlanarUnionSources, "extrude regions that meet as one body: scx_planar::boolean_with_sources then scx_make::extrude")))
}

pub(crate) fn extrude_tapered(_k: &ScxKernel, plane: &Plane, region: &Region2, taper: &Taper) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    Some((|| {
        let (from, to, foot, angle) =
            (finite(taper.from, "start")?, finite(taper.to, "distance")?, finite(taper.foot, "foot")?, finite(taper.angle, "taper")?);
        if !frame_ok(plane) {
            return Err(invalid("extrude frame is not finite and orthonormal"));
        }
        if to - from <= 1e-6 {
            return Err(invalid("extrude distance is zero"));
        }
        if !(0.0..(to - from) * 0.5).contains(&foot) {
            return Err(invalid(format!("taper foot = {foot}")));
        }
        if angle.abs() >= std::f64::consts::FRAC_PI_2 - 1e-3 {
            return Err(invalid("taper must be between −90° and 90°"));
        }
        region_ok(region)?;
        if from != 0.0 {
            return Err(unported(
                Gap::TaperFromFoot,
                "scx_taper::extrude takes the region as the section at the span's start: a tapered extrusion whose profile section lies inside or outside its span (Taper.from != 0) needs the section height as an input",
            ));
        }
        if foot > 0.0 {
            return Err(unported(Gap::TaperFromFoot, "scx_taper::extrude has no straight foot below the slope (Taper.foot > 0)"));
        }
        if angle == 0.0 {
            return Err(unported(Gap::Profiles, "a tapered extrusion with no taper (solidcore builds it as a prism)"));
        }
        let n = numbered(region)?.oriented().map_loops(|l| l.merged_lines(solidcraft_kernel::build::continues_straight));
        let loops: Vec<&NumberedLoop> = n.loops().collect();
        if loops.iter().any(|l| l.lp.segs.iter().any(|s| convert::free_form_degree(s).is_some())) {
            return Err(unported(
                Gap::Profiles,
                "a tapered extrusion of conics or splines: not compared against solidcore's drafted NURBS walls yet (adapter)",
            ));
        }
        let theta = seam_angle(&loops)?;
        let map = Map2::turned(theta);
        let planned = plan(&loops, &map)?;
        let (s, c) = theta.sin_cos();
        let x = plane.x * c + plane.y * s;
        let z = plane.x.cross(plane.y);
        let frame = Frame::new(point(arr(plane.origin)), vector(arr(z)), vector(arr(x))).ok_or_else(|| invalid("extrude frame"))?;
        let sign = if taper.dir_sign < 0.0 { -1.0 } else { 1.0 };
        let span = scx_make::Span::new(Length::from_mm(0.0), Length::from_mm(sign * to));
        let corner = match taper.corner {
            DraftCorner::PreserveCurvature => scx_planar::Corner::Extend,
            DraftCorner::Tangent => scx_planar::Corner::Tangent,
            DraftCorner::Round => scx_planar::Corner::Round,
        };
        // solidcore's taper grows the section; scx's positive angle narrows it.
        let t = scx_taper::Taper::new(-angle, corner);
        let made = with_cx(|cx| scx_taper::extrude(&planned.region, &frame, span, t, cx))
            .map_err(|e| unported(Gap::ScxRefuses, format!("scx_taper::extrude: {e}")))?;
        let end = match made.faces.ends[..] {
            [e] => e,
            [] => {
                return Err(unported(
                    Gap::Profiles,
                    "scx_taper::extrude closed the walls to an apex or ridge below the end: not compared against solidcore",
                ));
            }
            _ => return Err(unported(Gap::Profiles, "scx_taper::extrude split the section into several end caps: not compared against solidcore")),
        };
        let mut roles = wall_roles(&made.faces.walls, &planned.numbers, made.faces.start, Some(end))?;
        // A corner rule's wall comes from no profile segment in solidcore's history.
        for (_, f) in &made.faces.corners {
            roles.insert(*f, FaceProv { origins: Vec::new(), change: Change::Generated });
        }
        hold(made.body, &roles)
    })())
}

/// How near the axis (mm) a profile corner between two lines goes onto it (solidcore's
/// `build::AXIS_SNAP`).
const AXIS_SNAP: f64 = 1e-4;

pub(crate) fn revolve(
    _k: &ScxKernel,
    plane: &Plane,
    regions: &[Region2],
    axis: Axis2,
    angle: f64,
    _whole: bool,
    sides: RevolveSides<'_>,
) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    Some((|| {
        let angle = finite(angle, "angle")?;
        if angle.abs() < 1e-6 {
            return Err(invalid("revolve angle is zero"));
        }
        let d = axis.dir.normalized().ok_or_else(|| invalid("revolve axis has no direction"))?;
        if regions.is_empty() {
            return Err(invalid("no profile selected"));
        }
        if !frame_ok(plane) {
            return Err(invalid("revolve frame is not finite and orthonormal"));
        }
        regions.iter().map(|r| revolve_region(plane, r, axis.origin, d, angle, sides)).collect()
    })())
}

fn revolve_region(
    plane: &Plane,
    r: &Region2,
    axis_origin: Vec2,
    d: Vec2,
    angle: f64,
    sides: RevolveSides<'_>,
) -> Result<Arc<dyn HeldBody>, BackendError> {
    region_ok(r)?;
    let o = plane.to_world(axis_origin);
    let axis = plane.dir_to_world(d);
    // Points on the axis go exactly onto it, as solidcore's revolve puts them.
    let curved_ends: Vec<Vec2> =
        r.loops().flat_map(|l| &l.segs).filter(|s| !matches!(s, Seg2::Line { .. })).flat_map(|s| [s.start(), s.end()]).collect();
    let snap = |p: Vec2| {
        let along = (p - axis_origin).dot(d);
        let q = axis_origin + d * along;
        let reach = if curved_ends.iter().any(|c| c.dist(p) < 1e-9) { 1e-7 } else { AXIS_SNAP };
        if p.dist(q) < reach { q } else { p }
    };
    let snap_loop = |l: &solidcraft_kernel_api::Loop2| solidcraft_kernel_api::Loop2 {
        segs: l
            .segs
            .iter()
            .map(|s| match *s {
                Seg2::Line { a, b } => Seg2::Line { a: snap(a), b: snap(b) },
                other => other,
            })
            .collect(),
    };
    let snapped = Region2 { outer: snap_loop(&r.outer), holes: r.holes.iter().map(snap_loop).collect() };
    let on_axis = |p: Vec2| d.cross(p - axis_origin).abs() < 1e-9;
    let axis_run = |s: &Seg2, t: &Seg2| {
        let (a, b, c) = (s.start(), s.end(), t.end());
        on_axis(a) && on_axis(b) && on_axis(c) && (b - a).dot(c - b) > 0.0
    };
    let given = numbered(&snapped)?.map_loops(|l| l.merged_lines(axis_run));
    // The side of the axis the profile is on: its point farthest from the axis.
    let (mut neg, mut pos) = (false, false);
    let mut far = (0.0, r.centroid());
    for p in given.outer.lp.polyline(1e-3).iter() {
        let s = d.cross(*p - axis_origin);
        neg |= s < -1e-7;
        pos |= s > 1e-7;
        if s.abs() > far.0 {
            far = (s.abs(), *p);
        }
    }
    if neg && pos {
        return Err(invalid("the profile crosses the revolve axis"));
    }
    let c = plane.to_world(far.1);
    let radial = (c - o) - axis * (c - o).dot(axis);
    let normal = plane.x.cross(plane.y);
    let angle = if axis.cross(radial).dot(normal) < 0.0 { -angle } else { angle };
    let (k, turn) = if angle < 0.0 { (axis * -1.0, -angle) } else { (axis, angle) };
    let turn = turn.min(TAU);
    let x = radial.normalized().ok_or_else(|| unported(Gap::Profiles, "a revolve profile with no point off its axis"))?;
    let n = given.oriented();
    let loops: Vec<&NumberedLoop> = n.loops().collect();
    if let RevolveSides::JoinFreeForm(one_curve) = sides {
        refuse_free_form_runs(&loops, one_curve)?;
    }
    // Sketch coordinates onto the frame's: x from the axis toward the profile, y along the axis.
    let px = axis_origin;
    let m = [[plane.x.dot(x), plane.y.dot(x)], [plane.x.dot(k), plane.y.dot(k)]];
    let map = Map2 { m, o: [-(m[0][0] * px.x + m[0][1] * px.y), -(m[1][0] * px.x + m[1][1] * px.y)] };
    // scx seams a whole circle at `centre + (r, 0)` in the frame: it must be where solidcore's
    // starts.
    for l in &loops {
        for s in &l.lp.segs {
            if let (Some(seam), Seg2::Arc { center, radius, .. }) = (convert::circle_seam(s), s) {
                let (a, b) = (map.at(seam), map.at(*center));
                if (a[1] - b[1]).abs() > 1e-9 * (1.0 + radius) || a[0] < b[0] {
                    return Err(unported(
                        Gap::CircleSeamAngle,
                        "scx_planar::Segment::Circle is seamed on the frame's x axis, away from the revolve axis: a whole circle seamed elsewhere cannot keep solidcore's seam (needs a seam angle on Segment::Circle)",
                    ));
                }
            }
        }
    }
    let planned = plan(&loops, &map)?;
    let frame = Frame::new(point(arr(o)), vector(arr(x.cross(k))), vector(arr(x))).ok_or_else(|| invalid("revolve frame"))?;
    let full = turn >= TAU - 1e-9;
    let t = if full { scx_make::Turn::Full } else { scx_make::Turn::Partial { from: 0.0, to: turn } };
    let made =
        with_cx(|cx| scx_make::revolve(&planned.region, &frame, t, cx)).map_err(|e| unported(Gap::ScxRefuses, format!("scx_make::revolve: {e}")))?;
    // Each wall's segments: scx joins arcs of one circle meeting end to end into one wall.
    let mut walls: HashMap<FaceId, Vec<usize>> = HashMap::new();
    let mut count: HashMap<FaceId, usize> = HashMap::new();
    for (l, ws) in made.faces.walls.iter().enumerate() {
        for (i, w) in ws.iter().enumerate() {
            let numbers =
                planned.numbers.get(l).and_then(|l| l.get(i)).ok_or_else(|| BackendError::Failed("scx revolve: more walls than segments".into()))?;
            match *w {
                // A revolve never names a buried wall (scx_make::Wall::Buried is a sweep's).
                scx_make::Wall::OnAxis | scx_make::Wall::Buried => {}
                scx_make::Wall::Face(f) => {
                    walls.entry(f).or_default().extend(numbers);
                    *count.entry(f).or_default() += 1;
                }
                scx_make::Wall::Split { .. } => {
                    return Err(unported(
                        Gap::RevolveOptions,
                        "scx_make::revolve splits a segment touching the axis inside itself into two walls: not compared against solidcore's one",
                    ));
                }
            }
        }
    }
    // Which neighbouring segments solidcore joins: arcs of one circle where it joins arcs, none
    // otherwise.
    let joined_by_scx = count.values().any(|c| *c > 1);
    let join_arcs = matches!(sides, RevolveSides::JoinArcs);
    let arc_runs = loops.iter().any(|l| {
        let n = l.lp.segs.len();
        n > 1 && (0..n).any(|i| matches!((l.lp.segs.get(i), l.lp.segs.get((i + 1) % n)), (Some(s), Some(t)) if convert::same_circle(s, t)))
    });
    if joined_by_scx && !join_arcs {
        return Err(unported(
            Gap::RevolveOptions,
            "scx_make::revolve always joins arcs of one circle into one wall: solidcore keeps a face per arc here (needs a no-join option)",
        ));
    }
    if join_arcs && arc_runs && !joined_by_scx {
        return Err(unported(Gap::RevolveOptions, "scx_make::revolve did not join arcs of one circle that solidcore joins"));
    }
    let mut roles: HashMap<FaceId, FaceProv> = walls.iter().map(|(f, n)| (*f, profile_prov(n))).collect();
    if let Some(s) = made.faces.start {
        roles.insert(s, cap_prov(false));
    }
    if let Some(e) = made.faces.end {
        roles.insert(e, cap_prov(true));
    }
    hold(made.body, &roles)
}
