//! The router's bodies from profiles, as `solidcraft_kernel::profiles`: a profile of curves in
//! space revolved or extruded, a sheet of planar faces, a ball, the pieces an scx curve gives a
//! profile, and a planar segment's Bézier spans.

use scx_num::extent1d::Extent1d;
use scx_num::math::Affine;
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::affine::Matrix;
use solidcraft_geom::prelude::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

pub use solidcraft_kernel_api::profiles::{ProfileCurve, ProfileRefused};

use crate::body::Body;
use crate::scx::gaps::Gap;

/// The largest coordinate a profile's body may reach (mm).
pub const MAX_COORD: f64 = 1e9;

fn refused(e: impl std::fmt::Display) -> ProfileRefused {
    ProfileRefused(e.to_string())
}

/// How far a profile's points may lie off its plane, and its curves' ends apart, and still be one
/// plane and one loop (mm): scx's zone.
const PROFILE_TOL: f64 = scx_num::consts::ZONE_DEFAULT;

/// A profile curve's points for finding its plane: a line's ends, an arc's centre and points,
/// a NURBS curve's control points (its hull).
fn curve_points(c: &ProfileCurve) -> Vec<Vec3> {
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    match c {
        ProfileCurve::Line { start, end } => vec![v(*start), v(*end)],
        ProfileCurve::Arc { center, axis, reference, radius, start, end } => {
            let (c, k, r) = (v(*center), v(*axis), v(*reference));
            let at = |t: f64| c + (r * t.cos() + k.cross(r) * t.sin()) * *radius;
            vec![c, at(*start), at(*end), at(0.5 * (start + end))]
        }
        ProfileCurve::Nurbs { points, .. } => points.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
    }
}

/// The plane of `profile`: square to `normal` when given (an extrusion's direction), else to an
/// arc's axis, else through its points. Refused when its points are not in that plane.
fn profile_plane(profile: &[ProfileCurve], normal: Option<Vec3>) -> Result<Plane, ProfileRefused> {
    let pts: Vec<Vec3> = profile.iter().flat_map(curve_points).collect();
    let Some(&o) = pts.first() else { return Err(refused("the profile has no curves")) };
    if pts.iter().any(|p| !p.is_finite()) {
        return Err(refused("the profile has numbers that are not finite"));
    }
    let arc_axis = profile.iter().find_map(|c| match c {
        ProfileCurve::Arc { axis, .. } => Some(Vec3::new(axis[0], axis[1], axis[2])),
        _ => None,
    });
    let n = match (normal, arc_axis) {
        (Some(n), _) | (None, Some(n)) => n,
        (None, None) => {
            // The farthest point from the first, then the point farthest from that line.
            let far = pts.iter().copied().max_by(|a, b| a.dist(o).total_cmp(&b.dist(o))).unwrap_or(o);
            let u = far - o;
            pts.iter().map(|p| u.cross(*p - o)).max_by(|a, b| a.len().total_cmp(&b.len())).unwrap_or(Vec3::ZERO)
        }
    };
    let no_plane = || refused("the profile does not span a plane");
    let n = n.normalized().ok_or_else(no_plane)?;
    let x = n.any_perp().normalized().ok_or_else(no_plane)?;
    let plane = Plane::new(o, x, n.cross(x)).ok_or_else(no_plane)?;
    if let Some(off) = pts.iter().map(|p| plane.height(*p).abs()).find(|h| *h > PROFILE_TOL) {
        return Err(match normal {
            Some(_) => refused(super::unported(Gap::ObliqueProfile, format!("extrude_curves: a profile point {off:e} mm off the plane square to the direction"))),
            None => refused(format!("the profile is not planar: a point {off:e} mm off its plane")),
        });
    }
    Ok(plane)
}

/// A clamped NURBS curve's Bézier spans, each its control points and weights, by knot insertion.
fn bezier_spans(degree: usize, points: &[[f64; 4]], knots: &[f64]) -> Option<Vec<Vec<[f64; 4]>>> {
    let p = degree;
    if p == 0 || points.len() <= p || knots.len() != points.len() + p + 1 || points.iter().any(|q| !(q[3] > 0.0)) {
        return None;
    }
    // Homogeneous control points (x w, y w, z w, w).
    let mut ctrl: Vec<[f64; 4]> = points.iter().map(|q| [q[0] * q[3], q[1] * q[3], q[2] * q[3], q[3]]).collect();
    let mut kv = knots.to_vec();
    let (lo, hi) = (*kv.get(p)?, *kv.get(kv.len() - p - 1)?);
    if kv[..=p].iter().any(|&k| k != lo) || kv[kv.len() - p - 1..].iter().any(|&k| k != hi) {
        return None;
    }
    let mut inner: Vec<f64> = kv.iter().copied().filter(|&u| u > lo && u < hi).collect();
    inner.dedup();
    for u in inner {
        let have = kv.iter().filter(|&&k| k == u).count();
        for _ in have..p {
            // Insert u once (Boehm): the new points between k - p + 1 and k.
            let k = kv.iter().rposition(|&x| x <= u)?;
            let mut next: Vec<[f64; 4]> = Vec::with_capacity(ctrl.len() + 1);
            for i in 0..=ctrl.len() {
                if i + p <= k {
                    next.push(*ctrl.get(i)?);
                } else if i > k {
                    next.push(*ctrl.get(i - 1)?);
                } else {
                    let (ki, kip) = (*kv.get(i)?, *kv.get(i + p)?);
                    let a = if kip > ki { (u - ki) / (kip - ki) } else { 0.0 };
                    let (c0, c1) = (ctrl.get(i.checked_sub(1)?)?, ctrl.get(i)?);
                    next.push(std::array::from_fn(|j| (1.0 - a) * c0[j] + a * c1[j]));
                }
            }
            ctrl = next;
            kv.insert(k + 1, u);
        }
    }
    let mut spans = Vec::new();
    let mut i = 0;
    while i + p < ctrl.len() {
        spans.push(ctrl.get(i..=i + p)?.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3], h[3]]).collect());
        i += p;
    }
    Some(spans)
}

/// A Bézier span in the plane's coordinates as a profile segment: a line, a conic, a cubic or a
/// Bézier of higher degree. A rational span other than a conic is the gap.
fn span_seg(plane: &Plane, span: &[[f64; 4]]) -> Result<Seg2, ProfileRefused> {
    let pts: Vec<Vec2> = span.iter().map(|q| plane.to_local(Vec3::new(q[0], q[1], q[2]))).collect();
    let w0 = span.first().map_or(1.0, |q| q[3]);
    let rational = span.iter().any(|q| (q[3] - w0).abs() > 1e-12 * w0.abs());
    match (pts.as_slice(), span) {
        ([a, b], _) => Ok(Seg2::Line { a: *a, b: *b }),
        ([a, apex, b], [wa, w, wb]) => {
            // End weights 1: the apex weight w1 / sqrt(w0 w2) is the same conic.
            let w = if rational { w[3] / (wa[3] * wb[3]).sqrt() } else { 1.0 };
            if !(w.is_finite() && w > 0.0) {
                return Err(refused("a conic span with weights that are not positive"));
            }
            Ok(Seg2::Conic { a: *a, apex: *apex, b: *b, w })
        }
        _ if rational => Err(refused(super::unported(
            Gap::Helper,
            format!("a rational NURBS profile curve of degree {}: scx's planar profile takes conics and polynomial Béziers", pts.len().saturating_sub(1)),
        ))),
        ([p0, p1, p2, p3], _) => Ok(Seg2::Cubic { p0: *p0, p1: *p1, p2: *p2, p3: *p3 }),
        _ if pts.len() <= solidcraft_values::MAX_BEZIER_CTRL => {
            let mut p = [Vec2::ZERO; solidcraft_values::MAX_BEZIER_CTRL];
            for (slot, q) in p.iter_mut().zip(&pts) {
                *slot = *q;
            }
            Ok(Seg2::Bezier { n: u8::try_from(pts.len() - 1).unwrap_or(u8::MAX), p })
        }
        _ => Err(refused(format!("a profile curve of degree {}, past the highest a profile takes", pts.len().saturating_sub(1)))),
    }
}

/// A profile curve in the plane's coordinates, as the segments that are it.
fn plane_segs(plane: &Plane, c: &ProfileCurve) -> Result<Vec<Seg2>, ProfileRefused> {
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    Ok(match c {
        ProfileCurve::Line { start, end } => vec![Seg2::Line { a: plane.to_local(v(*start)), b: plane.to_local(v(*end)) }],
        ProfileCurve::Arc { center, axis, reference, radius, start, end } => {
            let (k, r) = (v(*axis), v(*reference));
            let along = k.dot(plane.normal()) / k.len();
            if !(along.is_finite() && (along.abs() - 1.0).abs() <= 1e-9) {
                return Err(refused("an arc of the profile does not lie in its plane"));
            }
            let phi = r.dot(plane.y).atan2(r.dot(plane.x));
            let (s, sweep) = if along > 0.0 { (phi + start, end - start) } else { (phi - start, start - end) };
            vec![Seg2::Arc { center: plane.to_local(v(*center)), radius: *radius, start: s, sweep }]
        }
        ProfileCurve::Nurbs { degree, points, knots } => {
            let spans = bezier_spans(*degree, points, knots).ok_or_else(|| refused("a NURBS profile curve that is not clamped and valid"))?;
            spans.iter().map(|s| span_seg(plane, s)).collect::<Result<_, _>>()?
        }
    })
}

/// `seg` with its start (`at_end` false) or end moved to `p`: a line's, conic's or Bézier's end
/// point; `None` for an arc, whose ends are set by its angles.
fn moved_end(seg: &Seg2, at_end: bool, p: Vec2) -> Option<Seg2> {
    let mut s = *seg;
    match &mut s {
        Seg2::Line { a, b } | Seg2::Conic { a, b, .. } => *(if at_end { b } else { a }) = p,
        Seg2::Cubic { p0, p3, .. } => *(if at_end { p3 } else { p0 }) = p,
        Seg2::Bezier { n, p: ctrl } => *ctrl.get_mut(if at_end { usize::from(*n) } else { 0 })? = p,
        Seg2::Arc { .. } => return None,
    }
    Some(s)
}

/// The loop's joints closed exactly: at each, the end that can move (a line's, a conic's, a
/// Bézier's, not an arc's) goes onto the other. The gaps are within the profile's tolerance; a
/// fitted curve ending a few microns past the axis line it meets would otherwise cross it.
fn closed_joints(lp: &mut Loop2) {
    let n = lp.segs.len();
    if n < 2 {
        return;
    }
    for i in 0..n {
        let j = (i + 1) % n;
        let (Some(&s), Some(&t)) = (lp.segs.get(i), lp.segs.get(j)) else { return };
        let (end, start) = (s.end(), t.start());
        if end == start {
            continue;
        }
        // A free-form end moves onto a line's or an arc's; between two of a kind, the later one moves.
        let free = |x: &Seg2| matches!(x, Seg2::Conic { .. } | Seg2::Cubic { .. } | Seg2::Bezier { .. });
        let moved = if free(&s) && !free(&t) { moved_end(&s, true, start).map(|x| (i, x)) } else { None };
        if let Some((k, x)) = moved.or_else(|| moved_end(&t, false, end).map(|x| (j, x))).or_else(|| moved_end(&s, true, start).map(|x| (i, x)))
            && let Some(slot) = lp.segs.get_mut(k)
        {
            *slot = x;
        }
    }
}

/// The segments chained end to end into closed loops, a segment met backwards reversed.
/// Refused when a chain does not close.
fn chain_loops(mut segs: Vec<Seg2>) -> Result<Vec<Loop2>, ProfileRefused> {
    let mut loops = Vec::new();
    while !segs.is_empty() {
        let first = segs.remove(0);
        let begin = first.start();
        let mut lp = vec![first];
        loop {
            let end = lp.last().map_or(begin, |s| s.end());
            // Closed: back at the start (a whole circle closes by itself).
            if end.dist(begin) <= PROFILE_TOL && (lp.len() > 1 || !matches!(lp.first(), Some(Seg2::Line { .. }))) {
                break;
            }
            let next = segs.iter().position(|s| s.start().dist(end) <= PROFILE_TOL).map(|i| (i, false)).or_else(|| {
                segs.iter().position(|s| s.end().dist(end) <= PROFILE_TOL).map(|i| (i, true))
            });
            let Some((i, flip)) = next else {
                return Err(refused(format!("the profile does not close: a curve ends at ({}, {}) on its plane with none going on", end.x, end.y)));
            };
            let s = segs.remove(i);
            lp.push(if flip { s.reversed() } else { s });
        }
        let mut lp = Loop2 { segs: lp };
        closed_joints(&mut lp);
        loops.push(lp);
    }
    Ok(loops)
}

/// The closed loops nested into regions: a loop inside an even number of others an outer loop
/// (counter-clockwise), inside an odd number a hole (clockwise) of the outer it lies in.
fn nest(loops: &[Loop2]) -> Vec<Region2> {
    let probe = |l: &Loop2| l.segs.first().map_or(Vec2::ZERO, |s| s.point_at(0.5));
    let inside = |i: usize, j: usize| i != j && loops.get(j).is_some_and(|l| l.contains(probe(&loops[i])));
    let depth: Vec<usize> = (0..loops.len()).map(|i| (0..loops.len()).filter(|&j| inside(i, j)).count()).collect();
    let mut regions: Vec<(usize, Region2)> =
        loops.iter().enumerate().filter(|(i, _)| depth[*i] % 2 == 0).map(|(i, l)| (i, Region2 { outer: l.ccw(), holes: Vec::new() })).collect();
    for (i, l) in loops.iter().enumerate().filter(|(i, _)| depth[*i] % 2 == 1) {
        if let Some((_, r)) = regions.iter_mut().find(|(j, _)| depth[*j] + 1 == depth[i] && inside(i, *j)) {
            r.holes.push(l.ccw().reversed());
        }
    }
    regions.into_iter().map(|(_, r)| r).collect()
}

/// The regions `profile` bounds on `plane`.
fn plane_regions(plane: &Plane, profile: &[ProfileCurve]) -> Result<Vec<Region2>, ProfileRefused> {
    let mut segs = Vec::new();
    for c in profile {
        segs.extend(plane_segs(plane, c)?);
    }
    let regions = nest(&chain_loops(segs)?);
    if regions.is_empty() {
        return Err(refused("the profile bounds no region"));
    }
    Ok(regions)
}

/// The one region of a profile swept into one solid.
fn one_region(plane: &Plane, profile: &[ProfileCurve]) -> Result<Region2, ProfileRefused> {
    let mut regions = plane_regions(plane, profile)?;
    match regions.len() {
        1 => Ok(regions.remove(0)),
        n => Err(refused(format!("the profile bounds {n} separate regions, not one"))),
    }
}

/// The points (in `plane`'s coordinates) where the Bézier spans of one NURBS profile curve meet:
/// two free-form segments joined at one are pieces of that curve, swept into one wall.
fn knot_joints(plane: &Plane, profile: &[ProfileCurve]) -> Vec<Vec2> {
    let mut at = Vec::new();
    for c in profile {
        if let ProfileCurve::Nurbs { degree, points, knots } = c
            && let Some(spans) = bezier_spans(*degree, points, knots)
        {
            for s in spans.iter().skip(1) {
                if let Some(q) = s.first() {
                    at.push(plane.to_local(Vec3::new(q[0], q[1], q[2])));
                }
            }
        }
    }
    at
}

/// Whether `a` and `b` are pieces of one NURBS profile curve: both free-form and joined at one of
/// its knot points (`joints`).
fn one_curve(joints: &[Vec2], a: &Seg2, b: &Seg2) -> bool {
    let free = |s: &Seg2| !matches!(s, Seg2::Line { .. } | Seg2::Arc { .. });
    let near = |p: Vec2, q: Vec2| p.dist(q) <= PROFILE_TOL;
    free(a) && free(b) && near(a.end(), b.start()) && joints.iter().any(|&j| near(j, a.end()))
}

/// The one body a region made.
fn one_body(made: crate::Result<Vec<Body>>) -> Result<Body, ProfileRefused> {
    let mut made = made.map_err(refused)?;
    match made.len() {
        1 => Ok(made.remove(0)),
        n => Err(refused(format!("the profile made {n} bodies, not one"))),
    }
}

/// `brep` moved by `place` (rows the images of x, y and z, then the translation), as a body.
fn placed(brep: scx_brep::Brep, place: Option<&Matrix>) -> Result<Body, ProfileRefused> {
    let mut brep = brep;
    if let Some(m) = place {
        let a = affine(m).ok_or_else(|| refused("the placing map is not a regular affine map"))?;
        let doc = scx_brep::Document::default();
        let mut draft = brep.edit();
        draft.transform(&a, &doc).map_err(refused)?;
        brep = draft.finish(&doc).map_err(refused)?.0;
    }
    Ok(Body::of_scx(crate::scx::ScxBody::hold(brep)))
}

/// How near two points are the same point (mm): scx's default zone.
///
/// # Errors
///
/// None: kept for callers that took the kernel's refusal.
pub fn zone_tolerance() -> Result<f64, ProfileRefused> {
    Ok(scx_num::consts::ZONE_DEFAULT)
}

/// The closed planar `profile` turned `angle` radians (up to a whole turn) right-handed about
/// the line through `origin` along `axis`, which lies in the profile's plane; with `place`, the
/// body is then moved by that affine map. The curves are chained into a region on their plane
/// and revolved as a sketch's region is. `cap` false (a sheet) is not ported.
///
/// # Errors
///
/// A profile that is not closed or not planar, an axis off its plane, numbers that are not
/// finite, scx's refusal; the gap for a sheet.
pub fn revolve_curves(
    profile: &[ProfileCurve],
    origin: [f64; 3],
    axis: [f64; 3],
    angle: f64,
    cap: bool,
    place: Option<&Matrix>,
) -> Result<Body, ProfileRefused> {
    if !cap {
        return Err(refused(super::unported(Gap::Helper, "revolve_curves: a revolved sheet (no cap) is not ported")));
    }
    if !(angle.is_finite() && angle > 1e-9) {
        return Err(refused(format!("a revolve of {angle} radians")));
    }
    let o = Vec3::new(origin[0], origin[1], origin[2]);
    let a = Vec3::new(axis[0], axis[1], axis[2]).normalized().ok_or_else(|| refused("the revolve axis has no direction"))?;
    let drawn = profile_plane(profile, None)?;
    if drawn.normal().dot(a).abs() > 1e-9 || drawn.height(o).abs() > PROFILE_TOL {
        return Err(refused("the revolve axis does not lie in the profile's plane"));
    }
    // The side of the axis the profile lies on: its point farthest from the axis.
    let radial = profile
        .iter()
        .flat_map(curve_points)
        .map(|p| {
            let w = p - o;
            w - a * w.dot(a)
        })
        .max_by(|x, y| x.len().total_cmp(&y.len()))
        .and_then(|r| r.normalized())
        .ok_or_else(|| refused("the profile lies on the revolve axis"))?;
    // x along the axis, y toward the profile: the plane's normal is axis x radial, so a revolve
    // turning toward the normal turns right-handed about the axis.
    let plane = Plane::new(o, a, radial).ok_or_else(|| refused("the revolve axis does not lie in the profile's plane"))?;
    let region = one_region(&plane, profile)?;
    let joints = knot_joints(&plane, profile);
    let body = one_body(crate::build::revolve_whole_sides(&plane, &[region], Vec2::ZERO, Vec2::new(1.0, 0.0), angle.min(std::f64::consts::TAU), &|a, b| {
        one_curve(&joints, a, b)
    }))?;
    match place {
        None => Ok(body),
        Some(_) => placed(body.scx().map_err(refused)?.clone(), place),
    }
}

/// The closed planar `profile` moved `distance` along `direction` (square to its plane), its
/// walls straight. `cap` false (a sheet) is not ported.
///
/// # Errors
///
/// A profile that is not closed, or not square to the direction (the oblique gap); a distance
/// out of range; scx's refusal; the gap for a sheet.
pub fn extrude_curves(profile: &[ProfileCurve], direction: [f64; 3], distance: f64, cap: bool) -> Result<Body, ProfileRefused> {
    if !cap {
        return Err(refused(super::unported(Gap::Helper, "extrude_curves: an extruded sheet (no cap) is not ported")));
    }
    if !(distance.is_finite() && distance > 1e-9 && distance < MAX_COORD) {
        return Err(refused(format!("an extrusion of {distance} mm")));
    }
    let d = Vec3::new(direction[0], direction[1], direction[2]).normalized().ok_or_else(|| refused("the extrusion has no direction"))?;
    let plane = profile_plane(profile, Some(d))?;
    let region = one_region(&plane, profile)?;
    let joints = knot_joints(&plane, profile);
    one_body(crate::build::extrude_whole_sides(&plane, &[region], 0.0, distance, &|a, b| one_curve(&joints, a, b)))
}

/// A sheet of planar faces bounded by the closed `loops`, a loop inside another a hole in it.
///
/// # Errors
///
/// Loops that are not closed or not in one plane, or regions scx refuses.
pub fn planar_faces(loops: &[ProfileCurve]) -> Result<Body, ProfileRefused> {
    let plane = profile_plane(loops, None)?;
    let regions = plane_regions(&plane, loops)?;
    let res = scx_num::units::Resolution::default();
    let checked = regions.iter().map(|r| crate::prism::loose::checked(r, res)).collect::<crate::Result<Vec<_>>>().map_err(refused)?;
    let v = |p: Vec3| XVec3::new(p.x, p.y, p.z);
    let frame = scx_num::frame::Frame::new(Point3::new(plane.origin.x, plane.origin.y, plane.origin.z), v(plane.normal()), v(plane.x))
        .ok_or_else(|| refused("the loops' plane is not finite"))?;
    let made = crate::scx::with_cx(|cx| scx_make::sheet(&checked, &frame, cx)).map_err(refused)?;
    placed(made.body, None)
}

/// `matrix` (rows the images of x, y and z, then the translation) as scx's map; `None` for one
/// that is not affine or not finite.
fn affine(m: &Matrix) -> Option<Affine> {
    if m.iter().flatten().any(|v| !v.is_finite()) || m[0][3] != 0.0 || m[1][3] != 0.0 || m[2][3] != 0.0 || m[3][3] != 1.0 {
        return None;
    }
    let row = |j: usize| XVec3::new(m[j][0], m[j][1], m[j][2]);
    Some(Affine::from_axes(row(0), row(1), row(2), Point3::new(m[3][0], m[3][1], m[3][2])))
}

/// A ball of `radius` about `center`, moved by `place` (rows the images of x, y and z, then the
/// translation).
///
/// # Errors
///
/// scx's refusal: a centre that is not finite, a radius that is not positive, a map that is not
/// a regular one.
pub fn ball(center: [f64; 3], radius: f64, place: Option<&Matrix>) -> Result<Body, ProfileRefused> {
    let frame = crate::scx::frame_along(center, [0.0, 0.0, 1.0]).map_err(refused)?;
    let made = crate::scx::with_cx(|cx| scx_make::sphere(&frame, Length::from_mm(radius), cx)).map_err(refused)?;
    let mut brep = made.body;
    if let Some(m) = place {
        let a = affine(m).ok_or_else(|| refused("the placing map is not a regular affine map"))?;
        let doc = scx_brep::Document::default();
        let mut draft = brep.edit();
        draft.transform(&a, &doc).map_err(refused)?;
        brep = draft.finish(&doc).map_err(refused)?.0;
    }
    Ok(Body::of_scx(crate::scx::ScxBody::hold(brep)))
}

/// `curve` over `interval`, as the profile curves that are it: a line as its line, any other
/// curve as its exact NURBS form.
///
/// # Errors
///
/// scx's refusal: an interval that is not finite and increasing, a curve with no NURBS form (an
/// intersection curve).
pub fn curve_pieces(curve: &scx_curve::Curve, interval: [f64; 2]) -> Result<Vec<ProfileCurve>, ProfileRefused> {
    let over = Extent1d::new(interval[0], interval[1])
        .filter(|e| e.min() < e.max())
        .ok_or_else(|| refused("the interval is not finite and increasing"))?;
    let arr = |p: Point3| [p.x, p.y, p.z];
    if let scx_curve::Curve::Line(_) = curve {
        return Ok(vec![ProfileCurve::Line { start: arr(curve.point(over.min())), end: arr(curve.point(over.max())) }]);
    }
    // A circle stays an arc, so a revolve about an axis through its centre makes a sphere.
    if let scx_curve::Curve::Circle(c) = curve {
        let f = c.frame();
        let vec = |v: scx_num::vector3d::Vec3| [v.x, v.y, v.z];
        let axis = f.z().as_vec() * c.sense().sign();
        return Ok(vec![ProfileCurve::Arc {
            center: arr(f.origin()),
            axis: vec(axis),
            reference: vec(f.x().as_vec()),
            radius: c.radius().mm(),
            start: over.min(),
            end: over.max(),
        }]);
    }
    let n = curve.nurbs_over(over).map_err(refused)?;
    let weights = n.weights();
    let points = n
        .points()
        .iter()
        .enumerate()
        .map(|(i, p)| [p[0], p[1], p[2], weights.and_then(|w| w.get(i).copied()).unwrap_or(1.0)])
        .collect();
    Ok(vec![ProfileCurve::Nurbs { degree: n.degree(), points, knots: n.knots().to_vec() }])
}

/// A planar segment's homogeneous Bézier spans `(x w, y w, w)`, in the direction it runs: a
/// line one span of degree 1, an arc rational quadratics of at most a quarter turn each, the
/// others their own control points. `None` for a segment scx's profile does not read (an arc
/// past two turns, a Bézier of no degree).
pub fn seg_spans(seg: &Seg2) -> Option<Vec<Vec<[f64; 3]>>> {
    crate::prism::loose::seg(seg).ok()?.spans()
}
