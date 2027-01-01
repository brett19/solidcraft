//! The router's reads of bodies about an axis that main's router added beside the ones in
//! [`crate::surface_kind`]: the welded ends of a body's axial section pieces
//! ([`weld_section_ends`]), the axis a whole solid of revolution turns about
//! ([`revolution_axis`]) and how far a body goes round an axis ([`farthest_turn_about`]).

use scx_num::vector3d::{Point3, Vec3 as XVec};

use scx_nurbs_surface::ParamAxis;
use solidcraft_values::Vec3;

use super::axial_turn::{AxialTurn, WHOLE, stations};
use crate::surface_kind::{AxialPiece, CommonAxis, common_axis, face_edge_indices};
use crate::{Body, KernelError, Result};

/// The fewest and the most steps [`farthest_turn_about`] searches an edge from.
const TURN_EDGE_STEPS: [usize; 2] = [96, 4096];
/// Those it searches a curved face from, each way.
const TURN_FACE_STEPS: [usize; 2] = [16, 256];

/// How far `b` goes round the line through `on` along `axis` from the side `towards` lies on: the
/// greatest angle (radians, right-hand rule) at a vertex or where an exact edge or an exact face
/// stops rising ([`AxialTurn`]). 0 when nothing of it lies off the axis.
///
/// A whole turn when a curved face crosses that side, or an edge that is curved or beside a curved
/// face does: it goes all the way up to it. A flat face with straight edges across it counts by its
/// corners. A whole turn too when an edge or a face can't be read, so the answer is never short for it.
///
/// Edges are searched from 96 steps and curved faces from 16 each way, or from 4 a knot span where
/// that is more, up to 4096 and 256: a bump narrower than a step can be missed.
///
/// # Errors
/// [`KernelError::Invalid`] for a mesh body; [`KernelError::Failed`] for an axis or point that is not
/// usable; the body's own error where scx has none of it; a stop.
pub fn farthest_turn_about(b: &Body, on: Vec3, axis: Vec3, towards: Vec3) -> Result<f64> {
    b.brep_query("a turn to an object", || farthest_turn(b, on, axis, towards))
}

fn farthest_turn(b: &Body, on: Vec3, axis: Vec3, towards: Vec3) -> Result<f64> {
    let turn = AxialTurn::new(on, axis, towards).ok_or_else(|| KernelError::Failed("a turn to an object: its axis or start is not usable".into()))?;
    let mut far = (0..b.vertex_count()).filter_map(|v| turn.turn_to(b.vertex_point(v)?)).fold(0.0, f64::max);
    let view = b.view()?;
    let curved: Vec<usize> = (0..b.face_count()).filter(|f| !matches!(view.surface(*f), Some(scx_surface::Surface::Plane(_)))).collect();
    let beside: std::collections::BTreeSet<usize> = curved.iter().flat_map(|face| face_edge_indices(b, *face)).collect();
    let [least, most] = TURN_EDGE_STEPS;
    for edge in 0..b.edge_count() {
        let Some((curve, interval)) = view.edge_curve(edge) else { return Ok(WHOLE) };
        // A straight edge between flat faces has its ends to say.
        if matches!(curve, scx_curve::Curve::Line(_)) && !beside.contains(&edge) {
            continue;
        }
        let knots = if let scx_curve::Curve::Nurbs(c) = curve { c.knots() } else { &[] };
        let from = stations(interval, knots, least, most);
        let point = |t: f64| Some(of(curve.point(t))).filter(|p| p.is_finite());
        far = turn.along_curve(&from, point).map_or(far, |a| far.max(a));
        if far >= WHOLE {
            return Ok(WHOLE);
        }
    }
    let [least, most] = TURN_FACE_STEPS;
    for face in curved {
        let (Some(surface), Some(domain)) = (view.surface(face), b.scx()?.face(b.face_id(face)?).and_then(|f| f.uv_extent())) else {
            return Ok(WHOLE);
        };
        let (u, v) = ([domain.x_min(), domain.x_max()], [domain.y_min(), domain.y_max()]);
        if !u.iter().chain(&v).all(|x| x.is_finite()) {
            return Ok(WHOLE);
        }
        let (u_knots, v_knots): (&[f64], &[f64]) =
            if let scx_surface::Surface::Nurbs(s) = surface { (s.knots(ParamAxis::U), s.knots(ParamAxis::V)) } else { (&[], &[]) };
        let (us, vs) = (stations(u, u_knots, least, most), stations(v, v_knots, least, most));
        let point = |[u, v]: [f64; 2]| Some(of(surface.point(scx_num::vector2d::Point2::new(u, v)))).filter(|p| p.is_finite());
        let Some(turns) = turn.over_surface([&us, &vs], point) else { return Ok(WHOLE) };
        // On the face, not only on its surface; a place that can't be told counts as on it.
        let on_face = |p: Vec3| match b.point_lies_on_face(face, p, b.tolerance()) {
            Err(e @ KernelError::Stopped(_)) => Err(e),
            Err(_) => Ok(true),
            Ok(found) => Ok(found.is_some()),
        };
        for p in turns.crossings {
            if on_face(p)? {
                return Ok(WHOLE);
            }
        }
        for (angle, p) in turns.tops {
            if angle > far && on_face(p)? {
                far = angle;
            }
        }
    }
    Ok(far)
}

fn of(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// How many model tolerances apart two ends of section pieces of one body may be and still be
/// one point: two crossings of one vertex, found from each of its edges, can differ by a few
/// tolerances.
const SECTION_WELD: f64 = 16.0;

/// Gives the ends of `pieces`, the [`crate::revolved_face_section`]s of `body`'s faces by one
/// plane, that lie within [`SECTION_WELD`] model tolerances of each other one shared point, in
/// place: an arc's end when there is one, else where the two exact lines meet, else the first
/// end. Two faces find the vertex they share each from its own edge, and where that edge is held
/// as an approximation of the curve the faces meet in the two ends land apart; a sketch would weld
/// them or not as a parameter moves them. A mesh body moves nothing.
pub fn weld_section_ends(body: &Body, pieces: &mut [AxialPiece]) {
    if body.is_mesh() {
        return;
    }
    weld_piece_ends(pieces, SECTION_WELD * body.tolerance());
}

fn weld_piece_ends(pieces: &mut [AxialPiece], gap: f64) {
    let finite = |p: &Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let all_finite = pieces.iter().all(|piece| match piece {
        AxialPiece::Line { start, end } => finite(start) && finite(end),
        AxialPiece::Arc { centre, start, end } => finite(centre) && finite(start) && finite(end),
        AxialPiece::Circle { centre, radius } => finite(centre) && radius.is_finite(),
        _ => false,
    });
    if !(gap.is_finite() && gap > 0.0 && all_finite) {
        return;
    }
    // Every end: (piece, which end, where, on an arc).
    let mut ends: Vec<(usize, bool, Point3, bool)> = Vec::new();
    for (i, piece) in pieces.iter().enumerate() {
        match *piece {
            AxialPiece::Line { start, end } => ends.extend([(i, false, start, false), (i, true, end, false)]),
            AxialPiece::Arc { start, end, .. } => ends.extend([(i, false, start, true), (i, true, end, true)]),
            _ => {}
        }
    }
    let mut taken = vec![false; ends.len()];
    for first in 0..ends.len() {
        if taken.get(first).copied().unwrap_or(true) {
            continue;
        }
        let Some(&(_, _, seed, _)) = ends.get(first) else {
            continue;
        };
        let run: Vec<usize> = (first..ends.len())
            .filter(|&k| !taken.get(k).copied().unwrap_or(true) && ends.get(k).is_some_and(|e| (e.2 - seed).length() <= gap))
            .collect();
        for &k in &run {
            if let Some(t) = taken.get_mut(k) {
                *t = true;
            }
        }
        if run.len() < 2 {
            continue;
        }
        let arc_end = run.iter().filter_map(|&k| ends.get(k)).find(|e| e.3).map(|e| e.2);
        let lines: Vec<(Point3, XVec)> = run
            .iter()
            .filter_map(|&k| match ends.get(k).and_then(|e| pieces.get(e.0)) {
                Some(AxialPiece::Line { start, end }) => Some((*start, *end - *start)),
                _ => None,
            })
            .collect();
        let target = arc_end
            .or_else(|| {
                lines.iter().enumerate().find_map(|(n, &(p, d))| {
                    lines.iter().skip(n + 1).find_map(|&(q, e)| lines_meet(p, d, q, e)).filter(|m| (*m - seed).length() <= gap)
                })
            })
            .unwrap_or(seed);
        for &k in &run {
            let Some(&(i, at_end, _, false)) = ends.get(k) else {
                continue;
            };
            if let Some(AxialPiece::Line { start, end }) = pieces.get_mut(i) {
                let (moved, other) = if at_end { (end, *start) } else { (start, *end) };
                if other != target {
                    *moved = target;
                }
            }
        }
    }
}

/// Where the line through `p` along `d` meets the one through `q` along `e`: the middle of their
/// nearest points; `None` when they are parallel (or a direction has no length).
fn lines_meet(p: Point3, d: XVec, q: Point3, e: XVec) -> Option<Point3> {
    let (a, b, c) = (d.dot(d), d.dot(e), e.dot(e));
    let w = p - q;
    let (dw, ew) = (d.dot(w), e.dot(w));
    let denom = a * c - b * b;
    if !(denom.is_finite() && denom > 1e-12 * a * c) {
        return None;
    }
    let s = (b * ew - c * dw) / denom;
    let t = (a * ew - b * dw) / denom;
    let (m1, m2) = (p + d * s, q + e * t);
    let m = Point3::new((m1.x + m2.x) * 0.5, (m1.y + m2.y) * 0.5, (m1.z + m2.z) * 0.5);
    (m.x.is_finite() && m.y.is_finite() && m.z.is_finite()).then_some(m)
}

/// The axis `body` is a whole solid of revolution about, as a point on it and its unit direction:
/// every face turned about it or a plane square to it ([`common_axis`] over all its faces), and the
/// shell closed, so a turn about it leaves the space the body fills as it was. `Ok(None)` for any
/// other body, such as one turned only part of the way round (a half cylinder, whose cut plane
/// holds the axis), a sheet, or one of only planes and spheres.
///
/// # Errors
/// A mesh body, or scx's failure to read a face.
pub fn revolution_axis(body: &Body) -> Result<Option<([f64; 3], [f64; 3])>> {
    if body.is_mesh() {
        return Err(KernelError::Failed("revolution axis: a mesh body".into()));
    }
    if body.is_surface() {
        return Ok(None);
    }
    let faces: Vec<(&Body, usize)> = (0..body.face_count()).map(|f| (body, f)).collect();
    if faces.is_empty() {
        return Ok(None);
    }
    Ok(match common_axis(&faces)? {
        CommonAxis::About { origin, axis, .. } => Some(([origin.x, origin.y, origin.z], [axis.x, axis.y, axis.z])),
        CommonAxis::Undetermined | CommonAxis::NotAbout { .. } | CommonAxis::Unproved { .. } => None,
    })
}

#[cfg(test)]
mod tests {
    use solidcraft_math::det::DetMath;

    use super::*;

    /// Round Z from the X side: a ball of radius 5 with its centre 10 from Z at 90° reaches 90° +
    /// asin(5/10) = 120°, inside its face. Half of it, cut off at 90°, reaches the cut's 90° and
    /// not the 120° of the surface that is no longer its. A block reaches its farthest corner:
    /// (-5, 10) at 90° + atan(5/10).
    #[test]
    fn a_body_goes_round_an_axis_as_far_as_it_reaches() {
        let round = |b: &Body| farthest_turn_about(b, Vec3::ZERO, Vec3::Z, Vec3::new(4.0, 0.0, 7.0)).unwrap().to_degrees();
        let ball = crate::sphere(Vec3::new(0.0, 10.0, 0.0), 5.0).unwrap();
        assert!((round(&ball) - 120.0).abs() < 1e-6, "{}", round(&ball));
        let away = crate::box_solid(Vec3::new(-20.0, 0.0, -20.0), Vec3::new(0.0, 40.0, 20.0)).unwrap();
        let half = crate::boolean(&ball, &away, crate::BoolOp::Cut).unwrap().unwrap();
        assert!((round(&half) - 90.0).abs() < 1e-6, "{}", round(&half));
        let block = crate::box_solid(Vec3::new(-5.0, 10.0, 0.0), Vec3::new(5.0, 20.0, 3.0)).unwrap();
        assert!((round(&block) - (90.0 + 0.5_f64.det_atan2(1.0).to_degrees())).abs() < 1e-9, "{}", round(&block));
        assert!(farthest_turn_about(&ball, Vec3::ZERO, Vec3::Z, Vec3::Z).is_err());
        let corners = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        let mesh = crate::mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]).unwrap();
        let refused = farthest_turn_about(&mesh, Vec3::ZERO, Vec3::Z, Vec3::X).unwrap_err().to_string();
        assert!(refused.contains("needs a solid body"), "{refused}");
    }

    /// Across the side it is measured from, a curved body goes a whole turn and a flat-sided one as
    /// far as its corners: a cylinder with its centre 10 from Z at 350° whose seam is at 18.3°, off
    /// that side; a ball there; a block whose corner (10, -5) is at 360° - atan(5/10). The half of the ball beyond
    /// the plane at 0° doesn't cross it and starts there, up to 350° + 30° = 20°.
    #[test]
    fn a_curved_body_across_the_start_goes_a_whole_turn() {
        let whole = std::f64::consts::TAU;
        let round = |b: &Body| farthest_turn_about(b, Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
        let a = 350_f64.to_radians();
        let centre = Vec3::new(10.0 * a.det_cos(), 10.0 * a.det_sin(), 0.0);
        let plane = solidcraft_values::Plane { origin: centre, x: Vec3::Y, y: -Vec3::X };
        let circle = solidcraft_values::Region2 { outer: solidcraft_values::Loop2::circle(solidcraft_values::Vec2::ZERO, 5.0), holes: Vec::new() };
        let cylinder = crate::extrude(&plane, &[circle], 0.0, 12.0).unwrap().remove(0);
        assert_eq!(round(&cylinder), whole);
        let ball = crate::sphere(centre, 5.0).unwrap();
        assert_eq!(round(&ball), whole);
        let block = crate::box_solid(Vec3::new(5.0, -5.0, 0.0), Vec3::new(10.0, 5.0, 3.0)).unwrap();
        assert!((round(&block) - (whole - 0.5_f64.det_atan2(1.0))).abs() < 1e-9, "{}", round(&block));
        let near = crate::box_solid(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 0.0, 20.0)).unwrap();
        let half = crate::boolean(&ball, &near, crate::BoolOp::Cut).unwrap().unwrap();
        assert!((round(&half) - 20_f64.to_radians()).abs() < 1e-6, "{}", round(&half).to_degrees());
    }
}
