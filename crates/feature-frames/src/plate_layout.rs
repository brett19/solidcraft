//! The lines a joint plate's members come from, and the plane it is laid out in, with the joint
//! point at the origin. SolidCraft's joint plate layout (#21885) calls it and keeps the plate's
//! choices: which members, rule values, refusal text. The plate's outline and what is asked of it
//! are scx's (`solidcraft_kernel::frames`).
//!
//! Every function takes plain values and returns a value, an empty result or `None` on degenerate
//! input (a direction that is zero or not finite); none panics. Validation of the input is the
//! caller's. It lays out at the tolerances it documents, not only at proved bounds.
//!
//! Main's cad-geom `plate_layout`, kept here as the port has no cad-geom (a candidate for
//! `solidcraft_math`).

use std::f64::consts::TAU;

use solidcraft_math::prelude::*;
use solidcraft_values::{Loop2, Plane, Seg2, Vec2, Vec3};

/// Lines whose unit directions' cross product is under this are parallel.
pub const PARALLEL: f64 = 1e-9;

/// Where the line through `p` along `u` meets the line through `q` along `v`; `None` when they are
/// parallel (or not finite).
#[must_use]
pub fn lines_meet(p: Vec2, u: Vec2, q: Vec2, v: Vec2) -> Option<Vec2> {
    let d = u.cross(v);
    (d.abs() >= PARALLEL).then(|| p + u * ((q - p).cross(v) / d))
}

// Main's #31855 additions to cad-geom `plate_layout` (c14 repin). Per the 2026-12-17 rule:
// `line_at_origin`, `lines_pass_near` and `any_pair_within` measure through scx (`scx_num::line`
// and `Point2::distance`); the plane helpers (`plane_point`, `plane_is_orthonormal`,
// `line_in_plane`, `member_frame`, `lifted`) are copied, as scx's `Frame` takes its axes only
// within 8 ulps of unit and square and builds its own y (`z × x`), where the plate's [`Plane`]
// keeps its stored y at 1e-12 and its bits (row filed for solidcorex); `meets_mean` is a mean
// over this module's [`lines_meet`] and `circle_loops` builds values, no maths.

/// How far (absolute) a plane's axes may be from unit length and square to each other, for
/// [`plane_is_orthonormal`].
const ORTHONORMAL: f64 = 1e-12;

fn scx_point(p: Vec2) -> scx_num::vector2d::Point2 {
    scx_num::vector2d::Point2::new(p.x, p.y)
}

fn scx_vector(v: Vec2) -> scx_num::vector2d::Vec2 {
    scx_num::vector2d::Vec2::new(v.x, v.y)
}

/// The distance of `q` from the line through `p` along `u` and the parameter of its foot there
/// (`scx_num::line::line_point_distance_2d`); `None` for a `u` of no direction or an answer not
/// finite.
fn line_distance(p: Vec2, u: Vec2, q: Vec2) -> Option<(f64, f64)> {
    scx_num::line::line_point_distance_2d(scx_point(p), scx_vector(u), scx_point(q))
}

/// The point at `q` in `p`, `level` along its normal (`x × y`):
/// [`PlaneGeom::to_world`](solidcraft_math::PlaneGeom::to_world) then the lift, in one
/// call and with the same sum, term for term.
#[must_use]
pub fn plane_point(p: &Plane, q: Vec2, level: f64) -> Vec3 {
    p.to_world(q) + p.normal() * level
}

/// Whether `p`'s origin and axes are finite and its axes of unit length and square to each other,
/// to within 1e-12.
#[must_use]
pub fn plane_is_orthonormal(p: &Plane) -> bool {
    let (o, x, y) = (p.origin, p.x, p.y);
    [o, x, y].iter().all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite())
        && (x.length() - 1.0).abs() <= ORTHONORMAL
        && (y.length() - 1.0).abs() <= ORTHONORMAL
        && x.dot(y).abs() <= ORTHONORMAL
}

/// Why a line has no place in a plane ([`line_in_plane`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineInPlane {
    /// Its ends are one point, or not finite.
    NoLength,
    /// Its unit direction rises out of the plane by more than the tolerance.
    NotParallel,
}

/// The line from `a` to `b` in the plane `p` (expected orthonormal): its two ends' coordinates in
/// it and its unit direction there, when its unit direction rises out of the plane by at most
/// `flat`.
///
/// # Errors
///
/// [`LineInPlane::NoLength`] for ends that are one point or not finite, and
/// [`LineInPlane::NotParallel`] for a line rising out of the plane by more than `flat`. The plane
/// is not checked: on one that isn't orthonormal the coordinates mean nothing, and one with a
/// zero axis gives numbers that are not finite.
pub fn line_in_plane(p: &Plane, a: Vec3, b: Vec3, flat: f64) -> Result<(Vec2, Vec2, Vec2), LineInPlane> {
    let d = b - a;
    let l = d.length();
    if !(l.is_finite() && l > 0.0) {
        return Err(LineInPlane::NoLength);
    }
    let u = d * (1.0 / l);
    if u.dot(p.normal()).abs() > flat {
        return Err(LineInPlane::NotParallel);
    }
    // Nearly unit already: u lies in the plane to within `flat`.
    let u2 = Vec2::new(u.dot(p.x), u.dot(p.y));
    Ok((p.to_local(a), p.to_local(b), u2 / u2.length()))
}

/// How the line from `a` to `b`, of unit direction `u`, sits at the origin, to within `tol`: its
/// direction away from the origin and whether it runs through it. Through (`u`, `true`) when the
/// origin lies within `tol` of the line and inside it by more than `tol` from both ends; else a
/// line starting at the origin (`a` within `tol` of it: `u`) or ending there (`b`: `-u`), not
/// through. `None` when it does neither (or a number is not finite).
///
/// The origin's distance from the line and its parameters from both ends are scx's
/// (`scx_num::line::line_point_distance_2d`; `u` is unit, so a parameter is a length along it),
/// and the ends' distances from the origin scx's `Point2::distance`.
#[must_use]
pub fn line_at_origin(a: Vec2, b: Vec2, u: Vec2, tol: f64) -> Option<(Vec2, bool)> {
    if ![a.x, a.y, b.x, b.y, u.x, u.y, tol].iter().all(|v| v.is_finite()) {
        return None;
    }
    let origin = Vec2::new(0.0, 0.0);
    let near = |p: Vec2| scx_point(p).distance(scx_point(origin)) <= tol;
    let crosses = match (line_distance(a, u, origin), line_distance(b, u, origin)) {
        (Some((off, from_a)), Some((_, from_b))) => off <= tol && from_a > tol && from_b < -tol,
        _ => false,
    };
    if crosses {
        Some((u, true))
    } else if near(a) {
        Some((u, false))
    } else if near(b) {
        Some((-u, false))
    } else {
        None
    }
}

/// The map from the world into a member's frame at `p`'s origin: x along the in-plane unit `dir`,
/// y its left normal in the plane, z the plane's normal. Column-major: `m[column][row]`, the
/// translation in `m[3]`, so `local[r] = m[0][r] x + m[1][r] y + m[2][r] z + m[3][r]`.
#[must_use]
pub fn member_frame(p: &Plane, dir: Vec2) -> [[f64; 4]; 4] {
    let (o, z) = (p.origin, p.normal());
    let x = p.x * dir.x + p.y * dir.y;
    let y = z.cross(x);
    [[x.x, y.x, z.x, 0.0], [x.y, y.y, z.y, 0.0], [x.z, y.z, z.z, 0.0], [-x.dot(o), -y.dot(o), -z.dot(o), 1.0]]
}

/// `p` moved `by` along its normal (`x × y`), its axes kept. Like
/// [`PlaneGeom::offset`](solidcraft_math::PlaneGeom::offset), but through [`plane_point`]:
/// its origin can differ from `offset`'s in the sign of a zero, and the plate's layouts keep these
/// bits.
#[must_use]
pub fn lifted(p: &Plane, by: f64) -> Plane {
    Plane { origin: plane_point(p, Vec2::new(0.0, 0.0), by), ..*p }
}

/// The mean of the pairwise meets of `lines` (each its two ends and its unit direction), parallel
/// pairs skipped; `None` when no pair meets.
#[must_use]
pub fn meets_mean(lines: &[(Vec2, Vec2, Vec2)]) -> Option<Vec2> {
    let (mut sum, mut count) = (Vec2::new(0.0, 0.0), 0.0);
    for (i, &(p, _, u)) in lines.iter().enumerate() {
        for &(q, _, v) in lines.iter().skip(i + 1) {
            if let Some(x) = lines_meet(p, u, q, v) {
                sum += x;
                count += 1.0;
            }
        }
    }
    (count > 0.0).then(|| sum * (1.0 / count))
}

/// Whether every one of `lines` (each its two ends and its unit direction) passes within `tol` of
/// `q`, as an infinite line; `false` for a `q` that is not finite, unless `lines` is empty (then
/// `true`). The distance is scx's (`scx_num::line::line_point_distance_2d`).
#[must_use]
pub fn lines_pass_near(lines: &[(Vec2, Vec2, Vec2)], q: Vec2, tol: f64) -> bool {
    lines.iter().all(|&(p, _, u)| line_distance(p, u, q).is_some_and(|(d, _)| d <= tol))
}

/// Whether any two of `points` are no more than `d` apart (scx's `Point2::distance`).
// ponytail: every pair, O(n²) in the point count; sort along x first if callers pass thousands.
#[must_use]
pub fn any_pair_within(points: &[Vec2], d: f64) -> bool {
    points.iter().enumerate().any(|(i, a)| points.iter().skip(i + 1).any(|b| scx_point(*a).distance(scx_point(*b)) <= d))
}

/// A circle of `radius` about each of `centres`, clockwise: one full arc from angle 0. None for a
/// radius that is not positive and finite.
#[must_use]
pub fn circle_loops(centres: &[Vec2], radius: f64) -> Vec<Loop2> {
    if !(radius > 0.0 && radius.is_finite()) {
        return Vec::new();
    }
    centres.iter().map(|&center| Loop2 { segs: vec![Seg2::Arc { center, radius, start: 0.0, sweep: -TAU }] }).collect()
}

#[cfg(test)]
#[path = "plate_layout_tests.rs"]
mod tests;
