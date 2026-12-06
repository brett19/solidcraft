//! SolidCraft's vectors as scx's and back, and the scx curves and surfaces the plastic features
//! build their faces on.

use scx_curve::{Circle, Curve, Ellipse};
use scx_num::frame::{Frame, Sense};
use scx_num::units::Length;
use scx_num::vector3d::Point3;
use scx_surface::{Cylinder, Surface};
use solidcraft_values::Vec3;

/// A point of SolidCraft's as scx's.
pub(crate) fn p3(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

/// A vector of SolidCraft's as scx's.
pub(crate) fn v3(v: Vec3) -> scx_num::vector3d::Vec3 {
    scx_num::vector3d::Vec3::new(v.x, v.y, v.z)
}

/// A point of scx's as SolidCraft's.
pub(crate) fn of_p3(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// A vector of scx's as SolidCraft's.
pub(crate) fn of_v3(v: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// The frame at `origin` with axis `z`, its x axis the part of `x` square to `z`.
pub(crate) fn frame(origin: Vec3, z: Vec3, x: Vec3) -> Option<Frame> {
    Frame::new(p3(origin), v3(z), v3(x))
}

/// The circle about `z` through `origin` of `radius`, its angle 0 along `x`, running
/// counter-clockwise about `z`.
pub(crate) fn circle(origin: Vec3, z: Vec3, x: Vec3, radius: f64) -> Option<Curve> {
    Circle::new(frame(origin, z, x)?, Length::from_mm(radius), Sense::Forward).ok().map(Curve::Circle)
}

/// The plane through `origin` with natural normal `z`, its u along `x`.
pub(crate) fn plane(origin: Vec3, z: Vec3, x: Vec3) -> Option<Surface> {
    Some(Surface::Plane(scx_surface::Plane::new(frame(origin, z, x)?)))
}

/// The cylinder about `z` through `origin` of `radius`, its natural normal away from the axis
/// and its angle 0 along `x`.
pub(crate) fn cylinder(origin: Vec3, z: Vec3, x: Vec3, radius: f64) -> Option<Surface> {
    Cylinder::new(frame(origin, z, x)?, Length::from_mm(radius), Sense::Forward).ok().map(Surface::Cylinder)
}

/// A circle's centre and the two axes its angle runs in (`centre + r (cos t x + sin t y)`, its
/// sense taken into `y`), and its radius.
pub(crate) fn circle_axes(c: &Circle) -> (Vec3, Vec3, Vec3, f64) {
    let f = c.frame();
    (of_p3(f.origin()), of_v3(f.x().as_vec()), of_v3(f.y().as_vec()) * c.sense().sign(), c.radius().mm())
}

/// An ellipse's centre, its two axes (its sense taken into `y`) and its semi-axes along them.
pub(crate) fn ellipse_axes(e: &Ellipse) -> (Vec3, Vec3, Vec3, [f64; 2]) {
    let f = e.frame();
    (of_p3(f.origin()), of_v3(f.x().as_vec()), of_v3(f.y().as_vec()) * e.sense().sign(), [e.semi_x().mm(), e.semi_y().mm()])
}

/// The point at parameter `t` of `c`.
pub(crate) fn at(c: &Curve, t: f64) -> Vec3 {
    of_p3(c.point(t))
}

/// The cubic B-spline curve on `knots` through control points `points`.
pub(crate) fn spline(knots: &[f64], points: &[Vec3]) -> Option<Curve> {
    let knots = scx_nurbs::KnotVector::new(3, knots.to_vec()).ok()?;
    let c = scx_nurbs::NurbsCurve::new(knots, points.iter().map(|p| [p.x, p.y, p.z]).collect(), None).ok()?;
    Some(Curve::Nurbs(std::sync::Arc::new(c)))
}

/// The surface ruled between two cubic B-spline rows on `knots` (u along the rows, v from
/// `lower` to `upper`).
pub(crate) fn ruled(knots: &[f64], lower: &[Vec3], upper: &[Vec3]) -> Option<Surface> {
    let u = scx_nurbs::KnotVector::new(3, knots.to_vec()).ok()?;
    let v = scx_nurbs::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0]).ok()?;
    if lower.len() != upper.len() {
        return None;
    }
    let points: Vec<[f64; 3]> = lower.iter().zip(upper).flat_map(|(a, b)| [[a.x, a.y, a.z], [b.x, b.y, b.z]]).collect();
    let net = scx_nurbs_surface::Net::new(lower.len(), 2, points).ok()?;
    let s = scx_nurbs_surface::NurbsSurface::new(u, v, net, None).ok()?;
    Some(Surface::Nurbs(std::sync::Arc::new(s)))
}

/// The surface `c` sweeps along `up`: u along the curve as it runs, v from 0 at the curve to 1
/// at the curve moved by `up`.
pub(crate) fn extruded(c: &scx_nurbs::NurbsCurve<3>, up: Vec3) -> Option<Surface> {
    let v = scx_nurbs::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0]).ok()?;
    let points: Vec<[f64; 3]> = c.points().iter().flat_map(|p| [*p, [p[0] + up.x, p[1] + up.y, p[2] + up.z]]).collect();
    let rows = c.points().len();
    let net = scx_nurbs_surface::Net::new(rows, 2, points).ok()?;
    let weights = match c.weights() {
        Some(w) => Some(scx_nurbs_surface::Net::new(rows, 2, w.iter().flat_map(|w| [*w, *w]).collect()).ok()?),
        None => None,
    };
    let s = scx_nurbs_surface::NurbsSurface::new(c.knot_vector().clone(), v, net, weights).ok()?;
    Some(Surface::Nurbs(std::sync::Arc::new(s)))
}
