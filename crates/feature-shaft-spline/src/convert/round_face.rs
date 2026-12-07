//! The round-face data of the body and the kernel's (`crate::round_face`), field for
//! field: a seat goes to the kernel, the readings come back, and a body's faces and edges go
//! to the kernel as the numbers its band reading takes.

use crate::round_face as k;
use scx_curve::Curve;
use scx_num::frame::{Frame, Sense};
use scx_num::vector3d::Point3;
use scx_surface::Surface;
use solidcraft_kernel::view::View;
use solidcraft_values::{Plane, Vec3};

fn point(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// A frame as a plane, its y negated for a reversed sense (so the plane runs as the circle or
/// cylinder does).
fn frame(f: &Frame, sense: Sense) -> Plane {
    let (x, y) = (*f.x(), *f.y());
    let s = sense.sign();
    Plane { origin: point(f.origin()), x: Vec3::new(x.x, x.y, x.z), y: Vec3::new(s * y.x, s * y.y, s * y.z) }
}

/// Edge `index` of the body (read by index, `view`) as the band reading takes it: its circle
/// where its curve is one, a straight line where it is one, and its two ends where its vertices
/// are found. An edge the body does not have comes as one with nothing known of it. No points
/// along it: those are the body's to give.
#[must_use]
pub fn band_edge(view: &View<'_>, index: usize) -> k::BandEdge {
    if index >= view.edge_count() {
        return k::BandEdge { index, ..k::BandEdge::default() };
    }
    let curve = view.edge_curve(index).map(|(curve, _)| curve);
    k::BandEdge {
        index,
        circle: match curve {
            Some(Curve::Circle(c)) => Some(k::Round { frame: frame(c.frame(), c.sense()), radius: c.radius().mm() }),
            _ => None,
        },
        line: matches!(curve, Some(Curve::Line(_))),
        ends: view.ends(index).and_then(|[a, b]| view.point(a).zip(view.point(b))).map(|(a, b)| [a, b]),
        points: Vec::new(),
    }
}

/// Every face of the body (read by index, `view`), in the body's face order, as the band
/// reading takes it: its cylinder where its surface is one, and every edge of its loops
/// ([`band_edge`]).
#[must_use]
pub fn band_faces(view: &View<'_>) -> Vec<k::BandFace> {
    (0..view.face_count())
        .map(|f| k::BandFace {
            cylinder: match view.surface(f) {
                Some(Surface::Cylinder(c)) => Some(k::Round { frame: frame(c.frame(), c.sense()), radius: c.radius().mm() }),
                _ => None,
            },
            edges: view.uses(f).into_iter().map(|(e, _)| band_edge(view, e)).collect(),
        })
        .collect()
}
