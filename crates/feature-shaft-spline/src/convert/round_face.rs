//! The round-face data of the body and the kernel's (`crate::round_face`), field for
//! field: a seat goes to the kernel, the readings come back, and a body's faces and edges go
//! to the kernel as the numbers its band reading takes.

use crate::round_face as k;
use scx_brep::{Brep, EdgeShape};
use scx_curve::Curve;
use scx_num::frame::{Frame, Sense};
use scx_num::vector3d::Point3;
use scx_surface::Surface;
use solidcraft_kernel::scx::Ids;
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

/// Edge `index` of the body (`brep` with its ids `ids`) as the band reading takes it: its circle
/// where its curve is one, a straight line where it is one, and its two ends where its vertices
/// are found. An edge the body does not have comes as one with nothing known of it. No points
/// along it: those are the body's to give.
#[must_use]
pub fn band_edge(brep: &Brep, ids: &Ids, index: usize) -> k::BandEdge {
    let Some(edge) = ids.edges.get(index).and_then(|&e| brep.edge(e)) else {
        return k::BandEdge { index, ..k::BandEdge::default() };
    };
    let curve = match edge.shape() {
        EdgeShape::Curve { curve, .. } => Some(curve),
        _ => None,
    };
    let [a, b] = edge.ends();
    let end = |v| brep.vertex(v).map(|v| point(v.point()));
    k::BandEdge {
        index,
        circle: match curve {
            Some(Curve::Circle(c)) => Some(k::Round { frame: frame(c.frame(), c.sense()), radius: c.radius().mm() }),
            _ => None,
        },
        line: matches!(curve, Some(Curve::Line(_))),
        ends: end(a).zip(end(b)).map(|(a, b)| [a, b]),
        points: Vec::new(),
    }
}

/// Every face of the body (`brep` with its ids `ids`), in the body's face order, as the band
/// reading takes it: its cylinder where its surface is one, and every edge of its loops
/// ([`band_edge`]).
#[must_use]
pub fn band_faces(brep: &Brep, ids: &Ids) -> Vec<k::BandFace> {
    ids.faces
        .iter()
        .filter_map(|&f| brep.face(f))
        .map(|f| k::BandFace {
            cylinder: match f.surface() {
                Surface::Cylinder(c) => Some(k::Round { frame: frame(c.frame(), c.sense()), radius: c.radius().mm() }),
                _ => None,
            },
            edges: f.uses().map(|u| band_edge(brep, ids, ids.edge_index(u.record().edge).unwrap_or(usize::MAX))).collect(),
        })
        .collect()
}
