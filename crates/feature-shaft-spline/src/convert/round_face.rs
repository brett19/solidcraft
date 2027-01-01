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
/// ([`band_edge`]). `None` where a cylinder has an edge that can't be read ([`readable`]).
#[must_use]
pub fn band_faces(view: &View<'_>) -> Option<Vec<k::BandFace>> {
    (0..view.face_count())
        .map(|f| {
            let Some(Surface::Cylinder(c)) = view.surface(f) else { return Some(k::BandFace::default()) };
            let edges = view.uses(f).into_iter().map(|(e, _)| readable(band_edge(view, e))).collect::<Option<_>>()?;
            Some(k::BandFace { cylinder: Some(k::Round { frame: frame(c.frame(), c.sense()), radius: c.radius().mm() }), edges })
        })
        .collect()
}

/// `edge`, where the band can be read by it: a rim from its circle alone, any other edge from its two
/// ends. One with neither is no edge that cuts the band, but one nothing is known of.
fn readable(edge: k::BandEdge) -> Option<k::BandEdge> {
    (edge.circle.is_some() || edge.ends.is_some()).then_some(edge)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A seam whose ends the kernel does not give is an edge that cannot be read, not one that cuts the
    /// band; rims are read from their circles alone.
    ///
    /// Test change: every edge of a body on scx has its ends, so they are taken off the edges read.
    #[test]
    fn a_seam_without_its_ends_is_not_read_as_an_open_band() {
        let shaft = solidcraft_kernel::cylinder(Vec3::ZERO, Vec3::Z, 10.0, 30.0).unwrap();
        let view = shaft.view().unwrap();
        let faces = band_faces(&view).expect("every edge of the shaft is read");
        assert!(faces.iter().any(|f| f.cylinder.is_some()));
        let edges: Vec<k::BandEdge> = (0..view.edge_count()).map(|e| band_edge(&view, e)).collect();
        assert!(edges.iter().any(|e| e.circle.is_some()));
        for edge in edges {
            let rim = edge.circle.is_some();
            assert_eq!(readable(k::BandEdge { ends: None, ..edge }).is_some(), rim);
        }
        let seam = k::BandEdge { line: true, ends: Some([Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 30.0)]), ..k::BandEdge::default() };
        assert!(readable(seam.clone()).is_some());
        assert!(readable(k::BandEdge { ends: None, ..seam }).is_none());
        // An edge the body does not have has nothing to read.
        assert!(readable(band_edge(&view, view.edge_count())).is_none());
    }
}
