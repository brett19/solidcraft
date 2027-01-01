//! The closest points of a run of exact curves (a sketch spline's or conic's pieces) and a body, a
//! point or another such run: main's `path_closest`, `path_point_closest` and `paths_closest`. Each
//! piece is measured alone by scx's certified contact search, as an edge is, and the nearest counts.

use scx_brep::{Brep, Document, Draft, EdgeGeom, EdgeId, EdgeShape, RegionId, ShellRecord, VertexRecord};
use scx_curve::Curve;
use scx_num::extent1d::Extent1d;
use solidcraft_values::Vec3;

use super::{BodyDistance, Members, Searched, curve_closest, exact_body, largest_coordinate, largest_of, least_of, members, v3};
use crate::body::{Body, bodyq_error, work};
use crate::{KernelError, PathSeg, Result};

const WHAT: &str = "measure";

/// Two ends of a piece this near (mm) are one vertex: a whole circle's or ellipse's.
const ONE_END: f64 = 1e-9;

fn no_pieces() -> KernelError {
    KernelError::Invalid(format!("{WHAT}: the curve has no pieces"))
}

/// Each piece of `path` as its exact curve over its interval.
fn pieces(path: &[PathSeg]) -> Result<Vec<(Curve, Extent1d)>> {
    if path.is_empty() {
        return Err(no_pieces());
    }
    path.iter()
        .map(|s| {
            let (curve, [a, b]) = crate::scx::ops::sweeps::path_curve(s)?;
            let over = Extent1d::new(a, b).filter(|_| a < b);
            Ok((curve, over.ok_or_else(|| KernelError::Invalid(format!("{WHAT}: a piece of the curve has no length")))?))
        })
        .collect()
}

/// The ends and the middle of each piece.
fn places(path: &[(Curve, Extent1d)]) -> Vec<Vec3> {
    path.iter().flat_map(|(c, over)| [over.min(), 0.5 * (over.min() + over.max()), over.max()].map(|t| v3(c.point(t)))).collect()
}

/// The size of the box round `places` (mm) and their largest coordinate.
fn size_and_reach(places: &[Vec3]) -> (f64, f64) {
    let mut b = solidcraft_geom::Aabb3::EMPTY;
    for p in places {
        b.add(*p);
    }
    let size = b.diagonal();
    (if size.is_finite() { size } else { 1.0 }, places.iter().map(|p| largest_of(*p)).fold(0.0, f64::max))
}

/// The closest points of `path`, a run of exact curves (a sketch spline's pieces), and the selected
/// faces or edges of `body`. `from` lies on the path. A mesh body gives `None`.
///
/// # Errors
/// A run of no pieces, or a piece without length or without an exact curve (a helix); a member the
/// body does not have; the kernel's failure to answer.
pub fn path_closest(path: &[PathSeg], body: &Body, to: Members) -> Result<Option<BodyDistance>> {
    let Some(brep) = exact_body(body)? else { return Ok(None) };
    let (faces, edges) = members(body, to)?;
    let path = pieces(path)?;
    let (size, reach) = size_and_reach(&places(&path));
    let size = size.max(body.size());
    let scale = || largest_coordinate(&[body]).max(reach);
    let found: Vec<Searched> =
        path.iter().map(|(curve, over)| curve_closest(curve, *over, brep, &faces, &edges, size, &scale)).collect::<Result<_>>()?;
    Ok(least_of(&found))
}

/// The closest points of two runs of exact curves. `from` lies on `a`, `to` on `b`.
///
/// # Errors
/// As [`path_closest`]'s.
pub fn paths_closest(a: &[PathSeg], b: &[PathSeg]) -> Result<BodyDistance> {
    let (a, b) = (pieces(a)?, pieces(b)?);
    let all: Vec<Vec3> = places(&a).into_iter().chain(places(&b)).collect();
    let (size, reach) = size_and_reach(&all);
    let wire = wire(&b)?;
    let edges: Vec<EdgeId> = wire.edges().map(|e| e.id()).collect();
    let found: Vec<Searched> =
        a.iter().map(|(curve, over)| curve_closest(curve, *over, &wire, &[], &edges, size, &|| reach)).collect::<Result<_>>()?;
    least_of(&found).ok_or_else(no_pieces)
}

/// The closest points of a run of exact curves and the point `p`. `from` lies on the path, `to` is
/// `p`.
///
/// # Errors
/// As [`path_closest`]'s, and a point that is not finite.
pub fn path_point_closest(path: &[PathSeg], p: Vec3) -> Result<BodyDistance> {
    let wire = wire(&pieces(path)?)?;
    let edges: Vec<EdgeId> = wire.edges().map(|e| e.id()).collect();
    let (mut budget, stop) = work();
    let near = scx_bodyq::closest_to_point(&wire, &[], &edges, super::p3(p), &mut budget, &stop).map_err(|e| bodyq_error(WHAT, e))?;
    let near = near.ok_or_else(no_pieces)?;
    Ok(BodyDistance { distance: near.distance.mm(), from: v3(near.point), to: p, exact: true, unproved: 0.0 })
}

/// A body of wires alone, one edge for each piece of `path`, each with vertices of its own.
fn wire(path: &[(Curve, Extent1d)]) -> Result<Brep> {
    let failed = |why: String| KernelError::Failed(format!("{WHAT}: the curve as edges: {why}"));
    let mut draft = Draft::new();
    for (curve, over) in path {
        let (start, end) = (curve.point(over.min()), curve.point(over.max()));
        let first = draft.add_vertex(VertexRecord::new(start)).map_err(|e| failed(format!("{e:?}")))?;
        let last =
            if start.distance(end) <= ONE_END { first } else { draft.add_vertex(VertexRecord::new(end)).map_err(|e| failed(format!("{e:?}")))? };
        let geom = EdgeGeom::new(EdgeShape::Curve { curve: curve.clone(), interval: *over }, [first, last]);
        let edge = draft.add_edge(geom).map_err(|e| failed(format!("{e:?}")))?;
        let mut shell = ShellRecord::new(RegionId::OUTSIDE);
        shell.wires.push(edge);
        draft.add_shell(shell).map_err(|e| failed(format!("{e:?}")))?;
    }
    draft.finish(&Document::default()).map(|(body, _)| body).map_err(|e| failed(format!("{:?}", e.cause)))
}

#[cfg(test)]
mod tests {
    use solidcraft_geom::prelude::*;
    use solidcraft_values::{Plane, Seg2, Vec2};

    use super::*;
    use crate::box_solid;

    /// The parabola y = x² / 10 for x from 0 to 20, a sketch's conic piece of weight 1 at the height `z`.
    fn parabola(z: f64) -> Vec<PathSeg> {
        let plane = Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y };
        let seg = Seg2::Conic { a: Vec2::new(0.0, 0.0), apex: Vec2::new(10.0, 0.0), b: Vec2::new(20.0, 40.0), w: 1.0 };
        vec![PathSeg::Curve { plane, seg }]
    }

    /// To a block whose wall is the plane x = 23, the parabola is nearest at its end (20, 40): 3. To
    /// the block's near upright edge at (23, 30) it is nearest where (x - 23) + (x² / 10 - 30) x / 5
    /// = 0. A mesh body has no exact faces.
    #[test]
    fn a_curve_is_measured_to_faces_and_edges() {
        let block = box_solid(Vec3::new(23.0, 30.0, 0.0), Vec3::new(40.0, 60.0, 10.0)).unwrap();
        let faces: Vec<usize> = (0..block.face_count()).collect();
        let d = path_closest(&parabola(5.0), &block, Members::Faces(&faces)).unwrap().unwrap();
        assert!((d.distance - 3.0).abs() < 1e-9 && d.exact, "{d:?}");
        assert!(d.from.dist(Vec3::new(20.0, 40.0, 5.0)) < 1e-9 && d.to.dist(Vec3::new(23.0, 40.0, 5.0)) < 1e-9, "{d:?}");
        let corner = Vec3::new(23.0, 30.0, 5.0);
        let upright = (0..block.edge_count()).find(|e| {
            block.edge_curve(*e).is_some_and(|c| {
                let [a, b] = c.interval();
                c.point(0.5 * (a + b)).is_some_and(|p| p.dist(corner) < 1e-9)
            })
        });
        let d = path_closest(&parabola(5.0), &block, Members::Edges(&[upright.unwrap()])).unwrap().unwrap();
        let x = d.from.x;
        let slope = (x - 23.0) + (x * x / 10.0 - 30.0) * x / 5.0;
        assert!(slope.abs() < 1e-6 && (d.from.y - x * x / 10.0).abs() < 1e-9, "{d:?}: {slope}");
        assert!((d.distance - Vec3::new(x, x * x / 10.0, 5.0).dist(corner)).abs() < 1e-9, "{d:?}");
        let mesh = crate::mesh_body(&[Vec3::ZERO, Vec3::X, Vec3::Y], &[[0, 1, 2]]).unwrap();
        assert!(path_closest(&parabola(5.0), &mesh, Members::Faces(&[0])).unwrap().is_none());
    }

    /// The same parabola 7 above itself is 7 from itself all along; a whole circle of radius 2 with
    /// its centre 10 below the apex is 8 from it, and a point at its centre is 10 from it. Every
    /// piece of a run counts, and a run of none is refused.
    #[test]
    fn a_curve_is_measured_to_another_curve_and_to_a_point() {
        let d = paths_closest(&parabola(0.0), &parabola(7.0)).unwrap();
        assert!((d.distance - 7.0).abs() < 1e-9, "{d:?}");
        let centre = Vec3::new(0.0, -10.0, 0.0);
        let round = |r: f64| [PathSeg::Arc { a: centre + Vec3::X * r, center: centre, axis: Vec3::Z, angle: std::f64::consts::TAU }];
        let d = paths_closest(&parabola(0.0), &round(2.0)).unwrap();
        assert!((d.distance - 8.0).abs() < 1e-9 && d.exact, "{d:?}");
        assert!(d.from.dist(Vec3::ZERO) < 1e-6 && d.to.dist(Vec3::new(0.0, -8.0, 0.0)) < 1e-6, "{d:?}");
        let d = path_point_closest(&parabola(0.0), centre).unwrap();
        assert!((d.distance - 10.0).abs() < 1e-9 && d.to == centre, "{d:?}");
        let mut run = vec![PathSeg::Line { a: Vec3::new(-50.0, 0.0, 0.0), b: Vec3::ZERO }];
        run.extend(parabola(0.0));
        let d = path_point_closest(&run, Vec3::new(-30.0, -4.0, 0.0)).unwrap();
        assert!((d.distance - 4.0).abs() < 1e-9 && d.from.dist(Vec3::new(-30.0, 0.0, 0.0)) < 1e-9, "{d:?}");
        assert!(path_point_closest(&[], centre).is_err() && paths_closest(&run, &[]).is_err());
    }
}
