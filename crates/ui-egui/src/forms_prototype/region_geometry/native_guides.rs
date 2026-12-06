//! Exact world Bezier restrictions of retained native logical guide routes.
//! Native edge intervals are intrinsic; analytic conic angles are mapped through
//! the public exact form adapter, never used as rational spline parameters.
use super::curve_pieces;
use super::native_face::{RawSurface, raw_surface};
use scx_brep::{EdgeId, EdgeShape, FaceId, UseGeom};
use scx_curve::Curve;
use solidcraft_engine::{
    doc::{
        forms::{DisplayGuidePoint, NativeGuide, NativeGuides},
        kernel::Body,
    },
    geom::bspline::{CurveN, HPoint},
};
#[cfg(test)]
use solidcraft_kernel::api::Vec3;
use std::collections::{BTreeMap, btree_map::Entry};

type Result<T> = std::result::Result<T, String>;
const MAX_CONTROLS: usize = 16_384;
const MAX_ROUTES: usize = 65_536;

struct EdgePieces {
    edge: [usize; 2],
    /// World homogeneous controls in the logical edge's direction. The local
    /// parameter of a conic piece is rational, not its intrinsic native angle.
    pieces: Vec<Vec<HPoint>>,
}
fn spend(remaining: &mut usize, work: usize) -> Result<()> {
    *remaining = remaining.checked_sub(work).ok_or("exact native Form guide extraction exceeded its work budget")?;
    Ok(())
}
/// Preparation runs on the existing CAD worker. No display mesh or sampled
/// guide positions can supply an omitted native route.
pub(super) fn edge_pieces(native: &NativeGuides, guide: &NativeGuide, remaining: &mut usize) -> Result<Vec<Vec<HPoint>>> {
    let mut result = world_beziers(native, std::slice::from_ref(guide), remaining)?;
    let extracted = result.pop().ok_or("native logical Form edge has no extracted source")?;
    if extracted.edge != guide.edge || !result.is_empty() {
        return Err("native logical Form edge lost its source identity".into());
    }
    Ok(extracted.pieces)
}
fn world_beziers(native: &NativeGuides, guides: &[NativeGuide], remaining: &mut usize) -> Result<Vec<EdgePieces>> {
    if guides.is_empty() || guides.len() > MAX_ROUTES {
        return Err("native Form guide route count exceeds its budget".into());
    }
    spend(remaining, guides.len())?;
    let mut surfaces = BTreeMap::new();
    let mut used = BTreeMap::new();
    let mut result = Vec::with_capacity(guides.len());
    let mut output_controls = 0_usize;
    for edge in guides {
        if edge.edge[0] >= edge.edge[1] || used.insert(edge.edge, ()).is_some() || edge.pieces.is_empty() || edge.pieces.len() > MAX_ROUTES {
            return Err("native Form guides require distinct directed logical edges and complete pieces".into());
        }
        spend(remaining, edge.pieces.len())?;
        let mut pieces = Vec::new();
        for route in &edge.pieces {
            if route.points.len() < 2 || route.points.len() > MAX_CONTROLS {
                return Err("native Form guide station count exceeds its budget".into());
            }
            spend(remaining, route.points.len())?;
            let brep = native.body.scx().map_err(|error| error.to_string())?;
            let face_id = native.body.face_id(route.face as usize).map_err(|_| "native Form guide lost its exact face")?;
            let face = brep.face(face_id).ok_or("native Form guide lost its exact face")?;
            if face.loops().len() > 4096 {
                return Err("native Form guide face exceeds its loop budget".into());
            }
            let face_uses = face
                .loops()
                .try_fold(0_usize, |count, wire| count.checked_add(wire.len()))
                .ok_or("native Form guide face-use size overflowed")?;
            if face_uses > 4096 {
                return Err("native Form guide face exceeds its edge-use budget".into());
            }
            let scan_work = route
                .points
                .len()
                .checked_mul(face_uses + face.loops().len())
                .and_then(|work| work.checked_mul(4))
                .ok_or("native Form guide scan size overflowed")?;
            spend(remaining, scan_work)?;
            for pair in route.points.windows(2) {
                let (a, b) = (&pair[0], &pair[1]);
                let extracted = match (a, b) {
                    (DisplayGuidePoint::Edge { edge: a_edge, parameter: a }, DisplayGuidePoint::Edge { edge: b_edge, parameter: b })
                        if a_edge == b_edge =>
                    {
                        let edge_id = native.body.edge_id(*a_edge as usize).map_err(|_| "missing intrinsic Form guide edge")?;
                        if !face.uses().any(|use_| use_.edge().id() == edge_id) {
                            return Err("native Form rim station does not belong to its routed face".into());
                        }
                        intrinsic_edge_pieces(&native.body, edge_id, [*a, *b], remaining)?
                    }
                    _ => {
                        let surface = match surfaces.entry(route.face) {
                            Entry::Occupied(entry) => entry.into_mut(),
                            Entry::Vacant(entry) => entry.insert(guide_surface(face.surface(), remaining)?),
                        };
                        let a = station_uv(&native.body, face_id, a, remaining)?;
                        let b = station_uv(&native.body, face_id, b, remaining)?;
                        surface_line(surface, a, b, remaining)?
                    }
                };
                if pieces.len().checked_add(extracted.len()).is_none_or(|count| count > MAX_ROUTES) {
                    return Err("native Form guide Bezier count exceeds its budget".into());
                }
                output_controls =
                    output_controls.checked_add(extracted.iter().map(Vec::len).sum::<usize>()).ok_or("native Form guide output size overflowed")?;
                if output_controls > 262_144 {
                    return Err("native Form guide output exceeds its coefficient budget".into());
                }
                pieces.extend(extracted);
            }
        }
        if pieces.is_empty() {
            return Err("native logical Form edge has no exact curve restrictions".into());
        }
        result.push(EdgePieces { edge: edge.edge, pieces });
    }
    Ok(result)
}
fn guide_surface(surface: &scx_surface::Surface, remaining: &mut usize) -> Result<RawSurface> {
    // Only a plane's or a NURBS face's own parameters are the display UV; an analytic
    // surface's angles must not be mistaken for it.
    if !matches!(surface, scx_surface::Surface::Plane(_) | scx_surface::Surface::Nurbs(_)) {
        return Err("native Form UV guide extraction requires a saved raw planar or NURBS form; analytic display UV mapping is not implemented".into());
    }
    raw_surface(surface, remaining)
}
fn station_uv(body: &Body, face: FaceId, station: &DisplayGuidePoint, remaining: &mut usize) -> Result<[f64; 2]> {
    match *station {
        DisplayGuidePoint::Surface(point) => {
            if !point[0].is_finite() || !point[1].is_finite() {
                return Err("nonfinite native Form surface station".into());
            }
            Ok(point)
        }
        DisplayGuidePoint::Edge { edge, parameter } => {
            let edge = body.edge_id(edge as usize).map_err(|_| "missing intrinsic Form guide edge")?;
            let brep = body.scx().map_err(|error| error.to_string())?;
            let source = brep.face(face).ok_or("missing native Form guide face")?;
            let native_edge = brep.edge(edge).ok_or("missing intrinsic Form guide edge")?;
            let EdgeShape::Curve { interval, .. } = native_edge.shape() else { return Err("intrinsic Form guide edge has no curve".into()) };
            if !parameter.is_finite() || parameter < interval.min() || parameter > interval.max() {
                return Err("native Form guide station escaped its edge interval".into());
            }
            let mut uses = source.uses().filter(|use_| use_.edge().id() == edge);
            let use_ = uses.next().ok_or("native Form edge station does not belong to its face")?;
            if uses.next().is_some() {
                return Err("native Form edge station has ambiguous seam-side UV provenance".into());
            }
            let UseGeom::Pcurve { curve, interval } = use_.geom() else {
                return Err("native Form station pcurve has no interval".into());
            };
            spend(remaining, 64)?;
            let [a, b] = [interval.min(), interval.max()];
            if !a.is_finite() || !b.is_finite() || a >= b {
                return Err("native Form station pcurve has an invalid interval".into());
            }
            let uv = curve.point(parameter.clamp(a, b));
            if !uv.x.is_finite() || !uv.y.is_finite() {
                return Err("native Form station parameters are nonfinite".into());
            }
            Ok([uv.x, uv.y])
        }
    }
}
fn surface_line(surface: &RawSurface, a: [f64; 2], b: [f64; 2], remaining: &mut usize) -> Result<Vec<Vec<HPoint>>> {
    match surface {
        RawSurface::Plane { origin, du, dv } => {
            spend(remaining, 8)?;
            let points = [a, b].map(|uv| HPoint::weighted(*origin + *du * uv[0] + *dv * uv[1], 1.0));
            if points.iter().any(|point| !point.is_finite()) {
                return Err("native planar Form guide overflowed".into());
            }
            Ok(vec![points.to_vec()])
        }
        RawSurface::Nurbs(surface) => {
            let degree = surface.degree();
            let moving = [usize::from(a[0] != b[0]) * degree[0], usize::from(a[1] != b[1]) * degree[1]];
            let work = (surface.knots()[0].len() + surface.knots()[1].len() + 2)
                .checked_mul(degree[0] + 1)
                .and_then(|work| work.checked_mul(degree[1] + 1))
                .and_then(|work| work.checked_mul(moving[0] + 1))
                .and_then(|work| work.checked_mul(moving[1] + 1))
                .ok_or("native Form parameter-line work overflowed")?;
            spend(remaining, work)?;
            if a == b {
                let point = HPoint::weighted(surface.eval(a[0], a[1]).map_err(|error| error.to_string())?, 1.0);
                return Ok(vec![vec![point, point]]);
            }
            let (knots, controls) = surface.parameter_line(a, b).map_err(|error| error.to_string())?;
            let degree = knots.len().checked_sub(controls.len() + 1).ok_or("invalid native Form parameter-line degree")?;
            let curve = CurveN { degree, knots, ctrl: controls.into_iter().map(|point| [point.x, point.y, point.z, point.w]).collect() };
            Ok(curve_pieces::bezier_pieces(&curve, remaining).map_err(str::to_owned)?.into_iter().map(|piece| piece.controls).collect())
        }
    }
}
fn intrinsic_edge_pieces(body: &Body, edge: EdgeId, range: [f64; 2], remaining: &mut usize) -> Result<Vec<Vec<HPoint>>> {
    let brep = body.scx().map_err(|error| error.to_string())?;
    let edge = brep.edge(edge).ok_or("missing native Form intrinsic curve")?;
    let EdgeShape::Curve { curve, interval } = edge.shape() else { return Err("native Form intrinsic edge has no curve".into()) };
    if range.iter().any(|value| !value.is_finite() || *value < interval.min() || *value > interval.max()) || range[0] == range[1] {
        return Err("native Form curve restriction has no valid intrinsic interval".into());
    }
    let reversed = range[1] < range[0];
    let range = [range[0].min(range[1]), range[0].max(range[1])];
    let mut pieces = source_curve(curve, range, remaining)?;
    if reversed {
        pieces.reverse();
        for piece in &mut pieces {
            piece.reverse();
        }
    }
    Ok(pieces)
}
fn source_curve(source: &Curve, range: [f64; 2], remaining: &mut usize) -> Result<Vec<Vec<HPoint>>> {
    let mut budget = scx_num::budget::Budget::new(*remaining as u64);
    let pieces = solidcraft_kernel::services::form_guide_curves::source_curve(source, range, &mut budget);
    *remaining = usize::try_from(budget.remaining()).unwrap_or(usize::MAX).min(*remaining);
    pieces
        .map(|pieces| pieces.into_iter().map(|piece| piece.into_iter().map(|[x, y, z, w]| HPoint { x, y, z, w }).collect()).collect())
        .map_err(|error| error.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_engine::geom::Vec3Geom as _;
    use solidcraft_engine::{
        doc::{
            forms::NativeGuide,
            forms::DisplayGuide,
            kernel,
        },
        geom::bspline::NurbsSurface,
    };
    use scx_num::vector3d::{Point3, Vec3 as ScxVec3};

    fn frame() -> scx_num::frame::Frame {
        scx_num::frame::Frame::new(Point3::new(3.0, -2.0, 1.0), ScxVec3::new(0.0, 0.0, 1.0), ScxVec3::new(1.0, 0.0, 0.0)).unwrap()
    }
    fn point(curve: &Curve, t: f64) -> Vec3 {
        let p = curve.point(t);
        Vec3::new(p.x, p.y, p.z)
    }
    fn ends(pieces: &[Vec<HPoint>]) -> [Vec3; 2] {
        [pieces.first().unwrap().first().unwrap().project().unwrap(), pieces.last().unwrap().last().unwrap().project().unwrap()]
    }
    fn at(controls: &[HPoint], t: f64) -> Vec3 {
        let mut row = controls.to_vec();
        while row.len() > 1 {
            row = row.windows(2).map(|pair| pair[0] * (1.0 - t) + pair[1] * t).collect();
        }
        row[0].project().unwrap()
    }
    #[test]
    fn analytic_conic_restrictions_use_the_form_parameter_map_and_cross_the_quarter_seam() {
        let length = scx_num::units::Length::from_mm;
        let circle = Curve::Circle(scx_curve::Circle::new(frame(), length(4.0), scx_num::frame::Sense::Forward).unwrap());
        let ellipse = Curve::Ellipse(scx_curve::Ellipse::new(frame(), length(4.0), length(2.0), scx_num::frame::Sense::Forward).unwrap());
        for source in [circle, ellipse] {
            for range in [[0.17, 1.2], [5.8, 6.5], [-0.3, 0.7]] {
                let pieces = source_curve(&source, range, &mut 1_000_000).unwrap();
                let [a, b] = ends(&pieces);
                assert!(a.dist(point(&source, range[0])) < 1e-12);
                assert!(b.dist(point(&source, range[1])) < 1e-12);
                assert!(pieces.iter().flatten().all(|point| point.is_finite() && point.w > 0.0));
                for piece in pieces {
                    let point = at(&piece, 0.37) - Vec3::new(3.0, -2.0, 1.0);
                    let ry = if matches!(source, Curve::Circle(_)) { 4.0 } else { 2.0 };
                    assert!((point.x * point.x / 16.0 + point.y * point.y / (ry * ry) - 1.0).abs() < 1e-12);
                }
            }
        }
    }
    #[test]
    fn native_rim_routes_preserve_intrinsic_basis_logical_identity_and_reverse_direction() {
        let body = kernel::cylinder(Vec3::ZERO, Vec3::Z, 4.0, 5.0).unwrap();
        let brep = body.scx().unwrap();
        let edge = brep.edges().find(|edge| matches!(edge.shape(), EdgeShape::Curve { curve: Curve::Circle(_), .. })).unwrap();
        let id = edge.id();
        let EdgeShape::Curve { curve: expected, interval } = edge.shape() else { unreachable!() };
        let [a, b] = [interval.min(), interval.max()];
        let range = [a * 0.83 + b * 0.17, a * 0.23 + b * 0.77];
        let face = body.face_index(edge.uses().next().unwrap().face().id()).unwrap() as u32;
        let id = body.edge_index(id).unwrap() as u32;
        for reversed in [false, true] {
            let range = if reversed { [range[1], range[0]] } else { range };
            let source = NativeGuides {
                body: body.clone(),
                edges: vec![NativeGuide {
                    edge: [7, 19],
                    pieces: vec![DisplayGuide {
                        face,
                        points: range.map(|parameter| DisplayGuidePoint::Edge { edge: id, parameter }).to_vec(),
                    }],
                }],
            };
            let output = world_beziers(&source, &source.edges, &mut 1_000_000).unwrap();
            assert_eq!(output.len(), 1);
            assert_eq!(output[0].edge, [7, 19]);
            let [a, b] = ends(&output[0].pieces);
            assert!(a.dist(point(expected, range[0])) < 1e-10);
            assert!(b.dist(point(expected, range[1])) < 1e-10);
        }
    }
    #[test]
    fn native_uv_and_edge_station_routes_use_one_raw_nurbs_chart_exactly() {
        let surface = NurbsSurface::from_homogeneous(
            [1, 1],
            [vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]],
            vec![
                HPoint::weighted(Vec3::new(0.0, 0.0, 0.0), 1.0),
                HPoint::weighted(Vec3::new(10.0, 0.0, 0.0), 1.0),
                HPoint::weighted(Vec3::new(0.0, 8.0, 0.0), 1.0),
                HPoint::weighted(Vec3::new(10.0, 8.0, 3.0), 1.0),
            ],
        )
        .unwrap();
        let body = kernel::nurbs_sheet(&surface).unwrap();
        let brep = body.scx().unwrap();
        let face = brep.faces().next().unwrap();
        let face_id = face.id();
        let use_ = face.uses().next().expect("native sheet has a boundary");
        let EdgeShape::Curve { interval, .. } = use_.edge().shape() else { panic!("native sheet edge has a curve") };
        let parameter = interval.min() * 0.65 + interval.max() * 0.35;
        let UseGeom::Pcurve { curve: pcurve, .. } = use_.geom() else { panic!("native sheet use has a pcurve") };
        let uv = pcurve.point(parameter);
        let uv = [uv.x, uv.y];
        let edge_index = body.edge_index(use_.edge().id()).unwrap() as u32;
        let face_index = body.face_index(face_id).unwrap() as u32;
        let target = [0.7, 0.6];
        let source = NativeGuides {
            body,
            edges: vec![NativeGuide {
                edge: [2, 8],
                pieces: vec![DisplayGuide {
                    face: face_index,
                    points: vec![
                        DisplayGuidePoint::Edge { edge: edge_index, parameter },
                        DisplayGuidePoint::Surface(target),
                    ],
                }],
            }],
        };
        let output = world_beziers(&source, &source.edges, &mut 1_000_000).unwrap();
        let [a, b] = ends(&output[0].pieces);
        assert!(a.dist(surface.eval(uv[0], uv[1]).unwrap()) < 1e-12);
        assert!(b.dist(surface.eval(target[0], target[1]).unwrap()) < 1e-12);
        assert_eq!(output[0].pieces.len(), 1);
        assert!(at(&output[0].pieces[0], 0.5).dist(surface.eval((uv[0] + target[0]) * 0.5, (uv[1] + target[1]) * 0.5).unwrap()) < 1e-12);
    }
    #[test]
    fn exact_native_extraction_refuses_unmapped_analytic_uv_procedural_and_hostile_sources() {
        let length = scx_num::units::Length::from_mm;
        let raw = scx_surface::Surface::Cylinder(scx_surface::Cylinder::new(frame(), length(2.0), scx_num::frame::Sense::Forward).unwrap());
        assert!(guide_surface(&raw, &mut 1_000_000).is_err());
        let knots = scx_nurbs::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0]).unwrap();
        let curve = Curve::Nurbs(std::sync::Arc::new(scx_nurbs::NurbsCurve::new(knots, vec![[0.0; 3], [1.0; 3]], None).unwrap()));
        assert!(source_curve(&curve, [0.0, 1.0], &mut 0).is_err());
        // An oversized spline or a surface-intersection curve is not representable in scx's
        // validated curve type.
    }
}
