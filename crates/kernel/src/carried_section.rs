//! A section swept along a long smooth path of many lines and arcs as a solid of few faces
//! ([`sweep_smooth`]): one B-spline face for each side of the section along the whole path, and a
//! plane at each end, where the sweep piece by piece ([`crate::sweep`]) makes a face for each side
//! of each piece, hundreds along a spline's arcs (main's #35311).
//!
//! The sides are the section's rails ([`crate::carried`]): cubic along the path, within a given
//! tolerance of where the section goes, and the section's own line or arc exactly across it. The
//! solid is written here from them in scx's neutral model, with every edge's exact pcurve, and scx
//! reads it as it reads any body ([`crate::scx::handover::from_neutral`]); nothing is swept, sewn or
//! intersected. The reader measures every edge against its faces, but does not look for faces that
//! cross, so a path that comes back near its own weld is left to the sweep piece by piece, which joins the
//! two passes ([`keeps_clear`]).

use scx_cadir_model as model;
use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath;
use solidcraft_values::{Plane, Region2, Seg2, Vec2, Vec3};

pub use crate::carried::PathEnd;
use crate::carried::{Station, keeps_clear, rail, rail_knots, stations};
use crate::{Body, KernelError, PathSeg, Result};

/// The model's tolerance, mm: its points, curves and faces agree to rounding.
const TOLERANCE: f64 = 1e-6;

/// One side of the section as a NURBS curve in its plane: its control points with their weights, on
/// its knots, from 0 to `end`.
struct Side {
    controls: Vec<(Vec2, f64)>,
    knots: Vec<f64>,
    end: f64,
    round: bool,
}

impl Side {
    /// One Bézier piece through `controls` (with their weights, where `round`).
    fn bezier(controls: Vec<(Vec2, f64)>, round: bool) -> Side {
        let n = controls.len();
        Side { controls, knots: [vec![0.0; n], vec![1.0; n]].concat(), end: 1.0, round }
    }

    /// A segment as it is: an arc as rational quadratics of a quarter turn at most, a line, a conic or
    /// a Bézier piece on its own points.
    fn of(seg: &Seg2) -> Option<Side> {
        match *seg {
            Seg2::Line { a, b } => Some(Side::bezier(vec![(a, 1.0), (b, 1.0)], false)),
            Seg2::Arc { center, radius, start, sweep } => {
                let n = (sweep.abs() / std::f64::consts::FRAC_PI_2 - 1e-9).ceil().max(1.0);
                let half = sweep / n / 2.0;
                let w = half.det_cos();
                let on = |angle: f64, r: f64| center + Vec2::from_angle(angle) * r;
                let mut controls = vec![(seg.start(), 1.0)];
                let mut knots = vec![0.0; 3];
                for i in 1..=n as usize {
                    let end = start + 2.0 * half * i as f64;
                    controls.push((on(end - half, radius / w), w));
                    controls.push((if i == n as usize { seg.end() } else { on(end, radius) }, 1.0));
                    knots.extend([i as f64; 2]);
                }
                knots.push(n);
                Some(Side { controls, knots, end: n, round: true })
            }
            Seg2::Conic { a, apex, b, w } => Some(Side::bezier(vec![(a, 1.0), (apex, w), (b, 1.0)], true)),
            Seg2::Cubic { p0, p1, p2, p3 } => Some(Side::bezier([p0, p1, p2, p3].map(|p| (p, 1.0)).to_vec(), false)),
            Seg2::Bezier { n, p } => Some(Side::bezier(p.get(..=usize::from(n))?.iter().map(|q| (*q, 1.0)).collect(), false)),
        }
    }

    /// No point of the side, `seg`, is farther from the path than this: a curve stays within its control
    /// points, an arc within its circle.
    fn reach(&self, seg: &Seg2) -> f64 {
        let controls = self.controls.iter().map(|(q, _)| q.len()).fold(0.0, f64::max);
        match *seg {
            Seg2::Arc { center, radius, .. } => controls.min(center.len() + radius),
            _ => controls,
        }
    }

    fn degree(&self) -> Result<u32> {
        degree(&self.knots, self.controls.len())
    }

    fn weights(&self) -> Option<Vec<f64>> {
        self.round.then(|| self.controls.iter().map(|(_, w)| *w).collect())
    }

    /// The side in space at station `at`.
    fn edge(&self, at: &Station) -> Result<model::NurbsCurve> {
        let points = self.controls.iter().map(|(q, _)| at.point(*q).into()).collect();
        Ok(model::NurbsCurve { degree: self.degree()?, knots: self.knots.clone(), points, weights: self.weights(), periodic: false })
    }

    /// The side on a plane with the section's axes, at `size` of its whole size.
    fn flat(&self, size: f64) -> Result<model::Pcurve> {
        let points = self.controls.iter().map(|(q, _)| [q.x * size, q.y * size]).collect();
        Ok(model::Pcurve::Nurbs(model::NurbsPcurve { degree: self.degree()?, knots: self.knots.clone(), points, weights: self.weights() }))
    }

    /// The face the side sweeps through the stations `along`: u runs along the side, v along the path.
    fn wall(&self, along: &[Station]) -> Result<model::SurfaceCarrier> {
        let points: Vec<Vec<[f64; 3]>> = self.controls.iter().map(|(q, _)| rail(along, *q).into_iter().map(Into::into).collect()).collect();
        let long = points.first().map_or(0, Vec::len);
        Ok(model::SurfaceCarrier::Nurbs(model::NurbsSurface {
            u_degree: self.degree()?,
            v_degree: 3,
            u_knots: self.knots.clone(),
            v_knots: rail_knots(along),
            weights: self.weights().map(|w| w.into_iter().map(|w| vec![w; long]).collect()),
            points,
            u_periodic: false,
            v_periodic: false,
        }))
    }
}

/// The degree of a spline of `points` control points on `knots`.
fn degree(knots: &[f64], points: usize) -> Result<u32> {
    let degree = knots.len().checked_sub(points + 1).and_then(|d| u32::try_from(d).ok());
    degree.ok_or_else(|| bad("a side whose knots do not fit its points"))
}

fn bad(what: &str) -> KernelError {
    KernelError::Failed(format!("smooth sweep: {what}"))
}

/// `region`, on `plane` at the start of `path` and square to it, swept along `path` (lines and arcs
/// each running on smoothly from the one before), turning with it: one face for each side of the
/// region, within `tolerance` (mm) of the exact sweep, and a plane at each end. Each of `ends` may
/// shrink toward the path over a length of it ([`PathEnd`]), to a tip a few hundredths of the region's
/// size; where one shrinks straight, the crease there parts each side's face in two. Round a path that
/// closes smoothly there are no ends: each side is two faces, and where the path leaves its plane
/// the turn the section would come back with is taken back evenly along it.
///
/// `None` where the section or the path is not one this sweeps: a region with holes; a closed path with a
/// shaped end, one shorter than its ends, with a corner, another curve, an arc tighter than the region
/// reaches toward its axis, one that may bring the region back to itself (a crossing, or a pass within twice what it
/// reaches from the path), or a bend the tolerance cannot be held round.
///
/// # Errors
/// [`KernelError::Stopped`] where the work was stopped; else the kernel's, for a body scx does not read.
pub fn sweep_smooth(plane: &Plane, region: &Region2, path: &[PathSeg], tolerance: f64, ends: [PathEnd; 2]) -> Result<Option<Body>> {
    let outer = region.outer.ccw();
    let Some(sides) = outer.segs.iter().map(Side::of).collect::<Option<Vec<Side>>>() else { return Ok(None) };
    if !region.holes.is_empty() || sides.len() < 2 {
        return Ok(None);
    }
    let width = sides.iter().zip(&outer.segs).map(|(side, seg)| side.reach(seg)).fold(0.0, f64::max);
    if !keeps_clear(path, width + tolerance) {
        return Ok(None);
    }
    // each side's start and middle: an arc reaches further than its ends
    let points: Vec<Vec2> = outer.segs.iter().flat_map(|s| [s.start(), s.point_at(0.5)]).collect();
    let Some(along) = stations(path, plane.x, plane.y, &points, tolerance, ends) else { return Ok(None) };
    let given = solidcraft_kernel_api::NeutralBody {
        model: written(&sides, &along.stretches, along.closed)?,
        faces: Vec::new(),
        edges: Vec::new(),
        not_kept: Vec::new(),
    };
    let read = crate::guard("a smooth sweep", || crate::scx::handover::from_neutral(&given).map_err(KernelError::from));
    match read {
        Ok(read) => Ok(Some(Body::of_scx(read.body))),
        Err(_) if crate::watch::cancelled() => Err(KernelError::Stopped("smooth sweep cancelled".into())),
        Err(e) => {
            log::warn!("a smooth sweep of {} sides along {} pieces was not read: {e}", sides.len(), path.len());
            Err(e)
        }
    }
}

/// The model of one solid as it is written: its faces' loops and edges numbered in the order made.
struct Writer {
    model: model::Model,
}

impl Writer {
    fn new() -> Self {
        let (body, region, shell) = ("b0".to_owned(), "r0".to_owned(), "sh0".to_owned());
        Writer {
            model: model::Model {
                units: model::LengthUnit::Millimetre,
                tolerance: Some(TOLERANCE),
                description: Vec::new(),
                bodies: vec![model::Body {
                    id: body.clone(),
                    name: None,
                    kind: model::BodyKind::Solid,
                    regions: vec![region.clone()],
                    placement: None,
                }],
                regions: vec![model::Region { id: region.clone(), body, shells: vec![shell.clone()] }],
                shells: vec![model::Shell { id: shell, region, faces: Vec::new(), wire_edges: Vec::new(), free_vertices: Vec::new() }],
                faces: Vec::new(),
                loops: Vec::new(),
                coedges: Vec::new(),
                edges: Vec::new(),
                vertices: Vec::new(),
                curves: Vec::new(),
                surfaces: Vec::new(),
                sources: Vec::new(),
            },
        }
    }

    fn vertex(&mut self, at: Vec3) {
        let id = format!("v{}", self.model.vertices.len());
        self.model.vertices.push(model::Vertex { id, point: at.into(), tolerance: None });
    }

    /// The edge along the whole of `curve`, from vertex `a` to vertex `b`.
    fn edge(&mut self, curve: model::NurbsCurve, interval: [f64; 2], a: usize, b: usize) {
        let e = self.model.edges.len();
        let id = format!("k{e}");
        self.model.curves.push(model::Curve { id: id.clone(), carrier: model::CurveCarrier::Nurbs(curve) });
        self.model.edges.push(model::Edge {
            id: format!("e{e}"),
            carrier: model::EdgeCarrier::Bounded { curve: id, interval },
            start: format!("v{a}"),
            end: format!("v{b}"),
            tolerance: None,
        });
    }

    /// The face on `carrier` bounded by `ring`: each edge, whether it is run from its start, and its
    /// image. The ring goes counter-clockwise about the surface's own normal; `out` says whether that
    /// one points out of the solid, and where it does not the ring is written the other way round.
    fn face(&mut self, carrier: model::SurfaceCarrier, out: bool, mut ring: Vec<(usize, bool, model::Pcurve)>) {
        let f = self.model.faces.len();
        let (id, surface, bound) = (format!("f{f}"), format!("s{f}"), format!("l{f}"));
        if !out {
            ring.reverse();
        }
        let sense = |forward: bool| if forward { model::Sense::Forward } else { model::Sense::Reversed };
        let mut uses = Vec::with_capacity(ring.len());
        for (k, (edge, forward, pcurve)) in ring.into_iter().enumerate() {
            let use_id = format!("c{f}.{k}");
            self.model.coedges.push(model::Coedge {
                id: use_id.clone(),
                owner_loop: bound.clone(),
                edge: format!("e{edge}"),
                sense: sense(forward == out),
                pcurve: Some(pcurve),
            });
            uses.push(use_id);
        }
        self.model.loops.push(model::Loop { id: bound.clone(), face: id.clone(), boundary: model::Boundary::Ring(uses) });
        self.model.surfaces.push(model::Surface { id: surface.clone(), carrier });
        for shell in &mut self.model.shells {
            shell.faces.push(id.clone());
            self.model.faces.push(model::Face {
                id: id.clone(),
                shell: shell.id.clone(),
                surface: surface.clone(),
                sense: sense(out),
                loops: model::FaceLoops::Classified { outer: bound.clone(), inner: Vec::new() },
                tolerance: None,
            });
        }
    }
}

/// The solid of `sides` along `stretches`, each through its stations.
fn written(sides: &[Side], stretches: &[Vec<Station>], closed: bool) -> Result<model::Model> {
    let n = sides.len();
    // The rings of edges: where each stretch starts, and at the path's end (which a closed path's
    // start is). A stretch of walls runs from each ring to the next.
    let mut rings: Vec<&Station> = stretches.iter().filter_map(|at| at.first()).collect();
    if !closed {
        rings.extend(stretches.last().and_then(|at| at.last()));
    }
    let corner = |side: &Side| side.controls.first().map(|(q, _)| *q).ok_or_else(|| bad("a side with no points"));
    let mut w = Writer::new();
    for (r, station) in rings.iter().enumerate() {
        for (i, side) in sides.iter().enumerate() {
            w.vertex(station.point(corner(side)?));
            w.edge(side.edge(station)?, [0.0, side.end], r * n + i, r * n + (i + 1) % n);
        }
    }
    for (k, along) in stretches.iter().enumerate() {
        let (from, to) = (k, (k + 1) % rings.len().max(1));
        let knots = rail_knots(along);
        let (Some(&low), Some(&high)) = (knots.first(), knots.last()) else { return Err(bad("no stations")) };
        // the edges along the path: where side i starts
        let rail_at = |i: usize| rings.len() * n + k * n + i % n;
        for (i, side) in sides.iter().enumerate() {
            let points = rail(along, corner(side)?).into_iter().map(Into::into).collect();
            let curve = model::NurbsCurve { degree: 3, knots: knots.clone(), points, weights: None, periodic: false };
            w.edge(curve, [low, high], from * n + i, to * n + i);
        }
        for (i, side) in sides.iter().enumerate() {
            // seen from outside, u runs round the section and v along the path: along the first
            // ring, up the next side's rail, back along the second ring, down this side's
            let across = |v: f64| model::Pcurve::Line { origin: [0.0, v], direction: [1.0, 0.0] };
            let up = |u: f64| model::Pcurve::Line { origin: [u, 0.0], direction: [0.0, 1.0] };
            let ring = vec![
                (from * n + i, true, across(low)),
                (rail_at(i + 1), true, up(side.end)),
                (to * n + i, false, across(high)),
                (rail_at(i), false, up(0.0)),
            ];
            w.face(side.wall(along)?, true, ring);
        }
    }
    if !closed {
        // the section's plane looks along the path: out of the body at its end, into it at its start
        let end = rings.len().saturating_sub(1);
        for (r, station) in rings.iter().enumerate().filter(|(r, _)| [0, end].contains(r)) {
            let frame = model::Frame { origin: station.origin.into(), axis: station.x.cross(station.y).into(), x: station.x.into() };
            let ring = sides.iter().enumerate().map(|(i, side)| Ok((r * n + i, true, side.flat(station.size)?)));
            w.face(model::SurfaceCarrier::Plane { frame }, r == end, ring.collect::<Result<_>>()?);
        }
    }
    Ok(w.model)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Loop2;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    const SQUARE: [PathEnd; 2] = [PathEnd::Square; 2];

    /// Legs 6 and 6 from the path, its long side bulged out by an arc (`round`) or straight.
    fn section(round: bool) -> Region2 {
        let [a, b, c] = [Vec2::new(0.0, 0.0), Vec2::new(6.0, 0.0), Vec2::new(0.0, 6.0)];
        let face = if round {
            // a quarter circle of radius 6 about the corner
            Seg2::Arc { center: a, radius: 6.0, start: 0.0, sweep: FRAC_PI_2 }
        } else {
            Seg2::Line { a: b, b: c }
        };
        Region2 { outer: Loop2 { segs: vec![Seg2::Line { a, b }, face, Seg2::Line { a: c, b: a }] }, holes: Vec::new() }
    }

    /// The volume of `body`, once its check finds nothing and it has `faces` faces.
    fn checked(body: &Body, faces: usize, what: &str) -> f64 {
        let v = crate::validity(body);
        assert!(v.check.is_ok(), "{what}: {v:?}");
        assert_eq!(body.face_count(), faces, "{what}");
        crate::measure(body).unwrap().volume
    }

    /// A line, a quarter arc and a line: five faces, the volume Pappus gives to a thousandth, for a
    /// straight face and a round one; round a whole circle, two faces a side and no ends. The
    /// region drawn clockwise is the same body.
    #[test]
    fn a_smooth_path_s_solid_has_a_face_a_side() {
        let v = Vec3::new;
        let path = [
            PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(50.0, 0.0, 0.0) },
            PathSeg::Arc { a: v(50.0, 0.0, 0.0), center: v(50.0, 50.0, 0.0), axis: v(0.0, 0.0, 1.0), angle: FRAC_PI_2 },
            PathSeg::Line { a: v(100.0, 50.0, 0.0), b: v(100.0, 100.0, 0.0) },
        ];
        let start = Plane { origin: v(0.0, 0.0, 0.0), x: v(0.0, 1.0, 0.0), y: v(0.0, 0.0, 1.0) };
        let circle = [PathSeg::Arc { a: v(50.0, 0.0, 0.0), center: Vec3::ZERO, axis: v(0.0, 0.0, 1.0), angle: TAU }];
        let at_circle = Plane { origin: v(50.0, 0.0, 0.0), x: v(-1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
        let near = |got: f64, want: f64, what: &str| assert!((got - want).abs() < 1e-3 * want, "{what}: {got} for {want}");
        for round in [false, true] {
            let region = section(round);
            // the area, and how far its centroid stands toward the bends' centre
            let (area, in_by) = if round { (9.0 * PI, 8.0 / PI) } else { (18.0, 2.0) };
            let body = sweep_smooth(&start, &region, &path, 5e-3, SQUARE).unwrap().expect("a smooth path");
            near(checked(&body, 5, "open"), area * (100.0 + (50.0 - in_by) * FRAC_PI_2), "open");
            let backwards = Region2 { outer: Loop2 { segs: region.outer.segs.iter().rev().map(|s| s.reversed()).collect() }, holes: Vec::new() };
            let again = sweep_smooth(&start, &backwards, &path, 5e-3, SQUARE).unwrap().expect("a smooth path");
            near(checked(&again, 5, "clockwise"), area * (100.0 + (50.0 - in_by) * FRAC_PI_2), "clockwise");
            let ring = sweep_smooth(&at_circle, &region, &circle, 5e-3, SQUARE).unwrap().expect("a smooth ring");
            near(checked(&ring, 6, "ring"), area * (50.0 - in_by) * TAU, "ring");
        }
        // a corner, an arc tighter than the section, and a hole are for the exact sweep
        let aside = PathSeg::Line { a: v(50.0, 0.0, 0.0), b: v(50.0, 50.0, 0.0) };
        assert!(sweep_smooth(&start, &section(false), &[path[0], aside], 5e-3, SQUARE).unwrap().is_none());
        let tight = PathSeg::Arc { a: v(50.0, 0.0, 0.0), center: v(50.0, 5.0, 0.0), axis: v(0.0, 0.0, 1.0), angle: FRAC_PI_2 };
        assert!(sweep_smooth(&start, &section(false), &[path[0], tight], 5e-3, SQUARE).unwrap().is_none());
        let holed = Region2 { holes: vec![section(false).outer], ..section(false) };
        assert!(sweep_smooth(&start, &holed, &path, 5e-3, SQUARE).unwrap().is_none());
    }

    /// Both ends shrinking down a line, one straight and one rounded: the section's area by the square of
    /// its size along each end (a third, and two thirds, of the end's length but for the tip), and three more
    /// walls where the straight one starts. A ring has no ends.
    #[test]
    fn a_smooth_path_s_ends_shrink_to_it() {
        let v = Vec3::new;
        let start = Plane { origin: v(0.0, 0.0, 0.0), x: v(0.0, 1.0, 0.0), y: v(0.0, 0.0, 1.0) };
        let line = [PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(50.0, 0.0, 0.0) }];
        let ends = [PathEnd::Taper(6.0), PathEnd::Round(6.0)];
        for (round, area) in [(false, 18.0), (true, 9.0 * PI)] {
            let shaped = sweep_smooth(&start, &section(round), &line, 1e-3, ends).unwrap().expect("shaped ends");
            let (got, want) = (checked(&shaped, 8, "shaped ends"), area * (50.0 - 12.0 + 6.0 / 3.0 + 6.0 * 2.0 / 3.0));
            assert!((got - want).abs() < 0.01 * want, "shaped ends: {got} for {want}");
        }
        let circle = [PathSeg::Arc { a: v(50.0, 0.0, 0.0), center: Vec3::ZERO, axis: v(0.0, 0.0, 1.0), angle: TAU }];
        let at_circle = Plane { origin: v(50.0, 0.0, 0.0), x: v(-1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
        assert!(sweep_smooth(&at_circle, &section(false), &circle, 5e-3, ends).unwrap().is_none(), "a ring has no ends");
    }

    /// Six quarter turns of radius 40, along x, y, z, -x, -y, -z and back into x: a closed path that leaves
    /// every plane, so the section comes back turned and that turn is taken back along it. A square of 4
    /// about the path has its area along the path's whole length, whichever way it turns.
    #[test]
    fn a_closed_path_out_of_its_plane_meets_itself() {
        let way = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]].map(Vec3::from);
        let radius = 40.0;
        let mut at = Vec3::ZERO;
        let mut path = Vec::new();
        for (from, to) in way.iter().zip(way.iter().cycle().skip(1)) {
            path.push(PathSeg::Arc { a: at, center: at + *to * radius, axis: from.cross(*to), angle: FRAC_PI_2 });
            at = at + (*from + *to) * radius;
        }
        assert!(at.len() < 1e-9, "the path closes");
        let corners = [Vec2::new(-2.0, -2.0), Vec2::new(2.0, -2.0), Vec2::new(2.0, 2.0), Vec2::new(-2.0, 2.0)];
        let segs = corners.iter().zip(corners.iter().cycle().skip(1)).map(|(a, b)| Seg2::Line { a: *a, b: *b }).collect();
        let square = Region2 { outer: Loop2 { segs }, holes: Vec::new() };
        let start = Plane { origin: Vec3::ZERO, x: Vec3::new(0.0, 1.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0) };
        let ring = sweep_smooth(&start, &square, &path, 5e-3, SQUARE).unwrap().expect("a smooth ring in space");
        let (got, want) = (checked(&ring, 8, "a ring in space"), 16.0 * 6.0 * radius * FRAC_PI_2);
        assert!((got - want).abs() < 1e-3 * want, "{got} for {want}");
    }
}
