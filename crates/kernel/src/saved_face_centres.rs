//! Where SolidCraft 0.69.0 had the centre of a flat face, for the joints it saved there (#39653,
//! behaviour decision 270): the centre of the area between the points its mesh had along the face's
//! edges ([`crate::saved_rim`]).

use scx_curve::Curve;
use scx_num::frame::Frame;
use scx_surface::Surface;
use solidcraft_math::PlaneGeom;
use solidcraft_math::vec_geom::Vec3Geom;
use solidcraft_values::Vec3;

use crate::Body;
use crate::query::Query;
use crate::saved_rim::{RimRules, longest_chord, loops_centre, quarter_angle, quarter_param, rim_points};
use crate::topology::TopoLoop;

/// How far past the tolerance, as a factor, a spline may lie from a chord between its quarter points.
const BETWEEN: f64 = 1.05;
/// The most halvings of a spline's piece whose control points don't settle whether it strays.
const MAX_HALVINGS: u32 = 30;
/// The curvature of a face is read at this many places each way.
const SAMPLES: u32 = 9;

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// Whether `curve` over `ts` strays from the chord between its two points by more than `limit`.
fn strays(curve: &scx_nurbs::NurbsCurve<3>, ts: [f64; 2], chord: [Vec3; 2], limit: f64) -> bool {
    // The knots the stretch runs over, its two ends included: its pieces are between them.
    let mut knots = vec![ts[0]];
    knots.extend(curve.knots().iter().filter(|k| **k > ts[0] && **k < ts[1]));
    knots.push(ts[1]);
    knots.dedup();
    if knots.len() == 2 && curve.degree() <= 3 {
        // Its quarter points settle one piece of degree 3 or less.
        return false;
    }
    let off = |p: &[f64; 3]| Vec3::new(p[0], p[1], p[2]).dist_to_segment(chord[0], chord[1]) > limit;
    let mut open: Vec<([f64; 2], u32)> = knots.windows(2).filter_map(|k| Some(([*k.first()?, *k.get(1)?], 0))).collect();
    while let Some(([a, b], halvings)) = open.pop() {
        let Some(piece) = curve.piece_from(a, b) else { return false };
        // A piece lies within the hull of its control points, and runs through the first and last.
        if !piece.points().iter().any(off) {
            continue;
        }
        if piece.points().first().is_some_and(off) || piece.points().last().is_some_and(off) {
            return true;
        }
        if halvings < MAX_HALVINGS {
            let middle = 0.5 * (a + b);
            open.extend([([a, middle], halvings + 1), ([middle, b], halvings + 1)]);
        }
    }
    false
}

/// The frame of a face that goes round an axis.
fn round_frame(surface: &Surface) -> Option<Frame> {
    Some(*match surface {
        Surface::Cylinder(c) => c.frame(),
        Surface::Cone(c) => c.frame(),
        Surface::Sphere(c) => c.frame(),
        Surface::Torus(c) => c.frame(),
        _ => return None,
    })
}

struct Rims<'a> {
    body: &'a Body,
    query: Query<'a>,
    /// The body's length across, as the old mesh measured it.
    extent: f64,
    tolerance: f64,
    /// The longest chord beside each face, as it is asked for.
    longest: Vec<Option<f64>>,
}

impl Rims<'_> {
    /// The angle from the start of a circle's quarters to its own start: the quarters start where
    /// those of a round face beside it about the same axis do.
    fn quarters_from(&self, circle: &scx_curve::Circle, faces: &[usize]) -> f64 {
        let (own, sense) = (circle.frame(), circle.sense().sign());
        let about = faces.iter().filter_map(|&f| round_frame(&self.body.face_exact(f)?)).find(|f| {
            let away = own.origin() - f.origin();
            let axis = f.z().as_vec();
            (away - axis * away.dot(axis)).length() <= self.body.tolerance() && (own.z().dot(f.z().as_vec()).abs() - 1.0).abs() <= 1e-9
        });
        let Some(face) = about else { return 0.0 };
        let (x, y) = (face.x().dot(own.x().as_vec()), face.x().dot(own.y().as_vec()) * sense);
        -solidcraft_math::det::atan2(y, x)
    }

    /// The most the normal of face `f` turns (1/mm), read at places all over its box.
    fn curvature(&self, f: usize) -> Option<f64> {
        let [u, v] = self.query.face_domain(f)?;
        let step = [(u[1] - u[0]) * 1e-3, (v[1] - v[0]) * 1e-3];
        let place = |[a, b]: [f64; 2], i: u32| a + (b - a) * (f64::from(i) + 0.5) / f64::from(SAMPLES);
        let surface = self.body.face_exact(f)?;
        let read = |[u, v]: [f64; 2]| {
            let uv = scx_num::vector2d::Point2::new(u, v);
            let n = surface.normal(uv, [scx_nurbs::Approach::Above; 2])?.as_vec();
            let p = v3(surface.point(uv));
            p.is_finite().then_some((p, Vec3::new(n.x, n.y, n.z)))
        };
        let mut most: f64 = 0.0;
        for i in 0..SAMPLES {
            for j in 0..SAMPLES {
                let at = [place(u, i), place(v, j)];
                let Some((p, n)) = read(at) else { continue };
                for next in [[at[0] + step[0], at[1]], [at[0], at[1] + step[1]]] {
                    let Some((q, m)) = read(next) else { continue };
                    let way = p.dist(q);
                    if way > 0.0 {
                        most = most.max((m - n).len() / way);
                    }
                }
            }
        }
        Some(most)
    }

    fn longest_beside(&mut self, f: usize) -> Option<f64> {
        if let Some(Some(known)) = self.longest.get(f) {
            return Some(*known);
        }
        let longest = match self.body.face_exact(f)? {
            Surface::Plane(_) => f64::INFINITY,
            _ => longest_chord(self.curvature(f)?, self.extent, self.tolerance),
        };
        if let Some(slot) = self.longest.get_mut(f) {
            *slot = Some(longest);
        }
        Some(longest)
    }

    /// The old mesh's points along edge `e`, from its start to its end. `None` for a curve it held
    /// in a form that isn't known here.
    fn points(&mut self, e: usize) -> Option<Vec<Vec3>> {
        let (curve, [t0, t1]) = self.body.edge_exact(e)?;
        if let Curve::Line(line) = &curve {
            // More points on a straight edge would not move the centre.
            return Some(vec![v3(line.point(t0)), v3(line.point(t1))]);
        }
        let faces = self.query.edge_faces(e);
        let mut longest = f64::INFINITY;
        for &f in &faces {
            longest = longest.min(self.longest_beside(f)?);
        }
        let tolerance = self.tolerance;
        let closed = self.body.topology().edge_vertices(e).is_some_and(|[a, b]| a == b);
        let none = |_: [f64; 2], _: [Vec3; 2]| false;
        let smooth = RimRules { tolerance, longest, closed, strays: &none };
        match &curve {
            Curve::Circle(circle) => {
                let from = self.quarters_from(circle, &faces);
                let at = |s: f64| Some(v3(circle.point(quarter_angle(s) - from)));
                rim_points(&at, [quarter_param(t0 + from), quarter_param(t1 + from)], &smooth)
            }
            Curve::Ellipse(ellipse) => {
                let at = |s: f64| Some(v3(ellipse.point(quarter_angle(s))));
                rim_points(&at, [quarter_param(t0), quarter_param(t1)], &smooth)
            }
            Curve::Nurbs(spline) => {
                let at = |t: f64| {
                    let [x, y, z] = spline.point(t, scx_nurbs::Approach::Above).ok()?;
                    Some(Vec3::new(x, y, z))
                };
                let strays = |ts: [f64; 2], chord: [Vec3; 2]| strays(spline, ts, chord, BETWEEN * tolerance);
                rim_points(&at, [t0, t1], &RimRules { strays: &strays, ..smooth })
            }
            _ => None,
        }
    }

    fn centre(&mut self, f: usize) -> Option<Vec3> {
        let normal = self.body.planar_face(f)?.normal();
        let mut loops = Vec::new();
        for l in self.body.topology().face_loops(f)? {
            let TopoLoop::Edges(edges) = l else { continue };
            let mut ring = Vec::new();
            for (e, forward) in edges {
                let mut points = self.points(e as usize)?;
                if !forward {
                    points.reverse();
                }
                ring.extend(points);
            }
            loops.push(ring);
        }
        loops_centre(&loops, normal)
    }
}

/// The body's length across: twice the farthest a vertex or a quarter point of an edge lies from the
/// middle of them all.
fn extent(body: &Body) -> f64 {
    let topology = body.topology();
    let mut points: Vec<Vec3> = (0..topology.vertex_count()).filter_map(|v| body.vertex_point(v)).collect();
    for e in 0..topology.edge_count() {
        let Some((curve, [t0, t1])) = body.edge_exact(e) else { continue };
        points.extend((1..4).map(|i| v3(curve.point(t0 + (t1 - t0) * f64::from(i) / 4.0))));
    }
    points.retain(|p| p.is_finite());
    let middle = points.iter().fold(Vec3::ZERO, |sum, p| sum + *p) * (1.0 / points.len().max(1) as f64);
    2.0 * points.iter().map(|p| p.dist(middle)).fold(0.0, f64::max)
}

/// Where 0.69.0 had the centre of each face of `body`, its mesh made at a chord tolerance of
/// `tolerance` (mm). `None` for a face that is not flat, and for one with an edge whose points on
/// that mesh can't be told.
pub(crate) fn saved_face_centres(body: &Body, tolerance: f64) -> crate::Result<Vec<Option<Vec3>>> {
    let faces = body.face_count();
    let mut rims = Rims { body, query: Query::of(body), extent: extent(body), tolerance, longest: vec![None; faces] };
    let mut centres = Vec::with_capacity(faces);
    for f in 0..faces {
        if crate::stop::current().is_some_and(|s| s.is_stopped()) {
            return Err(crate::KernelError::Stopped("a saved joint's face centre cancelled".into()));
        }
        centres.push(rims.centre(f));
    }
    Ok(centres)
}
