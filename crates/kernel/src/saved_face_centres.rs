//! Where SolidCraft 0.69.0 had the centre of a flat face, for the joints it saved there (#39653,
//! behaviour decision 270): the centre of the area between the points its mesh had along the face's
//! edges ([`crate::saved_rim`]).

use std::f64::consts::{FRAC_PI_2, TAU};

use scx_curve::Curve;
use scx_num::domain::ParamDomain;
use scx_num::frame::Frame;
use scx_surface::Surface;
use solidcraft_math::PlaneGeom;
use solidcraft_math::det;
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
    // A knot as near an end as rounding puts it is that end.
    let near = (ts[1] - ts[0]) * 1e-9;
    let mut knots = vec![ts[0]];
    knots.extend(curve.knots().iter().filter(|k| **k > ts[0] + near && **k < ts[1] - near));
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

/// Where the quarters of a round face start, and with them the line it was cut open along: the points
/// of its axis' half plane towards `x`.
#[derive(Clone, Copy)]
struct Start {
    origin: Vec3,
    axis: Vec3,
    x: Vec3,
}

impl Start {
    fn of(frame: &Frame) -> Start {
        let v = |d: scx_num::vector3d::Vec3| Vec3::new(d.x, d.y, d.z);
        Start { origin: v3(frame.origin()), axis: v(frame.z().as_vec()), x: v(frame.x().as_vec()) }
    }

    /// Whether the axis of `other` is this one's too, within `near` (mm).
    fn about(&self, other: &Start, near: f64) -> bool {
        let away = other.origin - self.origin;
        (away - self.axis * away.dot(self.axis)).len() <= near && (self.axis.dot(other.axis).abs() - 1.0).abs() <= 1e-9
    }
}

/// A circle or an ellipse as `centre + a cos t + b sin t`.
struct Oval {
    centre: Vec3,
    a: Vec3,
    b: Vec3,
}

impl Oval {
    /// The one `curve` is, and where a circle starts.
    fn of(curve: &Curve) -> Option<(Oval, Option<Start>)> {
        let (frame, start) = match curve {
            Curve::Circle(c) => (c.frame(), Some(Start::of(c.frame()))),
            Curve::Ellipse(e) => (e.frame(), None),
            _ => return None,
        };
        let centre = v3(frame.origin());
        let at = |t: f64| v3(curve.point(t)) - centre;
        Some((Oval { centre, a: at(0.0), b: at(FRAC_PI_2) }, start))
    }

    fn at(&self, t: f64) -> Vec3 {
        let (sin, cos) = det::sin_cos(t);
        self.centre + self.a * cos + self.b * sin
    }

    /// The angles at which it crosses the line a round face was cut open along.
    fn crossings(&self, start: &Start) -> Vec<f64> {
        let across = start.axis.cross(start.x);
        let (off, a, b) = ((self.centre - start.origin).dot(across), self.a.dot(across), self.b.dot(across));
        let reach = (a * a + b * b).sqrt();
        if !(off.abs() < reach) {
            return Vec::new();
        }
        let (middle, half) = (det::atan2(b, a), det::atan2(((reach - off) * (reach + off)).sqrt(), -off));
        [middle - half, middle + half].into_iter().filter(|&t| (self.at(t) - start.origin).dot(start.x) > 0.0).collect()
    }
}

/// One edge as the old mesh had it: its pieces between the places it was cut at.
struct Rim {
    /// What the angle of an oval's quarters is ahead of its own angle.
    ahead: f64,
    /// The pieces, in the curve's own parameter.
    pieces: Vec<[f64; 2]>,
    /// Whether the one piece ends where it starts.
    closed: bool,
}

/// The pieces of `span` between `cuts` (angles; any turn of them counts), and whether there is one
/// that ends where it starts: a `closed` span starts at a cut, wherever it was held to start.
fn cut_turn([t0, t1]: [f64; 2], closed: bool, cuts: &[f64]) -> (Vec<[f64; 2]>, bool) {
    // Closer than this to an end or to another cut (radians), a cut makes no piece.
    const SAME: f64 = 1e-9;
    let mut inside: Vec<f64> =
        cuts.iter().map(|c| c - ((c - t0) / TAU).floor() * TAU).filter(|c| closed || (c - t0 > SAME && t1 - c > SAME)).collect();
    inside.sort_by(f64::total_cmp);
    inside.dedup_by(|a, b| *a - *b <= SAME);
    if closed {
        // The first and the last may be one cut, a turn apart.
        if let (Some(&first), Some(&last)) = (inside.first(), inside.last())
            && inside.len() > 1
            && first + TAU - last <= SAME
        {
            inside.pop();
        }
        let Some(&first) = inside.first() else { return (vec![[t0, t1]], true) };
        inside.push(first + TAU);
    } else {
        inside.insert(0, t0);
        inside.push(t1);
    }
    let pieces: Vec<[f64; 2]> = inside.windows(2).filter_map(|w| Some([*w.first()?, *w.get(1)?])).collect();
    let whole = closed && pieces.len() == 1;
    (pieces, whole)
}

struct Rims<'a> {
    body: &'a Body,
    query: Query<'a>,
    /// Where each round face starts.
    starts: Vec<Option<Start>>,
    /// The body's length across, as the old mesh measured it.
    extent: f64,
    tolerance: f64,
    /// The longest chord beside each face, as it is asked for.
    longest: Vec<Option<f64>>,
}

impl<'a> Rims<'a> {
    fn new(body: &'a Body, tolerance: f64) -> Rims<'a> {
        let faces = body.face_count();
        let mut rims = Rims { body, query: Query::of(body), starts: Vec::new(), extent: 0.0, tolerance, longest: vec![None; faces] };
        rims.starts = (0..faces).map(|f| rims.start(f)).collect();
        rims.extent = rims.across();
        rims
    }

    /// Where face `f` starts, if it is round. A round or a chamfer along a cylinder's rim, a torus or
    /// a cone here, started where the cylinder does.
    fn start(&self, f: usize) -> Option<Start> {
        let surface = self.body.face_exact(f)?;
        let own = Start::of(&round_frame(&surface)?);
        if !matches!(surface, Surface::Torus(_) | Surface::Cone(_)) {
            return Some(own);
        }
        let loops = self.body.topology().face_edge_loops(f)?;
        let beside = loops.iter().flatten().flat_map(|&(e, _)| self.query.edge_faces(e as usize));
        let cylinder = beside.filter_map(|g| match self.body.face_exact(g)? {
            Surface::Cylinder(c) => Some(Start::of(c.frame())),
            _ => None,
        });
        Some(cylinder.into_iter().find(|c| own.about(c, self.body.tolerance())).unwrap_or(own))
    }

    /// Edge `e`, on `curve` over `span`, as the old mesh had it: a circle or an ellipse was cut where
    /// its quarters start and where it crosses the line a round face beside it was cut open along.
    fn rim(&self, e: usize, curve: &Curve, span: [f64; 2]) -> Rim {
        let closed = self.body.topology().edge_vertices(e).is_some_and(|[a, b]| a == b);
        let Some((oval, own)) = Oval::of(curve) else { return Rim { ahead: 0.0, pieces: vec![span], closed } };
        let starts: Vec<Start> = self.query.edge_faces(e).iter().filter_map(|&f| *self.starts.get(f)?).collect();
        // The quarters of a circle about the axis of a round face beside it start with the face's.
        let about = own.and_then(|own| starts.iter().find(|s| own.about(s, self.body.tolerance())));
        let first = about.map_or(0.0, |s| det::atan2(s.x.dot(oval.b), s.x.dot(oval.a)));
        let mut cuts = vec![first];
        cuts.extend(starts.iter().flat_map(|s| oval.crossings(s)));
        let (pieces, closed) = cut_turn(span, closed, &cuts);
        Rim { ahead: -first, pieces, closed }
    }

    /// The body's length across: twice the farthest a vertex or a quarter point of an edge lies from
    /// the middle of them all, the lines its round faces were cut open along among the edges. The two
    /// ends of such a line are looked for on circles and ellipses.
    fn across(&self) -> f64 {
        let topology = self.body.topology();
        let near = self.body.tolerance();
        let mut kept: Vec<bool> = vec![true; topology.vertex_count()];
        let mut points: Vec<Vec3> = Vec::new();
        let mut opened: Vec<Vec<Vec3>> = vec![Vec::new(); self.starts.len()];
        for e in 0..topology.edge_count() {
            let Some((curve, span)) = self.body.edge_exact(e) else { continue };
            let rim = self.rim(e, &curve, span);
            let oval = matches!(curve, Curve::Circle(_) | Curve::Ellipse(_));
            let ends = topology.edge_vertices(e).unwrap_or_default();
            let held = |p: Vec3| ends.iter().filter_map(|&v| self.body.vertex_point(v as usize)).any(|q| q.dist(p) <= near);
            let cuts: Vec<Vec3> = rim.pieces.iter().flatten().map(|&t| v3(curve.point(t))).collect();
            // An edge that is held to start elsewhere had no vertex there.
            if let ([a, b], Some(slot)) = (ends, kept.get_mut(ends[0] as usize))
                && a == b
                && self.body.vertex_point(a as usize).is_some_and(|v| cuts.iter().all(|c| c.dist(v) > near))
            {
                *slot = false;
            }
            for &[a, b] in &rim.pieces {
                let start = v3(curve.point(a));
                if !held(start) {
                    points.push(start);
                }
                points.extend((1..4).map(|i| {
                    let part = |a: f64, b: f64| a + (b - a) * f64::from(i) / 4.0;
                    let t =
                        if oval { quarter_angle(part(quarter_param(a + rim.ahead), quarter_param(b + rim.ahead))) - rim.ahead } else { part(a, b) };
                    v3(curve.point(t))
                }));
            }
            for f in self.query.edge_faces(e) {
                let Some(start) = self.starts.get(f).copied().flatten() else { continue };
                let on = |p: &Vec3| {
                    let away = *p - start.origin;
                    away.dot(start.axis.cross(start.x)).abs() <= near && away.dot(start.x) > 0.0
                };
                if let Some(line) = opened.get_mut(f).filter(|_| oval) {
                    for p in cuts.iter().filter(|p| on(p)) {
                        if line.iter().all(|q: &Vec3| q.dist(*p) > near) {
                            line.push(*p);
                        }
                    }
                }
            }
        }
        for (f, line) in opened.iter().enumerate() {
            points.extend(self.along_opening(f, line));
        }
        points.extend(kept.iter().enumerate().filter(|(_, k)| **k).filter_map(|(v, _)| self.body.vertex_point(v)));
        points.retain(|p| p.is_finite());
        let middle = points.iter().fold(Vec3::ZERO, |sum, p| sum + *p) * (1.0 / points.len().max(1) as f64);
        2.0 * points.iter().map(|p| p.dist(middle)).fold(0.0, f64::max)
    }

    /// The quarter points of the line face `f` was cut open along, between its two `ends`.
    fn along_opening(&self, f: usize, ends: &[Vec3]) -> Vec<Vec3> {
        let (&[a, b], Some(Some(start)), Some(surface)) = (ends, self.starts.get(f), self.body.face_exact(f)) else { return Vec::new() };
        let part = |a: f64, b: f64, i: u32| a + (b - a) * f64::from(i) / 4.0;
        let round = match &surface {
            Surface::Cylinder(_) | Surface::Cone(_) => return (1..4).map(|i| a + (b - a) * part(0.0, 1.0, i)).collect(),
            Surface::Sphere(_) => 0.0,
            Surface::Torus(t) => t.major().mm(),
            _ => return Vec::new(),
        };
        // An arc about a point of the plane through the axis: the shorter way round.
        let centre = start.origin + start.x * round;
        let angle = |p: Vec3| det::atan2((p - centre).dot(start.axis), (p - centre).dot(start.x));
        let (from, mut to) = (angle(a), angle(b));
        to -= ((to - from) / TAU).round() * TAU;
        let radius = a.dist(centre);
        (1..4)
            .map(|i| {
                let (sin, cos) = det::sin_cos(quarter_angle(part(quarter_param(from), quarter_param(to), i)));
                centre + start.x * (radius * cos) + start.axis * (radius * sin)
            })
            .collect()
    }

    /// The most the normal of face `f` turns (1/mm), read at places all over its box: a spline's or a
    /// swept face's whole surface, however little of it the face covers.
    fn curvature(&self, f: usize) -> Option<f64> {
        let surface = self.body.face_exact(f)?;
        let mut sides = self.query.face_domain(f)?;
        if matches!(surface, Surface::Nurbs(_) | Surface::Procedural(_)) {
            let whole = surface.domain();
            for (side, whole) in sides.iter_mut().zip([whole.u, whole.v]) {
                *side = match whole {
                    ParamDomain::Bounded(e) => [e.min(), e.max()],
                    ParamDomain::Periodic { period, base, .. } => [base, base + period],
                    _ => *side,
                };
            }
        }
        let [u, v] = sides;
        let step = [(u[1] - u[0]) * 1e-3, (v[1] - v[0]) * 1e-3];
        let place = |[a, b]: [f64; 2], i: u32| a + (b - a) * (f64::from(i) + 0.5) / f64::from(SAMPLES);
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
        let rim = self.rim(e, &curve, [t0, t1]);
        let none = |_: [f64; 2], _: [Vec3; 2]| false;
        let smooth = RimRules { tolerance, longest, closed: rim.closed, strays: &none };
        let mut points = Vec::new();
        for &[a, b] in &rim.pieces {
            points.extend(match &curve {
                Curve::Circle(_) | Curve::Ellipse(_) => {
                    let at = |s: f64| Some(v3(curve.point(quarter_angle(s) - rim.ahead)));
                    rim_points(&at, [quarter_param(a + rim.ahead), quarter_param(b + rim.ahead)], &smooth)
                }
                Curve::Nurbs(spline) => {
                    let at = |t: f64| {
                        let [x, y, z] = spline.point(t, scx_nurbs::Approach::Above).ok()?;
                        Some(Vec3::new(x, y, z))
                    };
                    let strays = |ts: [f64; 2], chord: [Vec3; 2]| strays(spline, ts, chord, BETWEEN * tolerance);
                    rim_points(&at, [a, b], &RimRules { strays: &strays, ..smooth })
                }
                _ => None,
            }?);
        }
        Some(points)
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

/// Where 0.69.0 had the centre of each face of `body`, its mesh made at a chord tolerance of
/// `tolerance` (mm). `None` for a face that is not flat, and for one with an edge whose points on
/// that mesh can't be told.
pub(crate) fn saved_face_centres(body: &Body, tolerance: f64) -> crate::Result<Vec<Option<Vec3>>> {
    let faces = body.face_count();
    let mut rims = Rims::new(body, tolerance);
    let mut centres = Vec::with_capacity(faces);
    for f in 0..faces {
        if crate::stop::current().is_some_and(|s| s.is_stopped()) {
            return Err(crate::KernelError::Stopped("a saved joint's face centre cancelled".into()));
        }
        centres.push(rims.centre(f));
    }
    Ok(centres)
}
