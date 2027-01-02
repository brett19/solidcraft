//! What a feature's own input has already, and which of the check's findings only say that again
//! (behaviour decision 311).
//!
//! scx's check finds an edge whose curve turns a corner at a knot (`ShapeTest::Kink`) or bends more
//! tightly than its tolerance (`ShapeTest::Radius`), a face with a corner's line across it
//! (`Flaw::Crease`) and a face with no normal at a corner (`Flaw::FlatCorner`), and doesn't know
//! whether what the user drew had that. Where it had, the body is what was asked and there is nothing to
//! warn of. Where the input has none of it, or nothing tells, the kernel made it and the finding
//! stands. Two whole sheets that lie on each other in one body (`VerticesWithinCoincidence` between two
//! shells of a body without material) are what was asked too. An edge or corner wider than the check
//! allows a result (`WideEdge`, `WideVertex`) is the input's where an input brought one as wide: an
//! operation widens it to twice that at most, where it meets the other body's. Every other finding
//! always stands.

use scx_brep::{Brep, EdgeShape, FaceSide, ShellId, VertexId};
use scx_check::Finding;
use scx_curve::{Curve, EndSupport, ShapeCheck, ShapeTest, unsmooth_corners};
use scx_num::line::line_point_distance;
use scx_num::vector2d::Point2;
use scx_surface::{Flaw, Surface, flat_corners, partials_flat};
use solidcraft_math::vec_geom::Vec3Geom;
use solidcraft_values::Vec3;

use crate::loft_shape::{xp, xv};
use crate::scx::ScxBody;

/// How near (mm) a corner of the body lies to the input's for the two to be one. A face is fitted to
/// its input within a tenth of this.
const SAME: f64 = 1e-4;

/// How near (mm) two curves' ends are to meet.
const MEET: f64 = 1e-6;

/// How many times as wide as the input's widest an edge or corner of a result may be and still be the
/// input's: where two edges meet, the distances add (main's rule too, #38224).
const WIDER: f64 = 2.0;

/// The turn (degrees) from which scx calls a joint a kink.
const TURN: f64 = 1.0;

/// The corners of what a feature was built from.
#[derive(Clone, Debug, Default)]
pub struct InputCorners {
    /// The points at which an input curve turns a corner, or two of them meet at one.
    pub at: Vec<Vec3>,
    /// The points at which an input curve bends more tightly than the check's tolerance.
    pub tight: Vec<Vec3>,
    /// The ends of the input curves, each with the way the curve leaves it (a unit vector).
    pub ends: Vec<(Vec3, Vec3)>,
    /// The corners of the input bodies' faces at which a face has no normal.
    pub flat: Vec<Vec3>,
    /// The widest accuracy (mm) an edge or a corner of the input bodies is held to: an imported part's
    /// whose edges lie off its faces is wide.
    pub wide: f64,
    /// The direction the feature carries its curves along, as an extrusion does.
    pub along: Option<Vec3>,
}

impl InputCorners {
    /// Those of `curves`, each with the interval it runs over.
    #[must_use]
    pub fn of_curves(curves: &[(Curve, [f64; 2])]) -> Self {
        Self {
            at: curve_corners(curves),
            tight: curves.iter().flat_map(|(c, over)| tight_bends(c, *over)).collect(),
            ends: curves.iter().flat_map(|(c, over)| ends_of(c, *over)).filter(|&(_, d)| d.len() > 0.0).map(|(p, d)| (p, d / d.len())).collect(),
            ..Self::default()
        }
    }

    /// Those of `bodies`, what the feature was built from: the corners inside their edges, the flat
    /// corners of their faces, and how widely their edges and corners are held.
    #[must_use]
    pub fn of_bodies<'a>(bodies: impl IntoIterator<Item = &'a crate::Body>) -> Self {
        let mut all = Self::default();
        for body in bodies {
            all.at.extend(edge_corners(body));
            all.flat.extend(body_flat_corners(body));
            all.wide = all.wide.max(widest(body));
        }
        all
    }

    /// Both.
    #[must_use]
    pub fn and(mut self, other: Self) -> Self {
        self.at.extend(other.at);
        self.tight.extend(other.tight);
        self.ends.extend(other.ends);
        self.flat.extend(other.flat);
        self.wide = self.wide.max(other.wide);
        self.along = self.along.or(other.along);
        self
    }
}

/// The two ends of `curve` over an interval, each with the way the curve leaves it (not of unit length).
fn ends_of(curve: &Curve, [from, to]: [f64; 2]) -> [(Vec3, Vec3); 2] {
    let step = (to - from) * 1e-6;
    [(from, step), (to, -step)].map(|(t, step)| {
        let p = xyz(curve.point(t));
        (p, xyz(curve.point(t + step)) - p)
    })
}

/// The points at which `curve` bends more tightly than scx's check takes, within the interval. None
/// where that can't be told.
fn tight_bends(curve: &Curve, [from, to]: [f64; 2]) -> Vec<Vec3> {
    let Curve::Nurbs(n) = curve else { return Vec::new() };
    let found = crate::scx::with_cx(|cx| {
        let check = ShapeCheck { curve: std::sync::Arc::clone(n), ends: [EndSupport::Free; 2], res: cx.doc.resolution() };
        check.failures(&mut cx.budget(), cx.stop)
    });
    let (low, high) = (from.min(to), from.max(to));
    let bends = found.unwrap_or_default().into_iter().filter(|(test, t)| *test == ShapeTest::Radius && low <= *t && *t <= high);
    bends.map(|(_, t)| xyz(curve.point(t))).collect()
}

fn scx_of(body: &crate::Body) -> Option<&ScxBody> {
    body.held_body()?.as_any().downcast_ref()
}

/// The corners of `body`'s faces at which the face has no normal; none for a mesh body.
fn body_flat_corners(body: &crate::Body) -> Vec<Vec3> {
    scx_of(body).map_or_else(Vec::new, |b| b.body.faces().flat_map(|f| flat_corners(f.surface())).map(xyz).collect())
}

/// The widest accuracy (mm) an edge or a corner of `body` is held to; 0 for a mesh body.
pub(crate) fn widest(body: &crate::Body) -> f64 {
    scx_of(body).map_or(0.0, |b| {
        let (edges, vertices) = (b.body.edges().filter_map(|e| e.accuracy()), b.body.vertices().filter_map(|v| v.accuracy()));
        edges.chain(vertices).map(|r| r.acc.length().mm()).fold(0.0, f64::max)
    })
}

/// The points at which `curves`, each with the interval it runs over, turn a corner: inside one of
/// them, or where the ends of two meet.
fn curve_corners(curves: &[(Curve, [f64; 2])]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = curves.iter().flat_map(|(c, over)| inner(c, *over)).collect();
    let ends: Vec<(usize, Vec3, Vec3)> = curves
        .iter()
        .enumerate()
        // Each end with the way the curve leaves it.
        .flat_map(|(i, (c, over))| ends_of(c, *over).map(|(p, d)| (i, p, d)))
        .collect();
    for (k, (i, p, a)) in ends.iter().enumerate() {
        for (j, q, b) in &ends[k + 1..] {
            // Two curves that go on smoothly leave their joint opposite ways.
            if i != j && p.dist(*q) < MEET && turn(*a, *b * -1.0).is_some_and(|d| d > TURN) {
                out.push(*p);
            }
        }
    }
    out
}

/// The points at which the curve of an edge of `body` turns a corner inside the edge; none for a mesh
/// body.
fn edge_corners(body: &crate::Body) -> Vec<Vec3> {
    let Some(b) = scx_of(body) else { return Vec::new() };
    b.body
        .edges()
        .flat_map(|e| match e.shape() {
            EdgeShape::Curve { curve, interval } => inner(curve, [interval.min(), interval.max()]),
            _ => Vec::new(),
        })
        .collect()
}

fn inner(curve: &Curve, [from, to]: [f64; 2]) -> Vec<Vec3> {
    let (low, high) = (from.min(to), from.max(to));
    unsmooth_corners(curve).into_iter().filter(|t| low < *t && *t < high).map(|t| xyz(curve.point(t))).collect()
}

/// The angle (degrees) between two directions; `None` where one has no length.
fn turn(a: Vec3, b: Vec3) -> Option<f64> {
    xv(a).angle_between(xv(b)).ok().map(f64::to_degrees)
}

fn xyz(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// Whether finding `f` of `b` only says what `input` has too, or what was asked (module docs).
pub(crate) fn is_the_inputs(b: &ScxBody, f: &Finding, input: &InputCorners) -> bool {
    match f {
        Finding::CurveShape { edge, test: test @ (ShapeTest::Kink | ShapeTest::Radius), at, .. } => match b.body.edge(*edge).map(|e| e.shape()) {
            Some(EdgeShape::Curve { curve, .. }) => {
                let p = xyz(curve.point(*at));
                let drawn = if *test == ShapeTest::Kink { &input.at } else { &input.tight };
                drawn.iter().any(|q| apart(p, *q, input.along) < SAME)
            }
            _ => false,
        },
        Finding::SurfaceFlaw { face, flaw: Flaw::Crease { axis, knot }, .. } => match b.body.face(*face).map(|x| x.surface().clone()) {
            Some(Surface::Nurbs(s)) => {
                let over = s.knot_vector(axis.opposite()).domain();
                let surface = Surface::Nurbs(s);
                let line = |t: f64| {
                    let uv = match axis {
                        scx_nurbs_surface::ParamAxis::U => Point2::new(*knot, t),
                        scx_nurbs_surface::ParamAxis::V => Point2::new(t, *knot),
                    };
                    xyz(surface.point(uv))
                };
                input.at.iter().any(|q| follows(&line, [over.min(), over.max()], *q, input.along))
            }
            _ => false,
        },
        Finding::SurfaceFlaw { face, flaw: Flaw::FlatCorner { u_max, v_max }, .. } => match b.body.face(*face).map(|x| x.surface().clone()) {
            Some(Surface::Nurbs(s)) => {
                let end = |axis, high: bool| {
                    let over = s.knot_vector(axis).domain();
                    if high { over.max() } else { over.min() }
                };
                let uv = Point2::new(end(scx_nurbs_surface::ParamAxis::U, *u_max), end(scx_nurbs_surface::ParamAxis::V, *v_max));
                drawn_flat(xyz(Surface::Nurbs(s).point(uv)), input)
            }
            _ => false,
        },
        // Whether it runs into something within that width is another finding (`TubeNotClear`).
        Finding::WideEdge { accuracy, .. } | Finding::WideVertex { accuracy, .. } => accuracy.mm() <= WIDER * input.wide,
        Finding::VerticesWithinCoincidence { a, b: other, .. } => two_sheets(&b.body, *a, *other),
        _ => false,
    }
}

/// Whether the input has no normal at `p` either: a body's face there has none, or the curve that ends
/// there leaves along the straight line to another curve's end, so that a wall between the two curves
/// has both its sides in one direction (the oloid's loft between two arcs).
fn drawn_flat(p: Vec3, input: &InputCorners) -> bool {
    let along = |d: Vec3| scx_num::vector3d::Vec3::new(d.x, d.y, d.z);
    input.flat.iter().any(|q| p.dist(*q) < SAME)
        || input.ends.iter().filter(|(q, _)| p.dist(*q) < SAME).any(|(q, leaves)| {
            input.ends.iter().any(|(far, _)| q.dist(*far) > SAME && partials_flat(along(*leaves), along((*far - *q) / q.dist(*far))))
        })
}

/// Whether vertices `a` and `b` are on different shells of a body without material: two whole sheets
/// that lie on each other, which one body may hold.
fn two_sheets(body: &Brep, a: VertexId, b: VertexId) -> bool {
    let shells = |v: VertexId| -> Vec<ShellId> {
        let edges = body.vertex(v).into_iter().flat_map(|x| x.edges());
        let faces = edges.flat_map(|e| e.fins().map(|f| f.face).collect::<Vec<_>>()).filter_map(|f| body.face(f));
        faces.flat_map(|f| [f.shell(FaceSide::Front).id(), f.shell(FaceSide::Back).id()]).collect()
    };
    let (on_a, on_b) = (shells(a), shells(b));
    !body.regions().any(|r| r.is_solid()) && !on_a.is_empty() && !on_b.is_empty() && !on_a.iter().any(|s| on_b.contains(s))
}

/// How far `p` lies from `q`, or from the line through `q` along `along`.
fn apart(p: Vec3, q: Vec3, along: Option<Vec3>) -> f64 {
    match along {
        Some(along) => line_point_distance(xp(q), xv(along), xp(p)).map_or(f64::INFINITY, |(off, _)| off),
        None => p.dist(q),
    }
}

/// Whether the line `at` over `[low, high]` is the corner `q` carried on: through `q`, and where the
/// feature carries its curves along a direction, along it all the way.
fn follows(at: &impl Fn(f64) -> Vec3, [low, high]: [f64; 2], q: Vec3, along: Option<Vec3>) -> bool {
    const STEPS: u32 = 64;
    let step = (high - low) / f64::from(STEPS);
    let off: Vec<(f64, f64)> = (0..=STEPS).map(|k| low + step * f64::from(k)).map(|t| (t, apart(at(t), q, along))).collect();
    if along.is_some() {
        return off.iter().all(|(_, d)| *d < SAME);
    }
    let Some((near, _)) = off.iter().copied().min_by(|a, b| a.1.total_cmp(&b.1)) else { return false };
    let (mut a, mut b) = ((near - step).max(low), (near + step).min(high));
    for _ in 0..60 {
        let (x, y) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
        if apart(at(x), q, None) < apart(at(y), q, None) { b = y } else { a = x }
    }
    [near, (a + b) / 2.0].into_iter().any(|t| apart(at(t), q, None) < SAME)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scx_curve::Curve;

    fn line(a: [f64; 3], b: [f64; 3]) -> (Curve, [f64; 2]) {
        let p = |q: [f64; 3]| Vec3::new(q[0], q[1], q[2]);
        crate::datum::record_curves(&[crate::PathSeg::Line { a: p(a), b: p(b) }]).unwrap().remove(0)
    }

    /// Two lines that meet at a right angle have one corner, whichever way each is drawn; two that go
    /// straight on, or that don't meet, have none.
    #[test]
    fn two_curves_have_a_corner_where_they_meet_at_an_angle() {
        let (o, x, y, far) = ([0.0; 3], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [20.0, 0.0, 0.0]);
        for curves in [[line(o, x), line(x, y)], [line(x, o), line(x, y)], [line(x, o), line(y, x)]] {
            let found = curve_corners(&curves);
            assert!(matches!(&*found, [p] if p.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9), "{found:?}");
        }
        for curves in [[line(o, x), line(x, far)], [line(far, x), line(o, x)], [line(o, x), line(y, far)]] {
            assert!(curve_corners(&curves).is_empty(), "{curves:?}");
        }
    }

    /// A line across a face is the input's corner where it runs through it, or, along an
    /// extrusion, where the whole line stands over it.
    #[test]
    fn a_crease_is_the_inputs_where_it_runs_through_its_corner() {
        let up = |t: f64| Vec3::new(3.0, 4.0, t);
        let bent = |t: f64| Vec3::new(t, 4.0, (t - 3.0) * (t - 3.0));
        let (on, off, below) = (Vec3::new(3.0, 4.0, 0.3), Vec3::new(3.0, 4.01, 0.3), Vec3::new(3.0, 4.0, -7.0));
        assert!(follows(&up, [0.0, 2.0], on, None) && !follows(&up, [0.0, 2.0], off, None) && !follows(&up, [0.0, 2.0], below, None));
        assert!(follows(&up, [0.0, 2.0], below, Some(Vec3::Z)) && !follows(&up, [0.0, 2.0], off, Some(Vec3::Z)));
        assert!(follows(&bent, [0.0, 7.0], Vec3::new(3.0, 4.0, 0.0), None));
        assert!(!follows(&bent, [0.0, 7.0], Vec3::new(3.0, 4.0, 0.0), Some(Vec3::Z)), "it leaves the line over the corner");
    }

    /// A cubic that turns round almost on the spot, half way, is found bent too tightly, at its turn; an
    /// even one is not.
    #[test]
    fn a_curve_s_own_tight_bend_is_read() {
        let cubic = |poles: [[f64; 3]; 4]| {
            let p = poles.map(|q| Vec3::new(q[0], q[1], q[2]));
            let span = crate::point_path::SpaceBezier::cubic(p).unwrap();
            crate::datum::record_curves(&[crate::PathSeg::Bezier(span)]).unwrap().remove(0)
        };
        // x' is 0.0015 half way, where y' is zero and y'' is -60: a radius of 0.0015^2 / 60, 4e-8 mm.
        let tight = InputCorners::of_curves(&[cubic([[0.0, 0.0, 0.0], [9.999, 10.0, 0.0], [0.001, 10.0, 0.0], [10.0, 0.0, 0.0]])]);
        let even = InputCorners::of_curves(&[cubic([[0.0, 0.0, 0.0], [3.0, 5.0, 0.0], [7.0, 5.0, 0.0], [10.0, 0.0, 0.0]])]);
        assert!(even.tight.is_empty() && even.ends.len() == 2, "{even:?}");
        assert!(tight.tight.iter().any(|p| (p.x - 5.0).abs() < 0.01), "{tight:?}");
    }

    /// The oloid's two arcs of radius 30, about (-15, 0, 0) in y = 0 and (15, 0, 0) in z = 0: the first
    /// leaves its end (0, 0, 25.98) straight towards the second's end (45, 0, 0), so a wall between the
    /// two has no normal there. At (45, 0, 0) the second leaves across that line.
    #[test]
    fn a_wall_between_two_curves_is_flat_where_one_leaves_towards_the_other() {
        let high = 675f64.sqrt();
        let half = |a: Vec3, center: Vec3, axis: Vec3, angle: f64| crate::datum::arc_curve(center, axis, 30.0, a, angle).unwrap();
        let (left, right) = (Vec3::new(-15.0, 0.0, 0.0), Vec3::new(15.0, 0.0, 0.0));
        let top = Vec3::new(0.0, 0.0, high);
        let oloid = InputCorners::of_curves(&[
            half(top, left, Vec3::Y * -1.0, std::f64::consts::TAU / 3.0),
            half(Vec3::new(45.0, 0.0, 0.0), right, Vec3::Z, std::f64::consts::TAU / 3.0),
        ]);
        assert!(drawn_flat(top, &oloid), "{oloid:?}");
        assert!(!drawn_flat(Vec3::new(45.0, 0.0, 0.0), &oloid) && !drawn_flat(right, &oloid), "{oloid:?}");
        let before = InputCorners { flat: vec![Vec3::new(1.0, 0.0, 0.0)], ..InputCorners::default() };
        assert!(drawn_flat(Vec3::new(1.0, 0.0, 0.0), &before) && !drawn_flat(Vec3::ZERO, &before));
    }
}
