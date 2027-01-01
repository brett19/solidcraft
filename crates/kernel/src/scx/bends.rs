//! The corners of a feature's own input, and which of the check's findings are only those corners
//! again (behaviour decision 311).
//!
//! scx's check finds an edge whose curve turns a corner at a knot (`ShapeTest::Kink`) and a face
//! with such a line across it (`Flaw::Crease`), and doesn't know whether the curve the user drew had
//! that corner. Where it had, the body is what was asked and there is nothing to warn of. Where the
//! input is smooth, or nothing tells, the kernel made the corner and the finding stands. Every other
//! finding always stands.

use scx_brep::EdgeShape;
use scx_check::Finding;
use scx_curve::{Curve, ShapeTest, unsmooth_corners};
use scx_num::vector2d::Point2;
use scx_surface::{Flaw, Surface};
use solidcraft_math::det::DetMath;
use solidcraft_math::vec_geom::Vec3Geom;
use solidcraft_values::Vec3;

use crate::scx::ScxBody;

/// How near (mm) a corner of the body lies to the input's for the two to be one. A face is fitted to
/// its input within a tenth of this.
const SAME: f64 = 1e-4;

/// How near (mm) two curves' ends are to meet.
const MEET: f64 = 1e-6;

/// The turn (degrees) from which scx calls a joint a kink.
const TURN: f64 = 1.0;

/// The corners of what a feature was built from.
#[derive(Clone, Debug, Default)]
pub struct InputCorners {
    /// The points at which an input curve turns a corner, or two of them meet at one.
    pub at: Vec<Vec3>,
    /// The direction the feature carries its curves along, as an extrusion does.
    pub along: Option<Vec3>,
}

/// The points at which `curves`, each with the interval it runs over, turn a corner: inside one of
/// them, or where the ends of two meet.
#[must_use]
pub fn curve_corners(curves: &[(Curve, [f64; 2])]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = curves.iter().flat_map(|(c, over)| inner(c, *over)).collect();
    let ends: Vec<(usize, Vec3, Vec3)> = curves
        .iter()
        .enumerate()
        .flat_map(|(i, (c, [from, to]))| {
            let step = (to - from) * 1e-6;
            // Each end with the way the curve leaves it.
            [(*from, step), (*to, -step)].map(|(t, step)| {
                let p = xyz(c.point(t));
                (i, p, xyz(c.point(t + step)) - p)
            })
        })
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
#[must_use]
pub fn edge_corners(body: &crate::Body) -> Vec<Vec3> {
    let Some(b) = body.held_body().and_then(|h| h.as_any().downcast_ref::<ScxBody>()) else { return Vec::new() };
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
    let (la, lb) = (a.len(), b.len());
    (la > 0.0 && lb > 0.0).then(|| a.cross(b).len().det_atan2(a.dot(b)).to_degrees())
}

fn xyz(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// Whether finding `f` of `b` is a corner that `input` has too.
pub(crate) fn is_the_inputs(b: &ScxBody, f: &Finding, input: &InputCorners) -> bool {
    match f {
        Finding::CurveShape { edge, test: ShapeTest::Kink, at, .. } => match b.body.edge(*edge).map(|e| e.shape()) {
            Some(EdgeShape::Curve { curve, .. }) => {
                let p = xyz(curve.point(*at));
                input.at.iter().any(|q| apart(p, *q, input.along) < SAME)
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
        _ => false,
    }
}

/// How far `p` lies from `q`, or from the line through `q` along `along`.
fn apart(p: Vec3, q: Vec3, along: Option<Vec3>) -> f64 {
    let d = p - q;
    let off = along.map_or(d, |n| d - n * (d.dot(n) / n.dot(n)));
    off.len()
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
}
