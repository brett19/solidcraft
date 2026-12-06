//! SolidCraft profile segments (`Seg2`) as scx planar segments (`scx_planar::Segment`), through a
//! rigid map of the sketch plane onto the scx frame's `x, y` plane.

use crate::gaps::{Gap, unported};
use std::f64::consts::TAU;

use scx_num::frame::Sense;
use scx_num::vector2d::{Point2, Vec2 as XVec2};
use scx_planar::Segment;
use solidcraft_kernel_api::{BackendError, Seg2, Vec2};
use solidcraft_math::prelude::*;

/// A rigid map of sketch coordinates onto a frame's: `p' = m p + o`, `flip` when it mirrors.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Map2 {
    pub m: [[f64; 2]; 2],
    pub o: [f64; 2],
}

impl Map2 {
    /// The sketch coordinates turned by `-theta` (the frame's x axis at angle `theta`).
    pub(crate) fn turned(theta: f64) -> Map2 {
        let (s, c) = theta.sin_cos();
        Map2 { m: [[c, s], [-s, c]], o: [0.0, 0.0] }
    }

    pub(crate) fn flips(&self) -> bool {
        self.m[0][0] * self.m[1][1] - self.m[0][1] * self.m[1][0] < 0.0
    }

    pub(crate) fn at(&self, p: Vec2) -> [f64; 2] {
        [self.m[0][0] * p.x + self.m[0][1] * p.y + self.o[0], self.m[1][0] * p.x + self.m[1][1] * p.y + self.o[1]]
    }

    fn point(&self, p: Vec2) -> Point2 {
        let [x, y] = self.at(p);
        Point2::new(x, y)
    }
}

/// How near a full turn an arc's sweep is taken as a whole circle.
const WHOLE: f64 = 1e-9;

/// Whether `s` is a whole circle, and where it starts (its seam), in sketch coordinates.
pub(crate) fn circle_seam(s: &Seg2) -> Option<Vec2> {
    match *s {
        Seg2::Arc { center, radius, start, sweep } if (sweep.abs() - TAU).abs() <= WHOLE => {
            Some(Vec2::new(center.x + radius * start.cos(), center.y + radius * start.sin()))
        }
        _ => None,
    }
}

/// The start angle of a whole circle `s`.
pub(crate) fn circle_start(s: &Seg2) -> Option<f64> {
    match *s {
        Seg2::Arc { start, sweep, .. } if (sweep.abs() - TAU).abs() <= WHOLE => Some(start),
        _ => None,
    }
}

/// `s` mapped by `map` as scx's segment. A whole circle's seam is scx's (`centre + (r, 0)` in
/// the frame): the caller checks it lies where the sketch's does.
pub(crate) fn segment(s: &Seg2, map: &Map2) -> Result<Segment, BackendError> {
    let flip = map.flips();
    let sense = |ccw: bool| if ccw != flip { Sense::Forward } else { Sense::Reversed };
    Ok(match *s {
        Seg2::Line { a, b } => Segment::line(map.point(a), map.point(b)),
        Seg2::Arc { center, radius, start, sweep } => {
            if !(radius.is_finite() && radius > 0.0 && sweep.is_finite() && start.is_finite()) || sweep.abs() > TAU + WHOLE {
                return Err(BackendError::Invalid(format!("an arc of radius {radius} sweeping {sweep}")));
            }
            if (sweep.abs() - TAU).abs() <= WHOLE {
                Segment::circle(map.point(center), radius, sense(sweep > 0.0))
            } else {
                let at = |a: f64| Vec2::new(center.x + radius * a.cos(), center.y + radius * a.sin());
                Segment::arc(map.point(center), map.point(at(start)), map.point(at(start + sweep)), sense(sweep > 0.0))
            }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => Segment::cubic(map.point(p0), map.point(p1), map.point(p2), map.point(p3)),
        Seg2::Conic { a, apex, b, w } => {
            let (a, apex, b) = (map.at(a), map.at(apex), map.at(b));
            ellipse(a, apex, b, w)?
        }
        Seg2::Bezier { n, .. } => {
            return Err(unported(
                Gap::SegmentKinds,
                format!(
                    "scx_planar::Segment has no Bézier of degree {n} (lines, arcs, circles, ellipse arcs and cubics only): a profile drawn with a higher-degree spline piece"
                ),
            ));
        }
    })
}

/// The rational quadratic Bézier from `a` to `b` with control `apex` of weight `w` (ends 1) as
/// the ellipse arc it is (`w < 1`); a parabola (`w = 1`) or hyperbola (`w > 1`) is refused.
fn ellipse(a: [f64; 2], apex: [f64; 2], b: [f64; 2], w: f64) -> Result<Segment, BackendError> {
    if !(w.is_finite() && w > 0.0) {
        return Err(BackendError::Invalid(format!("a conic of weight {w}")));
    }
    if w >= 1.0 - 1e-9 {
        return Err(unported(
            Gap::SegmentKinds,
            format!("scx_planar::Segment has no parabola or hyperbola arc (a sketch conic of weight {w}; ellipse arcs only)"),
        ));
    }
    let w2 = w * w;
    let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
    let k = w2 / (1.0 - w2);
    let c = [m[0] + (m[0] - apex[0]) * k, m[1] + (m[1] - apex[1]) * k];
    // The shoulder, the point at t = 1/2.
    let s = [(m[0] + w * apex[0]) / (1.0 + w), (m[1] + w * apex[1]) / (1.0 + w)];
    // The quadratic form A with (p - c)ᵀ A (p - c) = 1 through a, b and the shoulder.
    let row = |p: [f64; 2]| {
        let (x, y) = (p[0] - c[0], p[1] - c[1]);
        [x * x, 2.0 * x * y, y * y]
    };
    let rows = [row(a), row(b), row(s)];
    let det3 = |r: [[f64; 3]; 3]| {
        r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
    };
    let d = det3(rows);
    let scale = rows.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
    if !(d.is_finite() && d.abs() > 1e-12 * scale.powi(3)) {
        return Err(unported(Gap::SegmentKinds, "a sketch conic too flat to read as an ellipse arc"));
    }
    let with = |col: usize| {
        let mut r = rows;
        for q in &mut r {
            if let Some(v) = q.get_mut(col) {
                *v = 1.0;
            }
        }
        det3(r) / d
    };
    let (qa, qb, qc) = (with(0), with(1), with(2));
    if !(qa > 0.0 && qa * qc - qb * qb > 0.0) {
        return Err(unported(Gap::SegmentKinds, "a sketch conic of weight below 1 that does not read as an ellipse"));
    }
    let phi = 0.5 * (2.0 * qb).atan2(qa - qc);
    let u = [phi.cos(), phi.sin()];
    let v = [-u[1], u[0]];
    let form = |d: [f64; 2]| qa * d[0] * d[0] + 2.0 * qb * d[0] * d[1] + qc * d[1] * d[1];
    let (lu, lv) = (form(u), form(v));
    if !(lu > 0.0 && lv > 0.0) {
        return Err(unported(Gap::SegmentKinds, "a sketch conic of weight below 1 that does not read as an ellipse"));
    }
    let ru = 1.0 / lu.sqrt();
    let ratio = (lu / lv).sqrt();
    // The arc runs counter-clockwise when it leaves `a` turning left about the centre.
    let ccw = (a[0] - c[0]) * (apex[1] - a[1]) - (a[1] - c[1]) * (apex[0] - a[0]) > 0.0;
    // Check: the conic's point at t = 1/4 lies on the ellipse.
    let t = 0.25;
    let (b0, b1, b2) = ((1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t) * w, t * t);
    let den = b0 + b1 + b2;
    let q = [(b0 * a[0] + b1 * apex[0] + b2 * b[0]) / den, (b0 * a[1] + b1 * apex[1] + b2 * b[1]) / den];
    let size = ru.max(ru * ratio);
    if (form([q[0] - c[0], q[1] - c[1]]).sqrt() - 1.0).abs() > 1e-9 * (1.0 + size) {
        return Err(unported(Gap::SegmentKinds, "a sketch conic of weight below 1 that does not read as an ellipse to 1e-9"));
    }
    Ok(Segment::ellipse(
        Point2::new(c[0], c[1]),
        XVec2::new(u[0] * ru, u[1] * ru),
        ratio,
        [Point2::new(a[0], a[1]), Point2::new(b[0], b[1])],
        if ccw { Sense::Forward } else { Sense::Reversed },
    ))
}

/// Whether `s` and `t` are free-form pieces (conics or Béziers) of one degree.
pub(crate) fn free_form_degree(s: &Seg2) -> Option<u8> {
    match *s {
        Seg2::Conic { .. } => Some(2),
        Seg2::Cubic { .. } => Some(3),
        Seg2::Bezier { n, .. } => Some(n),
        Seg2::Line { .. } | Seg2::Arc { .. } => None,
    }
}

/// Whether two segments are arcs of one circle (centre and radius within `1e-9` of the size)
/// meeting end to end.
pub(crate) fn same_circle(s: &Seg2, t: &Seg2) -> bool {
    match (*s, *t) {
        (Seg2::Arc { center: c1, radius: r1, .. }, Seg2::Arc { center: c2, radius: r2, .. }) => {
            let tol = 1e-9 * (1.0 + r1.abs().max(r2.abs()) + c1.len().max(c2.len()));
            c1.dist(c2) <= tol && (r1 - r2).abs() <= tol && s.end().dist(t.start()) <= 1e-7 * (1.0 + r1)
        }
        _ => false,
    }
}
