//! The router's developable surfaces: a panel's chart (`scx_sheetmetal::Chart`), curves of its
//! parameters carried through it, and the cubic pieces that follow a curve carried into the flat
//! (`scx_sheetmetal::hermite`).

use solidcraft_math::det::DetMath as _;
use std::f64::consts::{PI, TAU};

use scx_num::frame::Sense;
use scx_num::units::Length;
use scx_num::vector2d::{Point2, Vec2 as XVec2};
use scx_planar::Segment;
use scx_sheetmetal::{Aim, Followed, Material, PanelRefusal, RollNeutral, Seg, SegFault};
use solidcraft_values::{Loop2, Seg2, Vec2, Vec3};

/// A rolled panel's chart: its surface laid flat at its neutral depth ([`rolled_chart`]).
pub use scx_sheetmetal::Chart;

pub use solidcraft_kernel_api::developables::DevelopRefused;

/// The relative rounding a cubic piece's control points carry ([`cubic`]).
pub const ROUNDING: f64 = scx_sheetmetal::hermite::ROUNDING;

fn refusal(r: PanelRefusal) -> DevelopRefused {
    match r {
        PanelRefusal::RollRadius => DevelopRefused::Radius,
        PanelRefusal::ConeHalfAngle => DevelopRefused::HalfAngle,
        PanelRefusal::ConeApex => DevelopRefused::Apex,
        PanelRefusal::ConeSpiral => DevelopRefused::NotCertified,
        _ => DevelopRefused::Unreadable,
    }
}

fn finite(p: [f64; 2]) -> Result<Point2, DevelopRefused> {
    if p[0].is_finite() && p[1].is_finite() { Ok(Point2::new(p[0], p[1])) } else { Err(DevelopRefused::NotFinite) }
}

fn out(p: Point2) -> Result<[f64; 2], DevelopRefused> {
    if p.x.is_finite() && p.y.is_finite() { Ok([p.x, p.y]) } else { Err(DevelopRefused::NotFinite) }
}

/// The chart of a panel on `surface`, of a sheet `thickness` thick (mm) whose rolls and cones are
/// developed at `roll`.
///
/// # Errors
/// [`DevelopRefused::Radius`], [`DevelopRefused::HalfAngle`]: a roll or cone with no chart;
/// [`DevelopRefused::NotFinite`] for a thickness that is not finite.
pub fn chart(surface: &scx_sheetmetal::Surface, thickness: f64, roll: RollNeutral) -> Result<Chart, DevelopRefused> {
    if !thickness.is_finite() {
        return Err(DevelopRefused::NotFinite);
    }
    Chart::of(surface, Length::from_mm(thickness), roll).map_err(refusal)
}

/// The flat point of the chart's parameters `uv`.
///
/// # Errors
/// [`DevelopRefused::NotFinite`]: a number that is not finite.
pub fn chart_point(chart: &Chart, uv: [f64; 2]) -> Result<[f64; 2], DevelopRefused> {
    out(chart.point(finite(uv)?))
}

/// The parameters of the flat point `p`: [`chart_point`] undone. On a cone the angle is in the
/// turn nearest `near_u`.
///
/// # Errors
/// As [`chart_point`].
pub fn chart_param(chart: &Chart, p: [f64; 2], near_u: f64) -> Result<[f64; 2], DevelopRefused> {
    if !near_u.is_finite() {
        return Err(DevelopRefused::NotFinite);
    }
    out(chart.param(finite(p)?, near_u))
}

/// The chart's partial derivatives at `uv`, `[∂/∂u, ∂/∂v]`.
///
/// # Errors
/// As [`chart_point`].
pub fn chart_jacobian(chart: &Chart, uv: [f64; 2]) -> Result<[[f64; 2]; 2], DevelopRefused> {
    let p = finite(uv)?;
    let du = chart.push(p, XVec2::new(1.0, 0.0));
    let dv = chart.push(p, XVec2::new(0.0, 1.0));
    Ok([out(Point2::new(du.x, du.y))?, out(Point2::new(dv.x, dv.y))?])
}

/// Each segment of the chart's parameters laid flat, in order: exactly where the chart keeps its
/// kind, else by cubic spans each proved within `target` of it.
///
/// # Errors
/// [`DevelopRefused::NotFinite`] for a `target` not above 0 and finite, or a segment that is not;
/// [`DevelopRefused::Unreadable`] for a segment with no length or a bad arc, weight or degree;
/// [`DevelopRefused::Apex`] where a cone's apex lies within a segment's box;
/// [`DevelopRefused::NotCertified`] for a segment no spans are proved to follow within `target`.
pub fn flatten_curves(chart: &Chart, curves: &[Seg], target: f64) -> Result<Vec<Followed>, DevelopRefused> {
    let aim = Aim::new(Length::from_mm(target)).ok_or(DevelopRefused::NotFinite)?;
    curves
        .iter()
        .map(|c| {
            let seg = c.to_segment().map_err(|e| match e {
                SegFault::NotFinite => DevelopRefused::NotFinite,
                _ => DevelopRefused::Unreadable,
            })?;
            let followed = chart.follow(&seg, aim).map_err(refusal)?;
            // scx keeps what it reached when no spans meet the aim (its bound says how close):
            // a follow past `target` is not proved.
            if followed.deviation <= target { Ok(followed) } else { Err(DevelopRefused::NotCertified) }
        })
        .collect()
}

/// An ellipse arc of the flat as SolidCraft's conic arcs, each at most a quarter turn; `None`
/// for any other kind or an arc whose angles are not had.
pub fn ellipse_conics(s: &Segment) -> Option<Vec<Seg2>> {
    match s {
        Segment::Ellipse { .. } => crate::prism::loose::segment(s).ok(),
        _ => None,
    }
}

/// A piece of a curve's parameter over which the curve is smooth ([`smooth_pieces`]):
/// `scx_sheetmetal::hermite::Smooth`.
#[derive(Clone, Debug, PartialEq)]
pub struct Smooth(scx_sheetmetal::hermite::Smooth);

impl Smooth {
    /// The piece of the parameter.
    #[must_use]
    pub fn span(&self) -> [f64; 2] {
        let s = self.0.span();
        [s.min(), s.max()]
    }

    /// At least the length of each of the curve's first four derivatives anywhere on the piece.
    #[must_use]
    pub fn rates(&self) -> [f64; 4] {
        self.0.rates()
    }

    /// At most how far a point of the piece lies from the curve at the same parameter.
    #[must_use]
    pub fn slack(&self) -> f64 {
        self.0.slack()
    }

    /// The curve's point and first derivative at `t`, from the piece's own form; `None` where
    /// it is not finite.
    #[must_use]
    pub fn at(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let (p, d) = self.0.at(t)?;
        Some((Vec3::new(p.x, p.y, p.z), Vec3::new(d.x, d.y, d.z)))
    }
}

/// The pieces of `curve` across `span` over which it is smooth, in order, with bounds on their
/// first four derivatives (`scx_sheetmetal::hermite::smooth_pieces`).
///
/// # Errors
///
/// A span not finite and increasing, or past a spline's domain; a spline whose pieces cannot be
/// had; a bound not finite; a kind of curve with no smooth form.
pub fn smooth_pieces(curve: &scx_curve::Curve, span: [f64; 2]) -> crate::Result<Vec<Smooth>> {
    use scx_sheetmetal::hermite::SmoothError;
    let [a, b] = span;
    let over = scx_num::extent1d::Extent1d::new(a, b)
        .filter(|_| a < b)
        .ok_or_else(|| crate::KernelError::Invalid("smooth pieces: the span is not finite and increasing".into()))?;
    let pieces = scx_sheetmetal::hermite::smooth_pieces(curve, over).map_err(|e| {
        crate::KernelError::Invalid(
            match e {
                SmoothError::Span => "smooth pieces: the span is not finite and increasing",
                SmoothError::Pieces => "smooth pieces: the spline's Bézier pieces cannot be had",
                SmoothError::Uncovered => "smooth pieces: the span runs past the curve's own",
                SmoothError::Unbounded => "smooth pieces: a derivative bound is not finite",
                SmoothError::Kind => "smooth pieces: this kind of curve has no smooth form",
                _ => "smooth pieces: refused",
            }
            .into(),
        )
    })?;
    Ok(pieces.into_iter().map(Smooth).collect())
}

/// A bound on the length of the fourth derivative of a map of a curve.
pub fn fourth(c: [f64; 4], g: [f64; 4]) -> f64 {
    scx_sheetmetal::hermite::fourth(c, g)
}

/// How far a cubic piece over a step `h` lies at most from the carried curve it follows.
pub fn remainder(h: f64, fourth: f64) -> f64 {
    scx_sheetmetal::hermite::remainder(h, fourth)
}

/// The parameters across `span`, in order, between which cubic pieces stand proved within `tol`
/// of the curve they follow; `None` where no such pieces are had.
pub fn nodes(off: impl Fn(f64, f64) -> Option<f64>, span: [f64; 2], tol: f64) -> Option<Vec<f64>> {
    let [a, b] = span;
    if !(a.is_finite() && b.is_finite() && a < b) {
        return None;
    }
    let at = |s: f64| if s >= 1.0 { b } else { a + s * (b - a) };
    let found = scx_sheetmetal::hermite::nodes(|s0, s1| off(at(s0), at(s1)), 1, tol)?;
    (found.bound <= tol).then(|| found.params.into_iter().map(at).collect())
}

/// The cubic from `p0`, leaving it at the rate `d0`, to `p3`, reaching it at the rate `d3`, over
/// a step `h` of the parameter.
pub fn cubic(p0: Vec2, d0: Vec2, p3: Vec2, d3: Vec2, h: f64) -> Segment {
    let p = |v: Vec2| Point2::new(v.x, v.y);
    let d = |v: Vec2| XVec2::new(v.x, v.y);
    scx_sheetmetal::hermite::cubic(p(p0), d(d0), p(p3), d(d3), h)
}

/// A sheet surface that rolls: a cylinder of `radius` (mm) or a cone of `half_angle` (radians),
/// with the material inside it (towards its axis) or outside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rolled {
    /// A cylinder.
    Cylinder {
        /// Its radius (mm).
        radius: f64,
        /// Whether the material lies inside it.
        material_inward: bool,
    },
    /// A cone.
    Cone {
        /// Its half angle (radians).
        half_angle: f64,
        /// Whether the material lies inside it.
        material_inward: bool,
    },
}

/// The chart of a panel on `surface`, of a sheet `thickness` thick (mm), its neutral surface at
/// K-factor `roll_k` through the thickness.
///
/// # Errors
/// [`DevelopRefused::Unreadable`] for a K-factor the chart does not take; as [`chart`] otherwise.
pub fn rolled_chart(surface: Rolled, thickness: f64, roll_k: f64) -> Result<Chart, DevelopRefused> {
    let material = |inward: bool| if inward { Material::Inside } else { Material::Outside };
    let placed = match surface {
        Rolled::Cylinder { radius, material_inward } => {
            scx_sheetmetal::Surface::Cylinder { radius: Length::from_mm(radius), material: material(material_inward) }
        }
        Rolled::Cone { half_angle, material_inward } => scx_sheetmetal::Surface::Cone { half_angle, material: material(material_inward) },
    };
    let roll = RollNeutral::new(roll_k).map_err(|_| DevelopRefused::Unreadable)?;
    chart(&placed, thickness, roll)
}

/// One loop of the chart's parameters laid flat, with the index of the segment each flat
/// segment came from: every segment (an arc in pieces of at most half a turn) laid in one call
/// ([`flatten_curves`]), each followed within `target` (mm); an ellipse arc of the flat comes
/// back as its conic arcs.
///
/// # Errors
/// [`DevelopRefused::Unreadable`] for a segment the chart cannot take (an arc of no sweep or
/// radius, or not finite) or a flat segment the sheet has no segment for; as
/// [`flatten_curves`] otherwise.
pub fn flatten_loop(chart: &Chart, lp: &Loop2, target: f64) -> Result<(Vec<Seg2>, Vec<usize>), DevelopRefused> {
    let (mut curves, mut from) = (Vec::new(), Vec::new());
    for (i, s) in lp.segs.iter().enumerate() {
        for seg in to_segs(s).ok_or(DevelopRefused::Unreadable)? {
            curves.push(seg);
            from.push(i);
        }
    }
    let followed = flatten_curves(chart, &curves, target)?;
    let (mut segs, mut origins) = (Vec::new(), Vec::new());
    for (f, &i) in followed.iter().zip(&from) {
        for seg in &f.segs {
            for piece in of_segment(seg).ok_or(DevelopRefused::Unreadable)? {
                segs.push(piece);
                origins.push(i);
            }
        }
    }
    Ok((segs, origins))
}

/// [`cubic`] as SolidCraft's segment; `None` where it has none.
#[must_use]
pub fn cubic_seg(p0: Vec2, d0: Vec2, p3: Vec2, d3: Vec2, h: f64) -> Option<Seg2> {
    of_seg(&cubic(p0, d0, p3, d3, h))
}

fn pt(v: Vec2) -> Point2 {
    Point2::new(v.x, v.y)
}

fn v2(p: Point2) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// A segment of the sheet's parameters as the chart's segments: an arc in pieces of at most
/// half a turn (the chart's arc is less than a whole one). `None` for an arc of no sweep or
/// radius, or one that is not finite.
fn to_segs(s: &Seg2) -> Option<Vec<Seg>> {
    Some(match *s {
        Seg2::Line { a, b } => vec![Seg::Line { start: pt(a), end: pt(b) }],
        Seg2::Arc { center, radius, start, sweep } => {
            if !(radius > 0.0 && radius.is_finite() && start.is_finite() && sweep.is_finite() && sweep != 0.0) {
                return None;
            }
            // At most 64 half turns: past that the arc is not a profile's.
            let count = (1..=64u32).find(|k| f64::from(*k) * PI >= sweep.abs())?;
            let n = f64::from(count);
            let at = |a: f64| pt(center + Vec2::new(a.det_cos(), a.det_sin()) * radius);
            let sense = if sweep > 0.0 { Sense::Forward } else { Sense::Reversed };
            (0..count)
                .map(|k| {
                    let a0 = start + sweep * f64::from(k) / n;
                    let a1 = start + sweep * f64::from(k + 1) / n;
                    Seg::Arc { centre: pt(center), start: at(a0), end: at(a1), sense }
                })
                .collect()
        }
        Seg2::Cubic { p0, p1, p2, p3 } => vec![Seg::Cubic { points: [pt(p0), pt(p1), pt(p2), pt(p3)] }],
        Seg2::Conic { a, apex, b, w } => vec![Seg::Conic { start: pt(a), apex: pt(apex), end: pt(b), weight: w }],
        Seg2::Bezier { n, p } => vec![Seg::Bezier { points: p.iter().take(usize::from(n) + 1).copied().map(pt).collect() }],
    })
}

/// A segment of the flat as the sheet's: an ellipse arc (a conic below weight 1, as the chart
/// holds it) as its conic arcs, any other kind as [`of_seg`].
fn of_segment(s: &Segment) -> Option<Vec<Seg2>> {
    match s {
        Segment::Ellipse { .. } => ellipse_conics(s),
        _ => of_seg(s).map(|s| vec![s]),
    }
}

/// A segment of the flat as the sheet's. `None` for a kind the sheet has no segment for, or a
/// Bézier of more control points than the sheet's holds.
fn of_seg(s: &Segment) -> Option<Seg2> {
    Some(match s {
        Segment::Line { start, end } => Seg2::Line { a: v2(*start), b: v2(*end) },
        Segment::Arc { centre, start, end, sense } => {
            let (c, a, b) = (v2(*centre), v2(*start) - v2(*centre), v2(*end) - v2(*centre));
            let (a0, a1) = (a.y.det_atan2(a.x), b.y.det_atan2(b.x));
            let turn = (a1 - a0).rem_euclid(TAU);
            let sweep = match sense {
                Sense::Forward => turn,
                Sense::Reversed => turn - TAU,
            };
            Seg2::Arc { center: c, radius: a.x.det_hypot(a.y), start: a0, sweep }
        }
        Segment::Conic { start, apex, end, weight } => Seg2::Conic { a: v2(*start), apex: v2(*apex), b: v2(*end), w: *weight },
        Segment::Cubic { start, c1, c2, end } => Seg2::Cubic { p0: v2(*start), p1: v2(*c1), p2: v2(*c2), p3: v2(*end) },
        Segment::Bezier(b) => {
            let points = b.controls();
            let mut p = [Vec2::ZERO; solidcraft_values::profile::MAX_BEZIER_CTRL];
            if points.is_empty() || points.len() > p.len() {
                return None;
            }
            for (q, c) in p.iter_mut().zip(points) {
                *q = v2(*c);
            }
            Seg2::Bezier { n: u8::try_from(points.len() - 1).ok()?, p }
        }
        _ => return None,
    })
}
