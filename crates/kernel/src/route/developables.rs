//! The router's developable surfaces: a panel's chart (`scx_sheetmetal::Chart`), curves of its
//! parameters carried through it, and the cubic pieces that follow a curve carried into the flat
//! (`scx_sheetmetal::hermite`).

use scx_num::units::Length;
use scx_num::vector2d::{Point2, Vec2 as XVec2};
use scx_planar::Segment;
use scx_sheetmetal::{Aim, Chart, Followed, PanelRefusal, RollNeutral, Seg, SegFault};
use solidcraft_values::{Seg2, Vec2, Vec3};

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
