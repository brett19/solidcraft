//! How a panel's parameters flatten: the kernel's chart of the panel's surface at the depth of
//! its neutral surface, asked for through the kernel interface (`solidcraft_kernel::developables`),
//! read in the sheet's parameters. A panel keeps its region in its own surface's parameters, so
//! the surface's flow (its parameter lines) maps exactly to the flat and back.
//!
//! The chart takes the sheet's parameters as they are: a roll's (along the axis, angle) and a
//! cone's (distance `s` from the apex along a ruling, angle `y`). A plane's chart in its own
//! orthonormal coordinates is the identity, so a planar panel's region is its flat as drawn.
//!
//! Not upstream (SolidCraft's sheet development, docs/layers.md §1).
//!
//! Deviations: none (no upstream counterpart). No recursion.

use std::f64::consts::{PI, TAU};

use scx_num::frame::Sense;
use scx_num::vector2d::Point2;
use scx_planar::Segment;
use scx_sheetmetal::{Chart, Material, RollNeutral, Seg};
use solidcraft_kernel::developables::{DevelopRefused, chart, chart_jacobian, chart_param, chart_point, ellipse_conics, flatten_curves};
use solidcraft_math::prelude::*;
use solidcraft_values::{Loop2, Region2, Seg2, Vec2};

use super::{PanelRefusal, Sheet, Surface};

/// How close (mm) a curve the chart does not keep exactly (any curve on a cone but a ruling or a
/// circle round its axis) is followed in the flat: every span's proved bound is within it.
const FOLLOW_TOL: f64 = 1e-4;

/// Where a roll's neutral surface lies through the thickness, as a K-factor: at mid-thickness.
/// A roll is formed, not braked, so the rule's K (its press brake's) is not a roll's. DIN 6935
/// puts the neutral fiber k·T/2 from the inside, k = 0.65 + 0.5·lg(R/T) up to 1, which it
/// reaches at R/T = 10^0.7 (about 5): from there on, the radius at which Convert takes a
/// modelled corner for a roll, the fiber lies at T/2. Every roll and rolled cone is developed
/// at that K.
pub(crate) const ROLL_K: f64 = 0.5;

/// From a panel's parameters to its neutral surface laid flat.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Flatten {
    /// A planar panel: its parameters are its plane's coordinates, and the neutral surface has
    /// its shape.
    Same,
    /// A cylinder or a cone laid flat at its neutral depth: the kernel's chart of it.
    Rolled(Chart),
}

impl Flatten {
    /// The chart of a panel on `surface` of `sheet`. A roll or a cone with no chart (its
    /// radius, its neutral radius, its half angle) is refused.
    pub(crate) fn of(surface: &Surface, sheet: &Sheet) -> Result<Flatten, PanelRefusal> {
        let material = |inward: bool| if inward { Material::Inside } else { Material::Outside };
        let placed = match *surface {
            Surface::Plane => return Ok(Flatten::Same),
            Surface::Cylinder { radius, material_inward } => {
                if !radius.is_finite() {
                    return Err(PanelRefusal::NotFinite);
                }
                scx_sheetmetal::Surface::Cylinder { radius: scx_num::units::Length::from_mm(radius), material: material(material_inward) }
            }
            Surface::Cone { half_angle, material_inward } => {
                if !half_angle.is_finite() {
                    return Err(PanelRefusal::NotFinite);
                }
                if !(half_angle > 0.0) {
                    return Err(PanelRefusal::ConeHalfAngle);
                }
                scx_sheetmetal::Surface::Cone { half_angle, material: material(material_inward) }
            }
        };
        let roll = RollNeutral::new(ROLL_K).map_err(|_| PanelRefusal::ChartRefused)?;
        chart(&placed, sheet.thickness, roll).map(Flatten::Rolled).map_err(refusal)
    }

    /// The flat point of the panel's parameters `p`.
    pub(crate) fn point(&self, p: Vec2) -> Result<Vec2, PanelRefusal> {
        match self {
            Flatten::Same => Ok(p),
            Flatten::Rolled(c) => chart_point(c, [p.x, p.y]).map(|[x, y]| Vec2::new(x, y)).map_err(refusal),
        }
    }

    /// The parameters of a point of the neutral surface laid flat: [`Flatten::point`] undone. A
    /// cone's angle is the one nearest `near` (radians round its axis).
    pub(crate) fn param(&self, p: Vec2, near: f64) -> Result<Vec2, PanelRefusal> {
        match self {
            Flatten::Same => Ok(p),
            Flatten::Rolled(c) => chart_param(c, [p.x, p.y], near).map(|[u, v]| Vec2::new(u, v)).map_err(refusal),
        }
    }

    /// The parameter direction `v` at `p`, flattened (the chart's derivative there), as a unit
    /// vector; `None` where it has no length.
    pub(crate) fn dir(&self, p: Vec2, v: Vec2) -> Result<Option<Vec2>, PanelRefusal> {
        let along = |[du, dv]: [[f64; 2]; 2], [a, b]: [f64; 2]| Vec2::new(du[0], du[1]) * a + Vec2::new(dv[0], dv[1]) * b;
        match self {
            Flatten::Same => Ok(v.normalized()),
            Flatten::Rolled(c) => chart_jacobian(c, [p.x, p.y]).map(|j| along(j, [v.x, v.y]).normalized()).map_err(refusal),
        }
    }

    /// The region flattened, and for every segment of each of its loops the index of the
    /// segment of the panel's own loop it came from: a curve the chart does not keep becomes
    /// several pieces, each proved within [`FOLLOW_TOL`] of its image.
    pub(crate) fn region(&self, r: &Region2) -> Result<(Region2, Vec<Vec<usize>>), PanelRefusal> {
        let mut origins = Vec::new();
        let mut map_loop = |lp: &Loop2| -> Result<Loop2, PanelRefusal> {
            let (segs, from) = self.lay(lp)?;
            origins.push(from);
            Ok(Loop2 { segs })
        };
        let outer = map_loop(&r.outer)?;
        let holes = r.holes.iter().map(&mut map_loop).collect::<Result<_, _>>()?;
        Ok((Region2 { outer, holes }, origins))
    }

    /// One loop laid flat, with the index of the segment each flat segment came from: every
    /// segment (an arc in pieces of at most half a turn) laid by the kernel in one call
    /// ([`flatten_curves`]).
    fn lay(&self, lp: &Loop2) -> Result<(Vec<Seg2>, Vec<usize>), PanelRefusal> {
        let chart = match self {
            Flatten::Same => return Ok((lp.segs.clone(), (0..lp.segs.len()).collect())),
            Flatten::Rolled(c) => c,
        };
        let (mut curves, mut from) = (Vec::new(), Vec::new());
        for (i, s) in lp.segs.iter().enumerate() {
            for seg in to_segs(s).ok_or(PanelRefusal::ChartRefused)? {
                curves.push(seg);
                from.push(i);
            }
        }
        let followed = flatten_curves(chart, &curves, FOLLOW_TOL).map_err(refusal)?;
        let (mut segs, mut origins) = (Vec::new(), Vec::new());
        for (f, &i) in followed.iter().zip(&from) {
            for seg in &f.segs {
                for piece in of_segment(seg).ok_or(PanelRefusal::ChartRefused)? {
                    segs.push(piece);
                    origins.push(i);
                }
            }
        }
        Ok((segs, origins))
    }
}

fn pt(v: Vec2) -> Point2 {
    Point2::new(v.x, v.y)
}

fn v2(p: Point2) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// A segment of the sheet's parameters as the kernel's segments: an arc in pieces of at most
/// half a turn (the kernel's arc is less than a whole one). `None` for an arc of no sweep or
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
            let at = |a: f64| pt(center + Vec2::from_angle(a) * radius);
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

/// A segment of the kernel's flat as the sheet's: an ellipse arc (a conic below weight 1, as the
/// kernel holds it) as its conic arcs, any other kind as [`of_seg`].
fn of_segment(s: &Segment) -> Option<Vec<Seg2>> {
    match s {
        Segment::Ellipse { .. } => ellipse_conics(s),
        _ => of_seg(s).map(|s| vec![s]),
    }
}

/// A segment of the kernel's flat as the sheet's. `None` for a kind the sheet has no segment
/// for, or a Bézier of more control points than the sheet's holds.
pub(crate) fn of_seg(s: &Segment) -> Option<Seg2> {
    Some(match s {
        Segment::Line { start, end } => Seg2::Line { a: v2(*start), b: v2(*end) },
        Segment::Arc { centre, start, end, sense } => {
            let (c, a, b) = (v2(*centre), v2(*start) - v2(*centre), v2(*end) - v2(*centre));
            let (a0, a1) = (a.y.atan2(a.x), b.y.atan2(b.x));
            let turn = (a1 - a0).rem_euclid(TAU);
            let sweep = match sense {
                Sense::Forward => turn,
                Sense::Reversed => turn - TAU,
            };
            Seg2::Arc { center: c, radius: a.len(), start: a0, sweep }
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

/// The sheet's refusal for the kernel's.
fn refusal(e: DevelopRefused) -> PanelRefusal {
    match e {
        DevelopRefused::Radius => PanelRefusal::RollRadius,
        DevelopRefused::HalfAngle => PanelRefusal::ConeHalfAngle,
        DevelopRefused::Apex => PanelRefusal::ConeApex,
        DevelopRefused::NotCertified => PanelRefusal::ConeSpiral,
        DevelopRefused::NotFinite => PanelRefusal::NotFinite,
        DevelopRefused::Unreadable => PanelRefusal::ChartRefused,
    }
}

#[cfg(test)]
mod tests {
    use super::{FOLLOW_TOL, Flatten, Loop2, ROLL_K, Region2, Seg2, Vec2};
    use crate::flat::{PanelRefusal, Sheet, Surface};
    use solidcraft_math::prelude::*;

    fn from_angle(a: f64) -> Vec2 {
        Vec2::from_angle(a)
    }

    const T: f64 = 2.0;

    fn sheet() -> Sheet {
        Sheet { thickness: T, k_factor: 0.4, ..Sheet::default() }
    }

    fn one_loop(segs: Vec<Seg2>) -> Region2 {
        Region2 { outer: Loop2 { segs }, holes: Vec::new() }
    }

    /// A line on a roll lands bit for bit where the roll's closed form `(x, y N)` puts its ends,
    /// `N` the neutral radius, with the material either way.
    #[test]
    fn a_line_on_a_roll_flattens_bit_for_bit_as_its_closed_form() {
        for (inward, neutral) in [(false, 40.0 + ROLL_K * T), (true, 40.0 - (1.0 - ROLL_K) * T)] {
            let map = Flatten::of(&Surface::Cylinder { radius: 40.0, material_inward: inward }, &sheet()).unwrap();
            let (a, b) = (Vec2::new(12.5, 0.1), Vec2::new(-3.25, 1.7));
            let (flat, from) = map.region(&one_loop(vec![Seg2::Line { a, b }])).unwrap();
            let closed = |p: Vec2| Vec2::new(p.x, p.y * neutral);
            let [Seg2::Line { a: fa, b: fb }] = flat.outer.segs.as_slice() else { panic!("{flat:?}") };
            for (got, want) in [(fa, closed(a)), (fb, closed(b))] {
                assert_eq!((got.x.to_bits(), got.y.to_bits()), (want.x.to_bits(), want.y.to_bits()), "{inward}: {got:?} vs {want:?}");
            }
            assert_eq!(from, vec![vec![0]]);
        }
    }

    /// A cone's point lands within 4 ulp of its distance from the apex of the closed form:
    /// `s + h / tan α` from the apex, at the angle `y sin α`.
    #[test]
    fn a_cone_point_flattens_within_four_ulp_of_its_closed_form() {
        for half_angle in [0.1, 0.5, 1.2] {
            for inward in [false, true] {
                let map = Flatten::of(&Surface::Cone { half_angle, material_inward: inward }, &sheet()).unwrap();
                let h = if inward { -(1.0 - ROLL_K) * T } else { ROLL_K * T };
                for p in [Vec2::new(40.0, 0.0), Vec2::new(90.0, 5.5), Vec2::new(65.0, -2.0), Vec2::new(1234.5, 3.0)] {
                    let rho = p.x + h / f64::tan(half_angle);
                    let want = from_angle(p.y * f64::sin(half_angle)) * rho;
                    let got = map.point(p).unwrap();
                    let ulp = f64::from_bits(rho.to_bits() + 1) - rho;
                    let tol = 4.0 * ulp;
                    assert!((got.x - want.x).abs() <= tol && (got.y - want.y).abs() <= tol, "{half_angle} {inward} {p:?}: {got:?} vs {want:?}");
                }
            }
        }
    }

    /// A line across both of a cone's parameters flattens to the spiral it is, followed by cubics
    /// each proved within [`FOLLOW_TOL`] of it: each checked at nine points against the spiral
    /// at the same place along the line, read back from the cubic's ends' angles (the angle runs
    /// evenly along the line).
    #[test]
    fn a_slanted_line_on_a_cone_flattens_within_its_bound_of_the_spiral() {
        let half_angle = std::f64::consts::FRAC_PI_6;
        let map = Flatten::of(&Surface::Cone { half_angle, material_inward: false }, &sheet()).unwrap();
        let (a, b) = (Vec2::new(100.0, 0.0), Vec2::new(200.0, 1.0));
        let (sin, shift) = (f64::sin(half_angle), ROLL_K * T / f64::tan(half_angle));
        let spiral = |t: f64| {
            let p = a.lerp(b, t);
            from_angle(p.y * sin) * (p.x + shift)
        };
        let along = |q: Vec2| (q.y.atan2(q.x) / sin - a.y) / (b.y - a.y);
        let (flat, from) = map.region(&one_loop(vec![Seg2::Line { a, b }])).unwrap();
        let segs = &flat.outer.segs;
        assert!(segs.len() > 1 && segs.iter().all(|s| matches!(s, Seg2::Cubic { .. })), "{segs:?}");
        assert_eq!(from, vec![vec![0; segs.len()]]);
        for s in segs {
            let (t0, t1) = (along(s.start()), along(s.end()));
            for i in 0..=8 {
                let x = f64::from(i) / 8.0;
                let off = s.point_at(x).dist(spiral(t0 + (t1 - t0) * x));
                assert!(off <= FOLLOW_TOL, "{s:?} at {x}: {off}");
            }
        }
        let (Some(first), Some(last)) = (segs.first(), segs.last()) else { panic!() };
        assert!(first.start().dist(spiral(0.0)) <= FOLLOW_TOL && last.end().dist(spiral(1.0)) <= FOLLOW_TOL);
    }

    /// A cone's parameter direction flattens as the closed form's radial and tangential parts.
    #[test]
    fn a_cone_direction_flattens_as_its_closed_form() {
        let half_angle = 0.5;
        for inward in [false, true] {
            let map = Flatten::of(&Surface::Cone { half_angle, material_inward: inward }, &sheet()).unwrap();
            let h = if inward { -(1.0 - ROLL_K) * T } else { ROLL_K * T };
            let (sin, shift) = (f64::sin(half_angle), h / f64::tan(half_angle));
            for p in [Vec2::new(40.0, 0.5), Vec2::new(90.0, 5.5)] {
                for v in [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(0.6, 0.8)] {
                    let out = from_angle(p.y * sin);
                    let want = (out * v.x + out.perp() * ((p.x + shift) * sin * v.y)).normalized().unwrap();
                    let got = map.dir(p, v).unwrap().unwrap();
                    assert!((got.x - want.x).abs() <= 1e-14 && (got.y - want.y).abs() <= 1e-14, "{inward} {p:?} {v:?}: {got:?} vs {want:?}");
                }
            }
        }
    }

    /// A line on a cone 2·10¹⁰ mm out, no spans the kernel can prove within FOLLOW_TOL, is refused.
    #[test]
    fn a_spiral_no_proved_spans_follow_is_refused() {
        let map = Flatten::of(&Surface::Cone { half_angle: 1.0, material_inward: false }, &sheet()).unwrap();
        let (a, b, c) = (Vec2::new(1e10, 0.0), Vec2::new(2e10, 0.0), Vec2::new(2e10, 6.0));
        let r = one_loop(vec![Seg2::Line { a, b }, Seg2::Line { a: b, b: c }, Seg2::Line { a: c, b: a }]);
        assert_eq!(map.region(&r), Err(PanelRefusal::ConeSpiral));
    }

    /// An inward cone's region past its neutral apex is refused; one clear of it is laid flat.
    #[test]
    fn a_cone_region_past_its_neutral_apex_is_refused() {
        let map = Flatten::of(&Surface::Cone { half_angle: 0.5, material_inward: true }, &sheet()).unwrap();
        let rect = |s0: f64| {
            let q = [Vec2::new(s0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, 1.0), Vec2::new(s0, 1.0)];
            one_loop((0..4).map(|i| Seg2::Line { a: q[i], b: q[(i + 1) % 4] }).collect())
        };
        assert_eq!(map.region(&rect(0.5)), Err(PanelRefusal::ConeApex));
        assert!(map.region(&rect(5.0)).is_ok());
    }
}
