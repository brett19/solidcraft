//! The router's hatching, as `solidcraft_kernel::hatch`: line families clipped to a region into
//! marks, and a pen dot (`scx_drawing::line_family`). The families, marks and refusals are
//! scx's.

use scx_drawing::line_family::{Cap, Caps};
use scx_num::budget::Budget;
use scx_num::units::Resolution;
use scx_num::vector2d::Point2;
use solidcraft_math::loop_lines::loop_circle;
use solidcraft_math::prelude::*;
use solidcraft_math::strokes_past_circles::{stroke_in_circle, stroke_past_circles};
use solidcraft_values::{Loop2, Region2, Vec2};

pub use scx_drawing::line_family::{Dash, HatchError, LineFamily, LineFamilyError, MAX_ANGLE, MAX_DASHES, MAX_FAMILIES, MAX_LENGTH, Mark};

/// Each family's lines clipped, in turn, to `region` under one work budget, or refused without
/// partial geometry.
///
/// scx takes a boundary of straight sides, or a circle with at most one round hole about its own centre.
/// A region with other round holes (a plate's bores, a ring whose hole is off its centre) is clipped
/// without them, and what lies inside each is taken out of the strokes and dots ([`past_holes`]): the
/// strokes end on the circles themselves, and dashes go on behind a hole as if the line went through it.
///
/// It doesn't decide a slanting line that touches a round outline (one 10 from the centre of a circle of
/// radius 10). There the lines are clipped to a square round the circle, and what lies inside the circle is
/// kept ([`inside_outline`]): the line that touches it leaves nothing.
///
/// # Errors
/// The kernel's refusal: too many families, a boundary it does not take, arithmetic it cannot
/// settle, or the work budget spent. A region scx cannot build reads as
/// [`HatchError::Undecided`].
pub fn clip_line_family(families: &[LineFamily], region: &Region2) -> Result<Vec<Mark>, HatchError> {
    // (the whole region's check: a hole that crosses or touches the outline or another hole is refused)
    let whole = super::planar::checked_region(region).map_err(|_| HatchError::Undecided)?;
    let outline = loop_circle(&region.outer);
    let refused = match clip(families, &whole) {
        Err(e @ (HatchError::Boundary { .. } | HatchError::EccentricHole)) => e,
        Err(HatchError::Undecided) if outline.is_some() => HatchError::Undecided,
        done => return done,
    };
    let (mut round, mut holes) = (Vec::new(), Vec::new());
    for hole in &region.holes {
        match loop_circle(hole) {
            Some(circle) => round.push(circle),
            None => holes.push(hole.clone()),
        }
    }
    if round.is_empty() && refused != HatchError::Undecided {
        return Err(refused);
    }
    let disk = outline.filter(|_| holes.is_empty());
    let rest = super::planar::checked_region(&Region2 { outer: region.outer.clone(), holes }).map_err(|_| HatchError::Undecided)?;
    let marks = match (clip(families, &rest), disk) {
        (Err(HatchError::Undecided), Some(circle)) => inside_outline(families, circle)?,
        (done, _) => done?,
    };
    past_holes(&marks, &round)
}

/// The lines of `families` inside the circle of a centre and a radius, out of those in a square round it.
fn inside_outline(families: &[LineFamily], (centre, radius): (Vec2, f64)) -> Result<Vec<Mark>, HatchError> {
    let half = radius * 1.3;
    let corner = |x: f64, y: f64| Vec2::new(centre.x + x * half, centre.y + y * half);
    let square = Loop2::polygon(&[corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)]);
    let square = super::planar::checked_region(&Region2 { outer: square, holes: Vec::new() }).map_err(|_| HatchError::Undecided)?;
    let stop = crate::scx::call_stop();
    let point = |p: Vec2| Point2::new(p.x, p.y);
    let mut inside = Vec::new();
    for mark in clip(families, &square)? {
        stop.check().map_err(|_| HatchError::Stopped)?;
        match mark {
            Mark::Line { a, b } => {
                let kept = stroke_in_circle(Vec2::new(a.x, a.y), Vec2::new(b.x, b.y), centre, radius);
                inside.extend(kept.map(|[a, b]| Mark::Line { a: point(a), b: point(b) }));
            }
            Mark::Dot { at } => {
                if radius - Vec2::new(at.x, at.y).dist(centre) > solidcraft_math::EPS {
                    inside.push(mark);
                }
            }
        }
    }
    Ok(inside)
}

/// scx's own clip of `families` to `region`.
fn clip(families: &[LineFamily], region: &scx_planar::Region) -> Result<Vec<Mark>, HatchError> {
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(scx_drawing::line_family::PIN_WORK);
    scx_drawing::line_family::clip(families, region, &Caps::default(), &mut budget, &stop)
}

/// `marks` without what lies inside the circles `holes`, in their order, at most as many as scx gives.
fn past_holes(marks: &[Mark], holes: &[(Vec2, f64)]) -> Result<Vec<Mark>, HatchError> {
    let most = Caps::default().marks;
    let stop = crate::scx::call_stop();
    let point = |p: Vec2| Point2::new(p.x, p.y);
    let mut left = Vec::with_capacity(marks.len());
    for mark in marks {
        stop.check().map_err(|_| HatchError::Stopped)?;
        match *mark {
            Mark::Line { a, b } => {
                let pieces = stroke_past_circles(Vec2::new(a.x, a.y), Vec2::new(b.x, b.y), holes);
                left.extend(pieces.into_iter().map(|[a, b]| Mark::Line { a: point(a), b: point(b) }));
            }
            Mark::Dot { at } => {
                let dot = Vec2::new(at.x, at.y);
                if holes.iter().all(|(centre, radius)| dot.dist(*centre) >= *radius) {
                    left.push(*mark);
                }
            }
        }
        if left.len() > most {
            return Err(HatchError::Cap(Cap::Marks));
        }
    }
    Ok(left)
}

/// The filled disk of a dot drawn by a pen `width` across, centred at `at`; `None` for a width
/// that makes no disk there (not positive and finite, or too small to move `at`'s coordinates,
/// as the pin's `dot_region`).
///
/// A dot is ink on paper, not model geometry: a pen finer than the model's resolution (a dot of
/// 0.00001 mm for a writer's 1e6 steps/mm grid) is still a disk. So the disk is held at a
/// resolution of [`DOT_RESOLUTION_SHARE`] of its radius when that is finer than the default;
/// whether a paper writer's grid keeps it is the caller's check (the engine's `fill::dot_item`).
#[must_use]
pub fn dot_region(at: Vec2, width: f64) -> Option<Region2> {
    let radius = width * 0.5;
    let res = scx_num::units::Length::from_mm(radius * DOT_RESOLUTION_SHARE);
    let res = Resolution::new(res).filter(|r| r.zone() < Resolution::DEFAULT.zone()).unwrap_or(Resolution::DEFAULT);
    let disk = scx_drawing::line_family::dot_region(super::planar::pt(at), width, res)?;
    super::planar::region2_of(&disk)
}

/// The share of a dot's radius its disk is held at when the model's resolution is coarser: well
/// inside the radius, so the circle is not degenerate at it (scx's `Region::new` wants a radius
/// above the resolution).
const DOT_RESOLUTION_SHARE: f64 = 1.0 / 64.0;

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Loop2;

    #[test]
    fn hatching_clips_and_dots() {
        let p = Vec2::new;
        let square = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)]), holes: Vec::new() };
        let family = LineFamily::new(0.5, scx_num::vector2d::Point2::new(0.0, 0.0), 0.0, 1.5, &[]).unwrap();
        let marks = clip_line_family(&[family], &square).unwrap();
        assert!(!marks.is_empty());
        assert!(dot_region(p(1.0, 2.0), 0.5).is_some());
        assert!(dot_region(p(1.0, 2.0), 0.0).is_none());
        // A pen finer than the model's resolution still draws its disk, of its own radius.
        let fine = dot_region(p(1.0, 2.0), 1e-5).unwrap();
        assert!(fine.outer.segs.iter().all(|s| matches!(s, solidcraft_values::Seg2::Arc { radius, .. } if (*radius - 5e-6).abs() < 1e-18)));
        // Too small to move the centre's coordinates: no disk, as the pin.
        assert!(dot_region(p(99_900.0, 99_900.0), 1e-11).is_none());
    }

    /// A plate 60 x 40 with round holes, each its centre and radius.
    fn plate(holes: &[(f64, f64, f64)]) -> Region2 {
        let p = Vec2::new;
        let holes = holes.iter().map(|&(x, y, r)| Loop2::circle(p(x, y), r).reversed()).collect();
        Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(60.0, 0.0), p(60.0, 40.0), p(0.0, 40.0)]), holes }
    }

    fn family(angle: f64, origin: [f64; 2], spacing: f64, dashes: &[f64]) -> LineFamily {
        let dashes: Vec<Dash> = dashes.iter().map(|&d| Dash::from_signed(d)).collect();
        LineFamily::new(angle, Point2::new(origin[0], origin[1]), 0.0, spacing, &dashes).unwrap()
    }

    /// The strokes of `marks`, and its dots.
    fn read(marks: &[Mark]) -> (Vec<[Vec2; 2]>, Vec<Vec2>) {
        let (mut strokes, mut dots) = (Vec::new(), Vec::new());
        for m in marks {
            match *m {
                Mark::Line { a, b } => strokes.push([Vec2::new(a.x, a.y), Vec2::new(b.x, b.y)]),
                Mark::Dot { at } => dots.push(Vec2::new(at.x, at.y)),
            }
        }
        (strokes, dots)
    }

    fn inked(marks: &[Mark]) -> f64 {
        read(marks).0.iter().map(|[a, b]| a.dist(*b)).sum()
    }

    /// How much of a line lies inside a circle whose centre is `off` it.
    fn chord(radius: f64, off: f64) -> f64 {
        if off.abs() < radius { 2.0 * (radius * radius - off * off).sqrt() } else { 0.0 }
    }

    /// The plate hatched level at 2.5, 7.5, ... 37.5, less the chord of every line in every round hole: one
    /// hole, two, each crossed by upright lines too, and a rectangular hole beside a round one. A ring whose
    /// hole is off its centre. The strokes end on the circles.
    #[test]
    fn a_hatch_runs_up_to_round_holes_wherever_they_are() {
        let level = family(0.0, [0.0, 2.5], 5.0, &[]);
        let upright = family(std::f64::consts::FRAC_PI_2, [2.5, 0.0], 5.0, &[]);
        let at = |n: i32| (0..n).map(|k| 2.5 + 5.0 * f64::from(k));
        for holes in [vec![(30.0, 20.0, 10.0)], vec![(15.0, 20.0, 6.0), (44.0, 13.0, 9.0)]] {
            let region = plate(&holes);
            let along: f64 = at(8).map(|y| 60.0 - holes.iter().map(|h| chord(h.2, y - h.1)).sum::<f64>()).sum();
            let up: f64 = at(12).map(|x| 40.0 - holes.iter().map(|h| chord(h.2, x - h.0)).sum::<f64>()).sum();
            let marks = clip_line_family(std::slice::from_ref(&level), &region).unwrap();
            assert!((inked(&marks) - along).abs() < 1e-9, "{holes:?}: {} of {along}", inked(&marks));
            for end in read(&marks).0.into_iter().flatten() {
                let on_circle = holes.iter().any(|h| (end.dist(Vec2::new(h.0, h.1)) - h.2).abs() < 1e-9);
                assert!(on_circle || end.x.abs() < 1e-9 || (end.x - 60.0).abs() < 1e-9, "{holes:?}: a stroke ends at {end:?}");
            }
            let crossed = inked(&clip_line_family(&[level.clone(), upright.clone()], &region).unwrap());
            assert!((crossed - along - up).abs() < 1e-9, "{holes:?}, crossed: {crossed} of {}", along + up);
        }
        let p = Vec2::new;
        let mut both = plate(&[(15.0, 20.0, 6.0)]);
        both.holes.push(Loop2::polygon(&[p(40.0, 10.0), p(40.0, 30.0), p(50.0, 30.0), p(50.0, 10.0)]));
        let want: f64 = at(8).map(|y| 60.0 - chord(6.0, y - 20.0) - if (10.0..30.0).contains(&y) { 10.0 } else { 0.0 }).sum();
        let got = inked(&clip_line_family(&[level], &both).unwrap());
        assert!((got - want).abs() < 1e-9, "beside a rectangular hole: {got} of {want}");

        let ring = Region2 { outer: Loop2::circle(Vec2::ZERO, 10.0), holes: vec![Loop2::circle(p(3.0, 0.5), 4.0).reversed()] };
        let want: f64 = (-5..5).map(|k| 2.0 * f64::from(k) + 1.0).map(|y| chord(10.0, y) - chord(4.0, y - 0.5)).sum();
        let got = inked(&clip_line_family(&[family(0.0, [0.0, 1.0], 2.0, &[])], &ring).unwrap());
        assert!((got - want).abs() < 1e-9, "a ring whose hole is off its centre: {got} of {want}");
    }

    /// Lines at 45 degrees, 2.5 apart through the centre of a circle of radius 10: the two at 10 touch it, and
    /// the seven between them are chords. In a disk, in rings about its centre and a hair off it, and in dots
    /// and dashes, whose ink in the disk is what a wider square has of them inside the circle.
    #[test]
    fn slanting_lines_that_touch_a_round_outline_are_hatched() {
        let angle = std::f64::consts::FRAC_PI_4;
        let sin = std::f64::consts::FRAC_1_SQRT_2;
        let lines = [family(angle, [0.0, 0.0], 2.5, &[])];
        let at = || (-3..=3).map(|k| 2.5 * f64::from(k));
        let disk = |holes: &[(f64, f64)]| Region2 {
            outer: Loop2::circle(Vec2::ZERO, 10.0),
            holes: holes.iter().map(|&(off, radius)| Loop2::circle(Vec2::new(off, 0.0), radius).reversed()).collect(),
        };
        // a line d to the left of the centre passes the centre of a hole (off, 0) at d + off sin 45
        for hole in [None, Some((0.0, 8.0)), Some((0.005, 9.98)), Some((0.02, 9.95))] {
            let want: f64 = at().map(|d| chord(10.0, d) - hole.map_or(0.0, |(off, radius)| chord(radius, d + off * sin))).sum();
            let marks = clip_line_family(&lines, &disk(hole.as_slice())).unwrap();
            assert!((inked(&marks) - want).abs() < 1e-9, "{hole:?}: {} of {want}", inked(&marks));
            assert_eq!(marks.len(), if hole.is_some() { 14 } else { 7 }, "{hole:?}");
        }
        // dots 1 apart along each line from the foot of the centre on it
        let (strokes, dots) = read(&clip_line_family(&[family(angle, [0.0, 0.0], 2.5, &[0.0, -1.0])], &disk(&[])).unwrap());
        let want: usize = at().map(|d| (-9..=9).filter(|k| d * d + f64::from(k * k) < 100.0).count()).sum();
        assert!(strokes.is_empty() && dots.len() == want, "{} dots of {want}", dots.len());
    }

    /// A hole of radius 7.5 about (30, 20) is touched by the lines at 12.5 and 27.5: they stay whole. A hole
    /// that touches or crosses the outline makes no region, and the hatch is refused.
    #[test]
    fn a_line_that_touches_a_round_hole_stays_whole() {
        let level = [family(0.0, [0.0, 2.5], 5.0, &[])];
        let (strokes, _) = read(&clip_line_family(&level, &plate(&[(30.0, 20.0, 7.5)])).unwrap());
        // eight lines, of which two go through the hole
        assert_eq!(strokes.len(), 10, "{strokes:?}");
        for y in [12.5, 27.5] {
            let there: Vec<_> = strokes.iter().filter(|s| (s[0].y - y).abs() < 1e-9).collect();
            assert!(there.len() == 1 && (there[0][0].dist(there[0][1]) - 60.0).abs() < 1e-9, "at {y}: {there:?}");
        }
        for x in [7.5, 5.0] {
            let refused = clip_line_family(&level, &plate(&[(x, 20.0, 7.5)]));
            assert!(matches!(refused, Err(HatchError::Undecided)), "its centre {x} from the side: {refused:?}");
        }
    }

    /// Dashes of 3 and gaps of 2 from x = 1 along y = 20, past a hole from 23 to 37: they go on behind it where
    /// they would be without it. Dots every 2 from x = 1, past a hole from 23.5 to 36.5: the six inside go.
    #[test]
    fn dashes_and_dots_go_on_behind_a_round_hole_in_step() {
        let on_line = |dashes: &[f64], radius: f64| {
            read(&clip_line_family(&[family(0.0, [1.0, 20.0], 100.0, dashes)], &plate(&[(30.0, 20.0, radius)])).unwrap())
        };
        let (mut strokes, dots) = on_line(&[3.0, -2.0], 7.0);
        strokes.sort_by(|a, b| a[0].x.total_cmp(&b[0].x));
        let want = [(1., 4.), (6., 9.), (11., 14.), (16., 19.), (21., 23.), (37., 39.), (41., 44.), (46., 49.), (51., 54.), (56., 59.)];
        assert!(dots.is_empty() && strokes.len() == want.len(), "{strokes:?}, {dots:?}");
        for (got, want) in strokes.iter().zip(want) {
            assert!((got[0].x - want.0).abs() < 1e-9 && (got[1].x - want.1).abs() < 1e-9, "{got:?}, by hand {want:?}");
        }
        let (strokes, dots) = on_line(&[0.0, -2.0], 6.5);
        assert!(strokes.is_empty() && dots.len() == 24 && dots.iter().all(|d| (d.x - 30.0).abs() > 6.5), "{dots:?}");
    }

    /// 500 holes of radius 3, 10 apart, in a plate 210 x 260 with level lines 2.5 apart: each of the 25 rows
    /// of 20 holes is crossed by the two lines 1.25 beside its middle.
    #[test]
    fn five_hundred_round_holes_are_hatched_exactly() {
        let p = Vec2::new;
        let holes = (0..500).map(|k| Loop2::circle(p(10.0 + 10.0 * f64::from(k % 20), 10.0 + 10.0 * f64::from(k / 20)), 3.0).reversed()).collect();
        let sheet = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(210.0, 0.0), p(210.0, 260.0), p(0.0, 260.0)]), holes };
        let started = std::time::Instant::now();
        let marks = clip_line_family(&[family(0.0, [0.0, 1.25], 2.5, &[])], &sheet).unwrap();
        let took = started.elapsed();
        println!("500 round holes hatched in {took:?}");
        let want = 104.0 * 210.0 - 50.0 * 20.0 * chord(3.0, 1.25);
        assert!((inked(&marks) - want).abs() < 1e-6, "{} of {want}", inked(&marks));
        assert_eq!(marks.len(), 104 + 50 * 20);
        assert!(took.as_secs_f64() < 5.0, "took {took:?}");
    }

    /// What scx takes itself comes out as scx gives it: no hole, a hole of straight sides, a ring about its
    /// own centre.
    #[test]
    fn a_region_scx_hatches_is_left_to_it() {
        let p = Vec2::new;
        let mut framed = plate(&[]);
        framed.holes.push(Loop2::polygon(&[p(20.0, 10.0), p(20.0, 30.0), p(40.0, 30.0), p(40.0, 10.0)]));
        let ring = Region2 { outer: Loop2::circle(p(5.0, 5.0), 10.0), holes: vec![Loop2::circle(p(5.0, 5.0), 4.0).reversed()] };
        let families = [family(0.7, [0.3, 0.1], 1.7, &[]), family(2.1, [0.3, 0.1], 2.3, &[3.0, -1.0, 0.0, -1.0])];
        for region in [plate(&[]), framed, ring] {
            let own = clip(&families, &super::super::planar::checked_region(&region).unwrap()).unwrap();
            assert!(!own.is_empty() && clip_line_family(&families, &region).unwrap() == own);
        }
    }
}
