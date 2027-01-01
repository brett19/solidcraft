//! A sheet's outline whose sides are not all straight: which side of a line a curved one runs on,
//! a straight side moved beside one, and a slit taken out without touching one. The curve is read by
//! scx (`scx_planar::Segment`, enclosed piece by piece); the straight sides are moved by scx's own
//! `move_edge_onto_line`.

use std::collections::VecDeque;

use scx_num::interval::Ivl;
use scx_num::units::Resolution;
use scx_num::vector3d::{Point3, Vec3};
use scx_planar::Segment;
use solidcraft_values::Seg2;

use super::{EdgeMove, Frame, Line, MAX_CORNERS, Near, Result, ap, corners_of, fail, move_edge_onto_line, p3, v3};

/// A side of a sheet's outline that runs along a curve to the next corner, not straight to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvedSide {
    /// The side, by its first corner's index.
    pub side: usize,
    /// The curve from that corner to the next, in `frame`'s coordinates.
    pub curve: Seg2,
    /// The sheet's plane frame.
    pub frame: Frame,
}

/// A corner [`without_slits_beside`] keeps, and the curved side of the outline given that runs from
/// it to the next one, if one does.
pub type OutlineCorner = ([f64; 3], Option<usize>);

/// Where a stretch of a curve lies beside a line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Band {
    Above,
    /// Within the coincidence of it.
    On,
    Below,
}

/// A stretch of a curve in one [`Band`]: where along the line it starts and ends.
#[derive(Clone, Copy, Debug)]
pub(super) struct Stretch {
    pub(super) band: Band,
    pub(super) from: f64,
    pub(super) to: f64,
}

/// The most pieces [`CurvedSide::beside`] reads a curve in.
const MAX_PIECES: usize = 1 << 17;

/// A length read off a point of a curve's own plane: `at + x * u + y * v`.
struct Reading {
    at: f64,
    x: f64,
    y: f64,
}

impl Reading {
    /// How far along `way` from `from` the points of `frame` lie.
    fn of(frame: &Frame, from: Point3, way: Vec3) -> Self {
        Self { at: p3(frame.origin).distance_along(from, way), x: v3(frame.x).dot(way), y: v3(frame.y).dot(way) }
    }

    fn over(&self, u: Ivl, v: Ivl) -> Ivl {
        self.rate(u, v) + Ivl::from(self.at)
    }

    fn rate(&self, u: Ivl, v: Ivl) -> Ivl {
        u.times_point(self.x) + v.times_point(self.y)
    }
}

impl CurvedSide {
    fn segment(&self) -> Option<Segment> {
        Segment::from_loose(&crate::scx_values::to_loose_seg(&self.curve)?, Resolution::DEFAULT).ok()
    }

    /// The area between the curve and its chord, positive where the curve runs to the right of it
    /// seen from the frame's own side.
    pub(super) fn beyond_its_chord(&self) -> Option<f64> {
        let curve = self.segment()?;
        let (area, _) = scx_planar::loop_signed_area(&[curve, Segment::line(curve.end(), curve.start())]);
        area.is_finite().then_some(area)
    }

    /// The stretches of the curve, in the order it runs, beside the line through `origin` along the
    /// unit `along`, by its signed distance `across` it against `zone`. A piece whose enclosure lies
    /// in one band is in it whole; any other is halved until it is no longer than `zone` either way,
    /// where its two ends are read. `None` for a curve scx doesn't hold or one of too many pieces.
    pub(super) fn beside(&self, origin: Point3, along: Vec3, across: Vec3, zone: f64) -> Option<Vec<Stretch>> {
        let curve = self.segment()?;
        let points = curve.points();
        let (s, h) = (Reading::of(&self.frame, origin, along), Reading::of(&self.frame, origin, across));
        let place = |t: f64| {
            let p = points.point(t);
            [&s, &h].map(|r| r.at + r.x * p.x + r.y * p.y)
        };
        let band = |h: f64| {
            if h > zone {
                Band::Above
            } else if h < -zone {
                Band::Below
            } else {
                Band::On
            }
        };
        let mut out = Vec::new();
        let mut todo = vec![(0.0, 1.0)];
        let mut pieces = 0;
        while let Some((a, b)) = todo.pop() {
            pieces += 1;
            if pieces > MAX_PIECES {
                return None;
            }
            let (at, rate) = curve.enclose_over(a, b);
            let mid = 0.5 * (a + b);
            // From the middle by the rate as well: a piece beside the line it all but runs along is
            // then held far closer than its box.
            let (centre, _) = curve.enclose_over(mid, mid);
            let high = h.over(at.x, at.y);
            let high = high.narrowed(h.over(centre.x, centre.y) + h.rate(rate.x, rate.y) * (Ivl::new(a, b) - Ivl::from(mid)));
            let long = s.over(at.x, at.y);
            if !(high.is_finite() && long.is_finite()) {
                return None;
            }
            if band(high.lo) == band(high.hi) {
                out.push(Stretch { band: band(high.lo), from: place(a)[0], to: place(b)[0] });
            } else if (long.hi - long.lo).max(high.hi - high.lo) > zone && a < mid && mid < b {
                todo.push((mid, b));
                todo.push((a, mid));
            } else {
                out.extend([a, b].map(|t| {
                    let [s, h] = place(t);
                    Stretch { band: band(h), from: s, to: s }
                }));
            }
        }
        Some(out)
    }

    /// Whether the curve crosses the straight side from `a` to `b` in the plane of unit normal
    /// `normal`: it passes from more than `zone` one side of the side's line to more than `zone` the
    /// other, more than `zone` inside the side's two ends. Touching it, or meeting it at an end,
    /// crosses nothing. A curve that can't be followed is taken to cross.
    fn crosses(&self, (a, b): (Point3, Point3), normal: Vec3, zone: f64) -> bool {
        let Some((length, along)) = (b - a).length_and_unit().filter(|(l, _)| *l > zone) else { return false };
        let Some(run) = self.beside(a, *along, normal.cross(*along), zone) else { return true };
        // The side of the line the curve was last clearly on, and where it left it.
        let mut last: Option<(Band, f64)> = None;
        for s in run.iter().filter(|s| s.band != Band::On) {
            if last.is_some_and(|(band, left)| band != s.band && left.max(s.from) > zone && left.min(s.from) < length - zone) {
                return true;
            }
            last = Some((s.band, s.to));
        }
        false
    }
}

/// [`move_edge_onto_line`] for an outline with curved sides: `polygon` holds its corners, `curves`
/// the sides that do not run straight between them. Only a straight side between two straight ones is
/// moved ([`EdgeMove::Curved`]), and the moved sides are held against the curves themselves: one that
/// passes between a curve and its chord crosses nothing.
///
/// # Errors
/// As [`move_edge_onto_line`], and for a curved side past the corners.
pub fn move_side_onto_line(polygon: &[[f64; 3]], curves: &[CurvedSide], edge: usize, line: &Line, near: &Near) -> Result<EdgeMove> {
    let n = polygon.len();
    if curves.iter().any(|c| c.side >= n) {
        return Err(fail("a curved side past the corners"));
    }
    if curves.is_empty() || edge >= n {
        return move_edge_onto_line(polygon, edge, line, near);
    }
    let (before, after) = ((edge + n - 1) % n, (edge + 1) % n);
    let curved = |side: usize| curves.iter().any(|c| c.side == side);
    if let Some(side) = [edge, before, after].into_iter().find(|side| curved(*side)) {
        return Ok(EdgeMove::Curved { side });
    }
    // Everything but what it crosses is the kernel's answer: that one it reads on the chords.
    let moved = match move_edge_onto_line(polygon, edge, line, near)? {
        EdgeMove::Moved(moved) => moved,
        EdgeMove::Crosses { .. } => moved_ends(polygon, [before, edge, after], line)?,
        other => return Ok(other),
    };
    let corners = corners_of(&moved)?;
    let zone = near.coincidence().mm();
    let side = |k: usize| Some((*corners.get(k)?, *corners.get((k + 1) % n)?));
    let old = corners_of(polygon)?;
    let direction = v3(line.direction).length_and_unit().map(|(_, u)| *u);
    let beside = old.get(before).zip(old.get(edge)).and_then(|(p, a)| (*a - *p).length_and_unit()).map(|(_, u)| *u);
    let normal = beside.zip(direction).and_then(|(b, d)| b.cross(d).length_and_unit()).map(|(_, u)| *u);
    let normal = normal.ok_or_else(|| fail("a side beside the one moved doesn't cross the line"))?;
    for c in [before, edge, after] {
        let Some(mine) = side(c) else { continue };
        for j in (0..n).filter(|&j| j != c && (j + 1) % n != c && j != (c + 1) % n && !curved(j)) {
            if side(j).is_some_and(|other| apart(mine, other, normal, zone) && apart(other, mine, normal, zone)) {
                return Ok(EdgeMove::Crosses { side: j });
            }
        }
        if let Some(met) = curves.iter().find(|curve| curve.crosses(mine, normal, zone)) {
            return Ok(EdgeMove::Crosses { side: met.side });
        }
    }
    Ok(EdgeMove::Moved(moved))
}

/// Whether `t`'s ends lie more than `zone` either side of `s`'s line.
fn apart(s: (Point3, Point3), t: (Point3, Point3), normal: Vec3, zone: f64) -> bool {
    let Some((_, along)) = (s.1 - s.0).length_and_unit().filter(|(length, _)| *length > zone) else { return false };
    let across = normal.cross(*along);
    let (p, q) = (t.0.distance_along(s.0, across), t.1.distance_along(s.0, across));
    (p > zone && q < -zone) || (p < -zone && q > zone)
}

/// `polygon` with the side between `edge` and `after` moved onto `line`, as the kernel moves it
/// where nothing is in its way: asked of the four corners the move has to do with, two at a time.
fn moved_ends(polygon: &[[f64; 3]], [before, edge, after]: [usize; 3], line: &Line) -> Result<Vec<[f64; 3]>> {
    let corners = corners_of(polygon)?;
    let n = corners.len();
    let (at, unit) = (p3(line.point), v3(line.direction).length_and_unit().ok_or_else(|| fail("the line's direction has zero length"))?.1);
    let mut moved = polygon.to_vec();
    for (corner, far) in [(edge, before), (after, (after + 1) % n)] {
        let (Some(from), Some(c)) = (corners.get(far), corners.get(corner)) else { return Err(fail("an edge past the corners")) };
        // Where the side's line comes to the target, by how far its two ends lie from that.
        let off = |p: Point3| (p - at) - *unit * (p - at).dot(*unit);
        let (first, second) = (off(*from), off(*c));
        let fall = first - second;
        let share = first.dot(fall) / fall.dot(fall);
        let new = from.lerp(*c, share);
        if !new.is_finite() {
            return Err(fail("a side beside the one moved doesn't cross the line"));
        }
        if let Some(slot) = moved.get_mut(corner) {
            *slot = ap(new);
        }
    }
    Ok(moved)
}

/// A corner kept so far.
#[derive(Clone, Copy)]
struct Kept {
    at: Point3,
    given: usize,
    /// Whether a slit opened here: a tip beside it was left out.
    opened: bool,
    /// The curved side that leaves it.
    curve: Option<usize>,
}

/// [`super::without_slits`] for an outline whose sides `curves` (each by its first corner's index)
/// are curved: only straight sides make a slit, and every curved side is kept, from the corner it
/// started at. An outline with a curved side may have two corners left.
///
/// scx's `outline_region` takes corners and straight sides only, so the tips are left out here, one
/// by one, by the same rule; an outline with no curved side goes to scx.
///
/// # Errors
/// As [`super::without_slits`], and for a curved side past the corners.
pub fn without_slits_beside(polygon: &[[f64; 3]], curves: &[usize]) -> Result<Option<Vec<OutlineCorner>>> {
    if curves.is_empty() {
        return Ok(super::without_slits(polygon)?.map(|corners| corners.into_iter().map(|c| (c, None)).collect()));
    }
    // Two corners are an outline here (a half disc), with no slit to take out.
    if polygon.len() == 2 {
        return Ok(None);
    }
    if polygon.len() > MAX_CORNERS {
        return Err(fail("a polygon has three or more corners, and not too many"));
    }
    if curves.iter().any(|c| *c >= polygon.len()) {
        return Err(fail("a curved side past the corners"));
    }
    let corners = corners_of(polygon)?;
    let zone = Resolution::DEFAULT.zone().mm();
    let mut is_curved = vec![false; corners.len()];
    for c in curves {
        if let Some(slot) = is_curved.get_mut(*c) {
            *slot = true;
        }
    }
    let mut found = false;
    let mut kept: VecDeque<Kept> = VecDeque::new();
    // A corner goes in once and out at most once.
    for (given, at) in corners.iter().copied().enumerate() {
        let curve = is_curved.get(given).copied().unwrap_or(false).then_some(given);
        let mut next = Kept { at, given, opened: false, curve };
        while let Some(b) = kept.back().copied() {
            if b.curve.is_none() && at.closer_than(zone, b.at) {
                break;
            }
            if !kept.iter().rev().nth(1).is_some_and(|a| turns_back(a, &b, at, zone)) {
                break;
            }
            kept.pop_back();
            if let Some(b) = kept.back_mut() {
                b.opened = true;
            }
            (found, next.opened) = (true, true);
        }
        match kept.back_mut() {
            // One corner: the side that leaves this one leaves the one kept in its place.
            Some(b) if b.curve.is_none() && at.closer_than(zone, b.at) => b.curve = curve,
            _ => kept.push_back(next),
        }
    }
    // Where the outline closes: its last corner, then its first.
    while kept.len() >= 3 {
        let at = |k: usize| kept.get(k).copied();
        let (Some(first), Some(second), Some(last), Some(before)) = (at(0), at(1), at(kept.len() - 1), at(kept.len() - 2)) else { break };
        if last.curve.is_none() && last.at.closer_than(zone, first.at) {
            kept.pop_back();
            if let Some(corner) = kept.front_mut() {
                corner.opened |= last.opened;
            }
            continue;
        }
        if turns_back(&before, &last, first.at, zone) {
            kept.pop_back();
        } else if turns_back(&last, &first, second.at, zone) {
            kept.pop_front();
        } else {
            break;
        }
        found = true;
        if let Some(corner) = kept.front_mut() {
            corner.opened = true;
        }
        if let Some(corner) = kept.back_mut() {
            corner.opened = true;
        }
    }
    let n = kept.len();
    let straight_through = |i: usize| {
        let (Some(a), Some(b), Some(c)) = (kept.get((i + n - 1) % n), kept.get(i), kept.get((i + 1) % n)) else { return false };
        b.opened && in_line(a, b, c.at, zone) == Some(false)
    };
    let whole: Vec<OutlineCorner> =
        (0..n).filter(|i| !straight_through(*i)).filter_map(|i| kept.get(i)).filter_map(|k| Some((*polygon.get(k.given)?, k.curve))).collect();
    let fewest = if whole.iter().any(|(_, curve)| curve.is_some()) { 2 } else { 3 };
    Ok((found && whole.len() >= fewest).then_some(whole))
}

/// Whether `a`, `b` and `c` lie on one line, and then whether the outline turns straight back at `b`;
/// not asked where a side between them is curved.
fn in_line(a: &Kept, b: &Kept, c: Point3, zone: f64) -> Option<bool> {
    if a.curve.is_some() || b.curve.is_some() {
        return None;
    }
    let ((la, ua), (lc, uc)) = ((a.at - b.at).length_and_unit()?, (c - b.at).length_and_unit()?);
    let (sine, shorter) = (ua.cross(*uc).length(), la.min(lc));
    (sine <= scx_num::fmath::sin(scx_num::consts::PARALLEL_ANGLE_RAD) && sine * shorter <= zone).then(|| ua.dot(*uc) > 0.0)
}

fn turns_back(a: &Kept, b: &Kept, c: Point3, zone: f64) -> bool {
    in_line(a, b, c, zone) == Some(true)
}

#[cfg(test)]
mod tests {
    use super::super::{JointLine, Meeting, OutwardPlane, SheetOnPlane, WallsMeet, joint_lines, near};
    use super::*;
    use solidcraft_values::Vec2;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn round(side: usize, (x, y): (f64, f64), radius: f64, start: f64, sweep: f64) -> CurvedSide {
        CurvedSide {
            side,
            curve: Seg2::Arc { center: Vec2::new(x, y), radius, start, sweep },
            frame: Frame { origin: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0] },
        }
    }

    fn flat<const N: usize>(corners: [[f64; 2]; N]) -> [[f64; 3]; N] {
        corners.map(|[x, y]| [x, y, 0.0])
    }

    fn level(y: f64) -> Line {
        Line { point: [0.0, y, 0.0], direction: [1.0, 0.0, 0.0] }
    }

    /// A 40 x 20 sheet whose two top corners are rounded with radius 5, sides 2 and 4.
    fn rounded_plate() -> ([[f64; 3]; 6], [CurvedSide; 2]) {
        let corners = flat([[0.0, 0.0], [40.0, 0.0], [40.0, 15.0], [35.0, 20.0], [5.0, 20.0], [0.0, 15.0]]);
        (corners, [round(2, (35.0, 15.0), 5.0, 0.0, FRAC_PI_2), round(4, (5.0, 15.0), 5.0, FRAC_PI_2, FRAC_PI_2)])
    }

    /// The bottom onto y = -2: its corners slide down x = 0 and x = 40 and the others stay. The top
    /// lies between two rounds and the left side beside one: not moved, the round named.
    #[test]
    fn a_straight_side_between_straight_ones_moves_and_the_rounds_stay() {
        let near = near(1e-5, 1e2).unwrap();
        let (sheet, rounds) = rounded_plate();
        let Ok(EdgeMove::Moved(got)) = move_side_onto_line(&sheet, &rounds, 0, &level(-2.0), &near) else { panic!("not moved") };
        for (got, want) in got.iter().zip([[0.0, -2.0, 0.0], [40.0, -2.0, 0.0]]) {
            assert!(p3(*got).distance(p3(want)) < 1e-12, "{got:?}");
        }
        assert_eq!(got[2..], sheet[2..]);
        assert_eq!(move_side_onto_line(&sheet, &rounds, 3, &level(25.0), &near), Ok(EdgeMove::Curved { side: 2 }));
        let upright = Line { point: [-1.0, 0.0, 0.0], direction: [0.0, 1.0, 0.0] };
        assert_eq!(move_side_onto_line(&sheet, &rounds, 5, &upright, &near), Ok(EdgeMove::Curved { side: 4 }));
        assert!(move_side_onto_line(&sheet, &[round(6, (0.0, 0.0), 1.0, 0.0, 1.0)], 0, &level(-2.0), &near).is_err());
    }

    /// A 20 x 10 sheet whose top dips by the half circle of radius 4 about (10, 10), down to y = 6.
    /// The bottom moved up to y = 5 clears the dip, to 6 only touches it, and to 7 crosses it though
    /// never its chord. The same half circle bulging up over a notch: the notch's end moved to y = 12
    /// passes the chord y = 10 and stays below the curve's 14; to 15 it passes the curve.
    #[test]
    fn a_moved_side_is_held_against_the_curve_and_not_its_chord() {
        let near = near(1e-5, 1e2).unwrap();
        let dipped = flat([[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [14.0, 10.0], [6.0, 10.0], [0.0, 10.0]]);
        let dip = [round(3, (10.0, 10.0), 4.0, 0.0, -PI)];
        let to = |y: f64| move_side_onto_line(&dipped, &dip, 0, &level(y), &near).unwrap();
        assert!(matches!(to(5.0), EdgeMove::Moved(_)));
        assert!(matches!(to(6.0), EdgeMove::Moved(_)));
        assert_eq!(to(7.0), EdgeMove::Crosses { side: 3 });
        let notched =
            flat([[0.0, 0.0], [9.0, 0.0], [9.0, 9.0], [11.0, 9.0], [11.0, 0.0], [20.0, 0.0], [20.0, 10.0], [14.0, 10.0], [6.0, 10.0], [0.0, 10.0]]);
        let bulge = [round(7, (10.0, 10.0), 4.0, 0.0, PI)];
        let to = |y: f64| move_side_onto_line(&notched, &bulge, 2, &level(y), &near).unwrap();
        let EdgeMove::Moved(past_the_chord) = to(12.0) else { panic!("not moved") };
        for (k, want) in [(2, [9.0, 12.0, 0.0]), (3, [11.0, 12.0, 0.0])] {
            assert!(p3(past_the_chord[k]).distance(p3(want)) < 1e-9, "{past_the_chord:?}");
        }
        assert_eq!(to(15.0), EdgeMove::Crosses { side: 7 });
    }

    /// The rounded plate with a slit from (20, 0) up to (20, 10): without it, its six corners, each
    /// round leaving the corner it did, whichever corner the outline starts at.
    #[test]
    fn a_slit_beside_rounded_corners_is_left_out_and_the_rounds_kept() {
        let (plate, _) = rounded_plate();
        let run = flat([[20.0, 0.0], [20.0, 10.0], [20.0, 0.0]]);
        let slit = [&plate[..1], &run[..], &plate[1..]].concat();
        assert_eq!(without_slits_beside(&plate, &[2, 4]), Ok(None));
        for start in 0..slit.len() {
            let mut turned = slit.clone();
            turned.rotate_left(start);
            let n = slit.len();
            let rounds = [5, 7].map(|side: usize| (side + n - start) % n);
            let got = without_slits_beside(&turned, &rounds).unwrap().unwrap();
            assert_eq!(got.len(), 6, "{start}: {got:?}");
            for (corner, leaves) in [(plate[2], rounds[0]), (plate[4], rounds[1])] {
                assert!(got.contains(&(corner, Some(leaves))), "{start}: {got:?}");
            }
            assert_eq!(got.iter().filter(|(_, curve)| curve.is_some()).count(), 2);
        }
    }

    /// An upright rib 8 tall on the line through `y`, from `from` to `to`, read on that line against
    /// `floor`, which faces `up`.
    fn joint(floor: &[[f64; 3]], curves: &[CurvedSide], up: f64, (y, from, to): (f64, f64, f64)) -> Vec<JointLine> {
        let rib = vec![[from, y, 0.0], [to, y, 0.0], [to, y, 8.0], [from, y, 8.0]];
        let sheets = [
            SheetOnPlane { corners: floor.to_vec(), curves: curves.to_vec(), plane: OutwardPlane { point: [0.0; 3], outward: [0.0, 0.0, up] } },
            SheetOnPlane { corners: rib, curves: vec![], plane: OutwardPlane { point: [0.0, y, 0.0], outward: [0.0, 1.0, 0.0] } },
        ];
        joint_lines(&sheets, &[Meeting { line: level(y), sheets: vec![0, 1] }], &near(1e-5, 1e2).unwrap()).unwrap()
    }

    fn is_tee(got: &[JointLine], y: f64, from: f64, to: f64) {
        assert_eq!(got.len(), 1, "{y}: {got:?}");
        assert_eq!(got[0].meet, WallsMeet::Tee, "{y}");
        for (end, x) in got[0].ends.iter().zip([from, to]) {
            assert!(p3(*end).distance(p3([x, y, 0.0])) < 1e-4, "{y}: {got:?}");
        }
    }

    /// A floor 10 wide about y = 0 from x = 0 to 10 with a half round end of radius 5 about (10, 0):
    /// a rib across it meets it to the round's end, x = 10 + sqrt(25 - y^2), past the chord at 10.
    /// At y = 4.99 the round meets the line at a slope of 1 in 16.
    #[test]
    fn a_floor_with_a_round_end_is_read_on_a_joint_line_as_far_as_its_curve() {
        let floor = flat([[0.0, -5.0], [10.0, -5.0], [10.0, 5.0], [0.0, 5.0]]);
        let end = [round(1, (10.0, 0.0), 5.0, -FRAC_PI_2, PI)];
        for y in [0.0, 3.0, 4.99] {
            let to = 10.0 + scx_num::vector3d::sqrt(25.0 - y * y);
            is_tee(&joint(&floor, &end, 1.0, (y, 0.0, 15.0)), y, 0.0, to);
        }
    }

    /// A floor whose edge on y = 0 from x = 0 to 10 runs on into a round of radius 5 that touches the
    /// line at 10 and turns away from it: the floor lies on both sides of the line from there to 20,
    /// whichever way it faces.
    #[test]
    fn a_round_that_touches_a_joint_line_leaves_it_where_it_touches() {
        let floor = flat([[0.0, 0.0], [10.0, 0.0], [15.0, -5.0], [15.0, -10.0], [20.0, -10.0], [20.0, 10.0], [0.0, 10.0]]);
        let bend = [round(1, (10.0, -5.0), 5.0, FRAC_PI_2, -FRAC_PI_2)];
        for up in [1.0, -1.0] {
            is_tee(&joint(&floor, &bend, up, (0.0, 10.0, 20.0)), 0.0, 10.0, 20.0);
        }
    }
}
