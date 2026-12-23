//! The router's joint plates, as `solidcraft_kernel::frames`: a plate's outline round the members
//! at a joint, and what is asked of it, scx-frames' (`scx_frames::joint_plate`) in SolidCraft's
//! points and loops, and the places a wall behind an end plate is asked about, scx-frames'
//! `end_plate`. The rule values are the caller's.

use std::ops::Range;

use scx_frames::end_plate::{EndPlate, PlateHole};
use scx_frames::joint_plate as scx;
use scx_num::budget::{Budget, Stop};
use scx_num::extent2d::Extent2d;
use scx_num::units::{Length, Resolution};
use scx_num::vector2d::Point2;
use solidcraft_geom::prelude::*;
use solidcraft_values::{Loop2, Seg2, Vec2};

use super::planar::{loose_loop, pt, seg2_of};

pub use scx_frames::end_plate::EndPlateError;
pub use scx_frames::joint_plate::PlateError;

/// How close (mm) two pieces of a plate's edge that aren't neighbours count as touching, and the
/// thinnest part of a plate.
pub const RESOLUTION: f64 = 1e-6;

/// The most work (places tried, segments cut) one question may take: far past any layout's own
/// limits.
const WORK: u64 = 1 << 24;

/// A member's body in the plate's plane: the band of `width` about the line `side` along the left
/// normal of the unit `dir`, starting `start` along `dir` (`None`: running both ways).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strip {
    pub dir: Vec2,
    pub side: f64,
    pub width: f64,
    pub start: Option<f64>,
}

impl Strip {
    fn scx(&self) -> Result<scx::Strip, PlateError> {
        // The way from the origin to `dir`, which scx gives as +x where there is none.
        let (length, dir) = scx_planar::sketch_geom::apart_along(scx_num::vector2d::Point2::ORIGIN, pt(self.dir), None);
        if !(length > 0.0 && length.is_finite()) {
            return Err(PlateError::Number { which: scx::Number::Side, value: length });
        }
        scx::Strip::new(dir, self.side, self.width, self.start)
    }

    /// The point `along` its direction from the origin and `across` its line, to its left.
    #[must_use]
    pub fn point(&self, along: f64, across: f64) -> Vec2 {
        self.dir * along + self.dir.perp() * (self.side + across)
    }
}

fn strips(s: &[Strip]) -> Result<Vec<scx::Strip>, PlateError> {
    s.iter().map(Strip::scx).collect()
}

/// How an outline is drawn, and the limits it is drawn within (`scx_frames::joint_plate`'s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineRules {
    /// Covered gaps follow one circle through the corners, instead of straight edges.
    pub arc: bool,
    /// Set-back of the outside edges, inward.
    pub setback: f64,
    /// Corner cut-back; 0, or under [`RESOLUTION`], cuts nothing.
    pub cutback: f64,
    /// Widest interior angle (radians) a cut cuts.
    pub cut_angle: f64,
    /// The most of the outline to the next cut corner either way that one cut takes.
    pub cut_share: f64,
    /// Farthest a corner may be from the joint.
    pub max_reach: f64,
    /// Farthest a corner may sit off the circle that arc edges follow.
    pub arc_tolerance: f64,
    /// A gap (radians) between neighbouring member ends at least this wide is open.
    pub open: f64,
    /// Closest (radians) two member ends may point around the joint.
    pub min_gap: f64,
}

/// A plate's outline and what was changed from what was asked.
#[derive(Clone, Debug)]
pub struct Outline {
    pub plate: Plate,
    /// Arc edges were asked for, but the corners are not on one circle: straight edges instead.
    pub arc_refused: bool,
    /// A corner cut was limited by a short edge.
    pub cutback_limited: bool,
}

/// The outline round `arms`, each a member's body and how far the plate reaches along it.
///
/// # Errors
/// scx's refusal.
pub fn outline(arms: &[(Strip, f64)], rules: &OutlineRules) -> Result<Outline, PlateError> {
    let arms = arms.iter().map(|(s, reach)| Ok(scx::Arm { strip: s.scx()?, reach: *reach })).collect::<Result<Vec<_>, PlateError>>()?;
    let cut = (rules.cutback > RESOLUTION).then_some(scx::CornerCut { cutback: rules.cutback, max_angle: rules.cut_angle, share: rules.cut_share });
    let shape = scx::OutlineShape { arc: rules.arc, setback: rules.setback, cut };
    let limits = scx::OutlineLimits { max_reach: rules.max_reach, arc_tolerance: rules.arc_tolerance, open: rules.open, min_gap: rules.min_gap };
    let o = scx::plate_outline(&arms, &shape, &limits, resolution())?;
    Ok(Outline { plate: Plate(o.plate), arc_refused: o.arc_refused, cutback_limited: o.cutback_limited })
}

fn resolution() -> Resolution {
    Resolution::new(Length::from_mm(RESOLUTION)).unwrap_or(Resolution::DEFAULT)
}

/// The room a hole centre keeps.
#[derive(Clone, Copy, Debug)]
pub struct HoleRoom<'a> {
    /// The least distance from the plate's edge.
    pub edge: f64,
    /// The least distance from each of `others`.
    pub clear: f64,
    pub others: &'a [Strip],
}

/// A line of places along a member, tried for hole centres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoleLine {
    /// How far the line is from the member's own, to its left.
    pub across: f64,
    /// The first place, the distance from one to the next, and how many.
    pub from: f64,
    pub step: f64,
    pub samples: usize,
}

/// A stretch of a member's side edge under a plate.
#[derive(Clone, Debug, PartialEq)]
pub struct Overhang {
    /// The member's index.
    pub strip: usize,
    pub seg: Seg2,
}

/// A plate's outline: a checked region of one loop of lines and arcs, counter-clockwise.
#[derive(Clone, Debug, PartialEq)]
pub struct Plate(scx::Plate);

fn seg(s: &scx_planar::Segment, i: usize) -> Result<Seg2, PlateError> {
    seg2_of(s).ok_or(PlateError::Curve { segment: i })
}

fn loop_of(r: &scx_planar::Region) -> Result<Loop2, PlateError> {
    let segs = r.outer().segments().iter().enumerate().map(|(i, s)| seg(s, i)).collect::<Result<_, _>>()?;
    Ok(Loop2 { segs })
}

impl Plate {
    /// The plate whose edge is `boundary`; `None` for one that is not a simple closed loop of
    /// lines and arcs running counter-clockwise.
    #[must_use]
    pub fn new(boundary: &Loop2) -> Option<Self> {
        let loose = scx_profile::Region2::new(loose_loop(boundary)?, Vec::new());
        let region = scx_planar::Region::from_loose(&loose, resolution()).ok()?;
        if region.outer_reversed() {
            return None;
        }
        scx::Plate::new(region).ok().map(Self)
    }

    /// Its edge.
    ///
    /// # Errors
    /// None for a plate this module made: its pieces are lines and arcs.
    pub fn boundary(&self) -> Result<Loop2, PlateError> {
        loop_of(self.0.region())
    }

    /// Its edge cut where it crosses the edges of `members`, in order round it, each piece with the
    /// first member it lies on.
    ///
    /// # Errors
    /// A member number out of range.
    pub fn runs(&self, members: &[Strip]) -> Result<Vec<(Seg2, Option<usize>)>, PlateError> {
        self.0.runs(&strips(members)?).iter().enumerate().map(|(i, p)| Ok((seg(&p.segment, i)?, p.on))).collect()
    }

    /// The stretches of the members' side edges under it, more than `clear` from its edge and off
    /// every other member: member by member, the left side edge first, each along the member.
    ///
    /// # Errors
    /// A number out of range.
    pub fn overhangs(&self, members: &[Strip], clear: f64) -> Result<Vec<Overhang>, PlateError> {
        let found = self.0.overhangs(&strips(members)?, clear)?;
        found.iter().map(|o| Ok(Overhang { strip: o.strip, seg: seg(&o.segment, 0)? })).collect()
    }

    /// How far `p`, on it or off it, is from its edge; `None` for a point not finite. A limit the
    /// finished plate keeps is held to this: [`Self::hole_fits`] lets a centre 1e-9 mm nearer.
    #[must_use]
    pub fn edge_distance(&self, p: Vec2) -> Option<f64> {
        self.0.edge_distance(pt(p))
    }

    /// Whether a hole centre `p` keeps `room`.
    ///
    /// # Errors
    /// A number out of range.
    pub fn hole_fits(&self, p: Vec2, room: &HoleRoom<'_>) -> Result<bool, PlateError> {
        self.0.hole_fits(pt(p), &scx::HoleRoom { edge: room.edge, clear: room.clear, others: &strips(room.others)? })
    }

    /// The runs of hole centres along `member` that keep `room`: of the places of `line`, those
    /// that fit, next to each other in one run, ascending.
    ///
    /// # Errors
    /// A number out of range, or more places than any layout has.
    pub fn hole_runs(&self, member: &Strip, line: &HoleLine, room: &HoleRoom<'_>) -> Result<Vec<(f64, f64)>, PlateError> {
        let HoleLine { across, from, step, samples } = *line;
        let room = scx::HoleRoom { edge: room.edge, clear: room.clear, others: &strips(room.others)? };
        let line = scx::HoleLine { across, from, step, samples };
        let runs = self.0.hole_runs(&member.scx()?, &line, &room, &mut Budget::new(WORK), &Stop::new())?;
        Ok(runs.into_iter().map(|[a, b]| (a, b)).collect())
    }

    /// The area of it on `member`.
    ///
    /// # Errors
    /// A number out of range, or a part with a neck no wider than [`RESOLUTION`].
    pub fn contact_area(&self, member: &Strip) -> Result<f64, PlateError> {
        Ok(self.0.contact(&member.scx()?)?.iter().map(scx_planar::Region::area).sum())
    }

    /// The part of it on `own`'s body, which runs from `along.0` to `along.1`, and on none of
    /// `nearer`: past each one's left side, past its right side and behind its start, in that
    /// order. A part the plate's own notches split is in as many loops.
    ///
    /// # Errors
    /// As [`Self::contact_area`].
    pub fn packers(&self, own: &Strip, along: (f64, f64), nearer: &[Strip]) -> Result<Vec<Vec<Loop2>>, PlateError> {
        let parts = self.0.packers(&own.scx()?, [along.0, along.1], &strips(nearer)?, &mut Budget::new(WORK), &Stop::new())?;
        parts.iter().map(|part| part.iter().map(loop_of).collect()).collect()
    }
}

/// The places a wall scan is asked about over an end plate, in the plate's plane.
#[derive(Clone, Debug, PartialEq)]
pub struct PlateSamples {
    /// Per hole its centre, rim and slot sides, then a grid over the plate.
    pub points: Vec<[f64; 2]>,
    /// Each hole's, by range in `points`.
    pub holes: Vec<Range<usize>>,
    /// The grid's, by range in `points`.
    pub grid: Range<usize>,
    /// The plate's corners, its chamfers cut.
    pub outline: Vec<[f64; 2]>,
    /// Lines across the plate, then up it, inside its outline.
    pub lines: Vec<([f64; 2], [f64; 2])>,
}

/// The places to ask about over the plate `[x0, y0, x1, y1]` with corner chamfers of `chamfer`,
/// for holes of `radius`, each between the two ends of its slot's centreline (one point twice for
/// a round hole). `slot` is the slots' length as asked for (0 for round holes), which says how many
/// places their sides are asked about: the ends as rounded are not quite as far apart. `points`
/// holds at most `cap`, or the holes' centres and rims and the grid where those are more.
///
/// # Errors
/// scx's: a plate, a chamfer, a radius or a hole that is out of range, or ends that are not `slot` apart.
pub fn plate_samples(bounds: [f64; 4], chamfer: f64, holes: &[[Vec2; 2]], slot: f64, radius: f64, cap: usize) -> Result<PlateSamples, EndPlateError> {
    let [x0, y0, x1, y1] = bounds;
    let extent = Extent2d::from_bounds(x0, y0, x1, y1).ok_or(EndPlateError::Size)?;
    let holes: Vec<PlateHole> = holes.iter().map(|ends| PlateHole { ends: ends.map(pt), length: slot }).collect();
    let s = EndPlate::new(extent, chamfer)?.samples(&holes, radius, cap)?;
    let all = |points: Vec<Point2>| points.into_iter().map(|p| [p.x, p.y]).collect();
    let lines = s.lines.into_iter().map(|[a, b]| ([a.x, a.y], [b.x, b.y])).collect();
    Ok(PlateSamples { points: all(s.points), holes: s.holes, grid: s.grid, outline: all(s.outline), lines })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plate_goes_to_scx_and_back() {
        let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec2::new(x, y));
        let square = Loop2 { segs: corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&a, &b)| Seg2::Line { a, b }).collect() };
        let plate = Plate::new(&square).unwrap();
        assert_eq!(plate.boundary().unwrap(), square);
        assert_eq!(Plate::new(&square.reversed()), None);
        let member = Strip { dir: Vec2::new(1.0, 0.0), side: 5.0, width: 4.0, start: Some(3.0) };
        assert!((plate.contact_area(&member).unwrap() - 28.0).abs() < 1e-9);
    }

    #[test]
    fn an_end_plates_holes_and_grid_are_asked_about() {
        let bounds = [0.0, 0.0, 100.0, 100.0];
        let round = [Vec2::new(20.0, 20.0); 2];
        let up = |x: f64| [Vec2::new(x, 40.0), Vec2::new(x, 60.0)];
        let s = plate_samples(bounds, 10.0, &[round, round], 0.0, 5.0, 4096).unwrap();
        assert_eq!((s.holes, s.points[0]), (vec![0..17, 17..34], [20.0, 20.0]));
        // A centre and 16 on the rim; the slots' sides, 20 long, three more each.
        let s = plate_samples(bounds, 10.0, &[up(20.0), up(50.0)], 20.0, 5.0, 4096).unwrap();
        assert_eq!(s.holes, [0..23, 23..46]);
        assert_eq!((s.points[0], s.points[23]), ([20.0, 50.0], [50.0, 50.0]));
        assert_eq!(plate_samples(bounds, 10.0, &[up(20.0)], 19.0, 5.0, 4096), Err(EndPlateError::Length { hole: 0 }));
        // 6 by 6 at 20 mm, less the four cut corners.
        assert_eq!(s.grid, 46..78);
        assert_eq!((s.outline.len(), s.lines.len()), (8, 8));
        assert_eq!(s.lines[0], ([0.0, 12.5], [100.0, 12.5]));
        assert_eq!(plate_samples([0.0, 0.0, 0.0, 100.0], 0.0, &[], 0.0, 5.0, 4096), Err(EndPlateError::Size));
    }
}
