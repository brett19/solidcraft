//! The inputs of sweeps and lofts ([`crate::Modelling::sweep`], [`crate::Modelling::loft`]):
//! paths as plain data, how the profile turns along them, how guide rails reshape it.

use solidcraft_values::{Plane, Seg2, Vec3};

use crate::BackendError;

/// How the profile turns as it follows a sweep path.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum SweepOrientation {
    /// Square to the path, turned along it by a rotation-minimising frame.
    #[default]
    Perpendicular,
    /// As drawn: the profile only moves along the path, never turning.
    Parallel,
    /// Square to the path, its turn about the path fixed by a direction: the direction's
    /// projection onto the profile's plane stays where it was at the start.
    Direction(Vec3),
    /// Square to the path and at a fixed angle to the faces it lies on: the profile is placed at
    /// these stations, one list for each stretch of the path between its corners, and keeps its
    /// place in their frames. Made for one path by the kernel (`sweep_over_faces`).
    Stations(Vec<Vec<SweepStation>>),
}

/// One station of a sweep over the faces its path lies on ([`SweepOrientation::Stations`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepStation {
    /// How far along the path it stands, by length.
    pub along: f64,
    /// The point of the path.
    pub at: Vec3,
    /// The unit direction of travel there.
    pub tangent: Vec3,
    /// The unit normal of the face the path lies on there.
    pub normal: Vec3,
}

impl SweepStation {
    /// The section's frame: the direction of travel, the normal made square to it, and the two
    /// crossed. `None` where the normal runs along the path.
    #[must_use]
    pub fn frame(&self) -> Option<[Vec3; 3]> {
        /// The least sine of the angle between the normal and the path (main's).
        const APART: f64 = 1e-3;
        let unit = |v: Vec3| {
            let l = length(v);
            (l > 1e-12).then(|| Vec3::new(v.x / l, v.y / l, v.z / l))
        };
        let dot = |a: Vec3, b: Vec3| a.x * b.x + a.y * b.y + a.z * b.z;
        let t = unit(self.tangent)?;
        let (n, along) = (self.normal, dot(t, self.normal));
        let across = Vec3::new(n.x - t.x * along, n.y - t.y * along, n.z - t.z * along);
        if length(across) < APART {
            return None;
        }
        let n = unit(across)?;
        Some([t, n, Vec3::new(t.y * n.z - t.z * n.y, t.z * n.x - t.x * n.z, t.x * n.y - t.y * n.x)])
    }
}

/// How guide rails reshape the profile at each station.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RailFit {
    /// The profile grows or shrinks evenly with its distance across to the rail (between the
    /// two rails).
    #[default]
    Scale,
    /// The profile stretches only across to the rail (between the rails), keeping its size the
    /// other way.
    Stretch,
    /// A loft along three or more rails as it was made before its stations were kept on the rails
    /// beside a section that is not square to the loft: they lean there, and the walls tilt off
    /// the section. Only for lofts in designs saved then, to keep their shape. Three or more rails
    /// fix the size both ways; with fewer this is [`RailFit::Scale`].
    LeaningWarp,
}

/// A rational Bézier span in space: 2 to 10 homogeneous control points `[x·w, y·w, z·w, w]`
/// with positive weights, on 0…1.
#[derive(Clone, Debug, PartialEq)]
pub struct SpaceSpan {
    /// The homogeneous control points.
    pub ctrl: Vec<[f64; 4]>,
}

/// A 3D path segment of a sweep.
#[derive(Clone, Debug, PartialEq)]
pub enum PathSpan {
    /// A line from `a` to `b`.
    Line {
        /// Its start.
        a: Vec3,
        /// Its end.
        b: Vec3,
    },
    /// An arc around `center`, turning by `angle` about `axis` (right hand) from `a`.
    Arc {
        /// Its start.
        a: Vec3,
        /// Its centre.
        center: Vec3,
        /// The axis it turns about.
        axis: Vec3,
        /// The angle it turns by, radians.
        angle: f64,
    },
    /// A free-form curve of a sketch (a Bézier or conic piece): `seg` on `plane`.
    Curve {
        /// The sketch plane.
        plane: Plane,
        /// The piece.
        seg: Seg2,
    },
    /// A rational Bézier span in space.
    Bezier(SpaceSpan),
    /// A helix: as an arc, turning by `angle` about `axis` (right hand) round the axis line
    /// through `center` from `a`, rising `rise` along the unit axis per radian turned.
    Helix {
        /// Its start.
        a: Vec3,
        /// A point of its axis.
        center: Vec3,
        /// The axis it turns about.
        axis: Vec3,
        /// The angle it turns by, radians.
        angle: f64,
        /// The rise along the unit axis per radian turned.
        rise: f64,
    },
}

/// One curve of a [`PointPath`], in the path's direction of travel.
#[derive(Clone, Debug, PartialEq)]
pub enum PointPiece {
    /// Points joined by straight lines.
    Polyline(Vec<Vec3>),
    /// A drawn 3D spline: the centripetal Catmull–Rom spline through `fit`, from its last fit
    /// point back to its first when `reversed`.
    Spline {
        /// The points it passes through.
        fit: Vec<Vec3>,
        /// Whether it runs from the last point to the first.
        reversed: bool,
    },
    /// A curve held exactly as path segments end to end.
    Spans(Vec<PathSpan>),
}

/// How far apart (mm) the ends of two sketch curves of a path may be and still meet: a projected
/// or linked curve is only that close to the one it meets.
pub const PATH_JOIN: f64 = 1e-3;

/// A sweep path through 3D sketch curves: its pieces end to end.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PointPath {
    /// The pieces, each starting where the one before ends.
    pub pieces: Vec<PointPiece>,
}

/// Sweep options beyond following the path: the profile's turn, a lean at the start, a twist about the path over its
/// length (radians, right hand about the direction of travel), its size at the end (about the
/// path's start), and one or two guide rails (polylines from the end nearest the profile) with
/// how they reshape it. The default is a plain sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepOptions {
    /// How the profile turns along the path.
    pub orientation: SweepOrientation,
    /// How far the profile is turned about the path where it starts, before anything else
    /// (radians, right hand about the direction of travel).
    pub lean: f64,
    /// The twist over the path's length, radians.
    pub twist: f64,
    /// The profile's size at the end.
    pub scale: f64,
    /// Guide rails.
    pub rails: Vec<Vec<Vec3>>,
    /// How the rails reshape the profile.
    pub rail_fit: RailFit,
}

impl Default for SweepOptions {
    fn default() -> Self {
        SweepOptions { orientation: SweepOrientation::Perpendicular, lean: 0.0, twist: 0.0, scale: 1.0, rails: Vec::new(), rail_fit: RailFit::Scale }
    }
}

/// The length of `v`.
fn length(v: Vec3) -> f64 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

/// Whether a guide rail is 2 to [`SweepOptions::MAX_RAIL_POINTS`] finite points (each within 1e9
/// of the origin) with at least two of them apart: a rail a sweep can follow.
fn rail_ok(rail: &[Vec3]) -> bool {
    if rail.len() < 2 || rail.len() > SweepOptions::MAX_RAIL_POINTS {
        return false;
    }
    if !rail.iter().all(|p| p.is_finite() && p.x.abs() < 1e9 && p.y.abs() < 1e9 && p.z.abs() < 1e9) {
        return false;
    }
    let first = rail[0];
    rail.iter().any(|p| length(*p - first) > 1e-9)
}

impl SweepOptions {
    /// The most twist accepted: 50 turns (radians). A twisted sweep is skinned through one section
    /// per degree it turns, and at most 2048 of them, so past 5.7 turns the sections stand farther
    /// apart, `h` radians. An estimate, not a proved bound, of how far the walls stray from the true
    /// twist at `r` from the path is `5/192 r h^4`: 2e-5 of `r` at 50 turns, 1 um on a profile
    /// reaching 50 mm. The volume is then about 2e-6 of itself off. Along curved faces the stations
    /// stand up to twice as far apart, and the walls are then up to 16 times as far off.
    pub const MAX_TWIST: f64 = 50.0 * std::f64::consts::TAU;
    /// The most the profile may be turned at the path's start: a whole turn (radians).
    pub const MAX_LEAN: f64 = std::f64::consts::TAU;
    /// The smallest end scale accepted.
    pub const MIN_SCALE: f64 = 0.01;
    /// The largest end scale accepted.
    pub const MAX_SCALE: f64 = 100.0;
    /// Most points of one guide rail.
    pub const MAX_RAIL_POINTS: usize = 100_000;
    /// Most stations of one stretch of a path that lies on faces.
    pub const MAX_STATIONS: usize = 4096;

    /// A plain sweep: the options change nothing.
    pub fn is_default(&self) -> bool {
        *self == SweepOptions::default()
    }

    /// Whether the profile changes along the path (it twists, scales or follows rails).
    pub fn varies(&self) -> bool {
        self.twist != 0.0 || self.scale != 1.0 || !self.rails.is_empty()
    }

    /// Whether the profile's turn about the path is set from outside it, by a direction or the
    /// faces the path lies on.
    pub fn is_placed(&self) -> bool {
        matches!(self.orientation, SweepOrientation::Direction(_) | SweepOrientation::Stations(_))
    }

    /// Refuses options out of range: a twist beyond [`Self::MAX_TWIST`], a scale outside
    /// [`Self::MIN_SCALE`]…[`Self::MAX_SCALE`], a direction that is not finite or has no length,
    /// a lean of more than a turn or without a direction or faces, stations that are not places
    /// along a path, more than two rails, a rail that is not 2…100000 finite points along its length, and rails
    /// with any other orientation, a twist or an end scale.
    ///
    /// # Errors
    /// [`BackendError::Invalid`] naming the option out of range.
    pub fn check(&self) -> Result<(), BackendError> {
        if !(self.twist.is_finite() && self.twist.abs() <= Self::MAX_TWIST) {
            return Err(BackendError::Invalid("the sweep twist must be within 50 turns (18000 deg)".into()));
        }
        if !(self.scale.is_finite() && (Self::MIN_SCALE..=Self::MAX_SCALE).contains(&self.scale)) {
            return Err(BackendError::Invalid("the sweep end scale must be between 0.01 and 100".into()));
        }
        if !(self.lean.is_finite() && self.lean.abs() <= Self::MAX_LEAN) {
            return Err(BackendError::Invalid("the sweep's angle to the faces must be within a whole turn (360 deg)".into()));
        }
        if self.lean != 0.0 && !self.is_placed() {
            return Err(BackendError::Invalid("the sweep's angle at the start needs an orientation by a direction or by faces".into()));
        }
        if let SweepOrientation::Stations(runs) = &self.orientation
            && !(runs.iter().all(|r| (2..=Self::MAX_STATIONS).contains(&r.len()) && r.iter().all(|s| s.frame().is_some() && s.at.is_finite())))
        {
            return Err(BackendError::Invalid("the sweep's stations on the faces are out of range".into()));
        }
        if let SweepOrientation::Direction(d) = self.orientation
            && !(d.is_finite() && length(d) > 1e-9 && length(d) < 1e9)
        {
            return Err(BackendError::Invalid("the sweep orientation direction must be a finite, non-zero vector".into()));
        }
        if self.rails.len() > 2 {
            return Err(BackendError::Invalid("a sweep takes one or two guide rails".into()));
        }
        if !self.rails.iter().all(|r| rail_ok(r)) {
            return Err(BackendError::Invalid("a guide rail needs 2…100000 finite points along its length".into()));
        }
        if !self.rails.is_empty()
            && (self.orientation != SweepOrientation::Perpendicular || self.lean != 0.0 || self.twist != 0.0 || self.scale != 1.0)
        {
            return Err(BackendError::Invalid(
                "guide rails set the profile's turn and size along the path: leave the orientation, twist and end scale at their defaults".into(),
            ));
        }
        Ok(())
    }
}

/// A helical sweep: `turns` revolutions about `axis` through `origin` (right-handed), rising
/// `pitch` per turn, the profile keeping its attitude to the axis as a screw motion does. With a
/// `law`, the profile moves off the axis as it turns (piecewise linear through its (turn,
/// offset) pairs), and `continuous_flanks` joins the spline walls across cylinder seams.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Helix<'a> {
    /// A point on the axis.
    pub origin: Vec3,
    /// The axis.
    pub axis: Vec3,
    /// The rise per turn.
    pub pitch: f64,
    /// How many turns.
    pub turns: f64,
    /// The radial law, if the profile moves off the axis.
    pub law: Option<&'a [(f64, f64)]>,
    /// With a law: spline walls joined across cylinder seams.
    pub continuous_flanks: bool,
}

/// A rigid motion a solid is carried along for its swept volume ([`crate::Modelling::swept_volume`]):
/// a slide, a turn, or a screw, each at a steady rate from where the body is to where the motion
/// ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SolidMotion {
    /// A slide along a straight line by `by`, without turning.
    Slide {
        /// The move from start to end.
        by: Vec3,
    },
    /// A turn by `angle` radians, right-handed about the line through `point` along `axis`,
    /// up to a whole turn.
    Turn {
        /// A point on the axis.
        point: Vec3,
        /// The axis (any length but none).
        axis: Vec3,
        /// The turn, radians.
        angle: f64,
    },
    /// A screw: a turn by `angle` radians (any number of turns) about the line through `point`
    /// along `axis`, rising `rise` along it over the whole motion.
    Screw {
        /// A point on the axis.
        point: Vec3,
        /// The axis (any length but none).
        axis: Vec3,
        /// The turn, radians.
        angle: f64,
        /// The rise along the axis.
        rise: f64,
    },
}
