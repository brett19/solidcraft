//! Contact between parts that are not flat, decided by the kernel on their exact faces.
//!
//! A part whose faces are planes, cylinders, cones, spheres and tori, bounded by straight edges and
//! circular arcs, is read once ([`curved`]); two such parts are then compared where they stand
//! ([`Curved::contact_searched`]). What is decided is provable: a gap reported is never more than the
//! true one, and an overlap is reported only where one part holds the other deeper than the touch band.
//! Anything else is undecided and left to the caller's check on the solids.
use solidcraft_kernel::{Body, EdgeCurveKind, Gap, Interiors, face_surface};
use solidcraft_math::rigid::Rigid3;

/// Column-major: the images of the axes, then the shift.
type Mat = [[f64; 4]; 4];

/// How exactly a gap is bracketed (mm): an exact gap reported is never above the true one and at
/// most this below it.
pub const GAP_EPS: f64 = 1e-9;

/// How near the images of the axes a placement has to be to a turn's (a mirror is none).
const TURN: f64 = 1e-9;

/// Bodies with more faces or edges are not read.
const MAX_FACES: usize = 512;
const MAX_EDGES: usize = 2048;

/// A part read by [`curved`]: its body, which the kernel compares with another's.
pub struct Curved {
    body: Body,
}

/// What [`Curved::contact_searched`] finds two parts to be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurvedContact {
    /// The boundaries are further apart than the touch band and neither part holds the other.
    Clear {
        /// The least distance between the boundaries (mm), or only a lower bound of it.
        gap: f64,
        /// Whether `gap` is within [`GAP_EPS`] of the true one.
        exact: bool,
    },
    /// One part holds the other, its boundary `depth` (more than the touch band) from the other's.
    Overlap {
        /// How far apart the boundaries are at least (mm).
        depth: f64,
    },
    /// Not decided here: the boundaries come within the touch band of each other, or meet, or the
    /// kernel did not tell.
    Undecided,
}

/// `body` read as a curved part, once: `None` where a face is not a plane, cylinder, cone, sphere or
/// torus, an edge is not a line or a circular arc, the body is a mesh or a sheet, or anything else is
/// not read (the caller keeps its check on the solids).
pub fn curved(body: &Body) -> Option<Curved> {
    if body.is_mesh() || body.is_surface() || body.face_count() > MAX_FACES || body.edge_count() > MAX_EDGES {
        return None;
    }
    let round = |e: usize| body.edge_curve(e).is_some_and(|c| matches!(c.kind(), EdgeCurveKind::Line | EdgeCurveKind::Circle { .. }));
    let read = (0..body.face_count()).all(|f| face_surface(body, f).is_some()) && (0..body.edge_count()).all(round);
    read.then(|| Curved { body: body.clone() })
}

impl Curved {
    /// The two parts placed by `at_self` and `at_other`: clear with their gap, one holding the other,
    /// or undecided. `touch` is the touch band (mm): boundaries nearer than it count as touching.
    /// Undecided also for a placement that is not a rigid motion. With it, whether the search was
    /// through: where it was cut short the answer is as true, but asking again near there costs as
    /// much again.
    #[must_use]
    pub fn contact_searched(&self, at_self: &Mat, other: &Curved, at_other: &Mat, touch: f64) -> (CurvedContact, bool) {
        let Some(place) = placed(at_self, at_other) else { return (CurvedContact::Undecided, true) };
        // An error here is no answer: the solids are asked, and say what is wrong with them.
        let Ok((gap, interiors)) = solidcraft_kernel::faces_contact(&self.body, &other.body, &place, GAP_EPS) else {
            return (CurvedContact::Undecided, false);
        };
        (told(&gap, interiors, touch), gap.through)
    }

    /// A lower bound on the least distance between the two parts' boundaries where `at_self` and
    /// `at_other` place them, and whether the search for it was through. Whether one holds the other is
    /// not asked: for parts known to be clear of each other, it is never more than their gap. `None` for
    /// a placement that is not a rigid motion, and where the kernel gives no bound.
    #[must_use]
    pub fn gap_at_least(&self, at_self: &Mat, other: &Curved, at_other: &Mat, _touch: f64) -> Option<(f64, bool)> {
        let place = placed(at_self, at_other)?;
        let gap = solidcraft_kernel::boundary_gap(&self.body, &other.body, &place, GAP_EPS).ok()?;
        Some((gap.lower.max(0.0), gap.through))
    }
}

/// Where the second part stands in the first one's frame.
fn placed(at_self: &Mat, at_other: &Mat) -> Option<Mat> {
    let (a, b) = (Rigid3::from_columns(at_self, TURN)?, Rigid3::from_columns(at_other, TURN)?);
    Some(b.then(&a.inverse()).matrix())
}

fn told(gap: &Gap, interiors: Interiors, touch: f64) -> CurvedContact {
    // Within the touch band an overlap may be proved, but not how deep it is.
    if gap.lower > touch {
        match interiors {
            Interiors::Disjoint => CurvedContact::Clear { gap: gap.lower, exact: gap.upper - gap.lower <= GAP_EPS },
            Interiors::Overlap => CurvedContact::Overlap { depth: gap.lower },
            Interiors::Undecided => CurvedContact::Undecided,
        }
    } else {
        CurvedContact::Undecided
    }
}

#[cfg(test)]
mod tests;
