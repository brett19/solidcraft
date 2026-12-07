//! The faces a ray crosses, body after body under one work budget (`scx_bodyq::pick` with
//! faces wanted and no aperture), for callers that compare the crossings of several bodies.

use scx_brep::{Entity, EntityKind};
use scx_num::budget::{Budget, Stop};
use scx_num::units::Length;
use solidcraft_values::Vec3;

/// What one crossing is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crossed {
    /// Face `.0` of the body (its index).
    Face(usize),
    /// A face the body's indices do not name.
    UnindexedFace,
    /// Something other than a face.
    Other,
}

/// One crossing of the ray with a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// What it crossed.
    pub what: Crossed,
    /// How far along the unit ray.
    pub depth: f64,
    /// How far from the ray the thing crossed lies (0 for a true crossing).
    pub distance: f64,
}

/// Why a body's crossings could not be found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrossError {
    /// The body has no B-rep (a mesh body), or scx cannot hold it.
    NoBrep,
    /// The work budget ran out.
    Exhausted,
    /// scx refused the ray (not finite, no direction).
    Refused,
    /// scx could not decide.
    Undecided,
}

/// Rays across bodies, sharing one work budget.
#[derive(Debug)]
pub struct FaceCrosser {
    budget: Budget,
    stop: Stop,
}

impl FaceCrosser {
    /// A crosser with `work` budget units in all.
    #[must_use]
    pub fn new(work: u64) -> FaceCrosser {
        FaceCrosser { budget: Budget::new(work), stop: Stop::new() }
    }

    /// The faces of `body` the ray from `origin` along `direction` crosses, the depth along the
    /// unit direction.
    pub fn crossings(&mut self, body: &crate::Body, origin: Vec3, direction: Vec3) -> Result<Vec<Crossing>, CrossError> {
        let brep = body.scx().map_err(|_| CrossError::NoBrep)?;
        let o = scx_num::vector3d::Point3::new(origin.x, origin.y, origin.z);
        let d = scx_num::vector3d::Vec3::new(direction.x, direction.y, direction.z);
        let picked = match scx_bodyq::pick(brep, o, d, EntityKind::Face, Length::from_mm(0.0), &mut self.budget, &self.stop) {
            Ok(picked) => picked,
            Err(scx_bodyq::BodyqError::Exhausted { .. }) => return Err(CrossError::Exhausted),
            Err(scx_bodyq::BodyqError::Refused(_)) => return Err(CrossError::Refused),
            Err(_) => return Err(CrossError::Undecided),
        };
        Ok(picked
            .into_iter()
            .map(|p| Crossing {
                what: match p.entity {
                    Entity::Face(face) => body.face_index(face).map_or(Crossed::UnindexedFace, Crossed::Face),
                    _ => Crossed::Other,
                },
                depth: p.depth,
                distance: p.distance,
            })
            .collect())
    }
}
