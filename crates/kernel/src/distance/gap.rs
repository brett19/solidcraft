//! How near two exact bodies come with the second placed anew, as a bracket, and whether their
//! interiors overlap ([`faces_contact`], [`boundary_gap`]): the contact search of round parts
//! (main's #40089, which reads its own surfaces there), on scx's certified contact.

use scx_num::budget::Budget;
use scx_surface::{Aim, Short};

use super::{WORK, largest_coordinate, reached};
use crate::{Body, KernelError, Result, guard};

const WHAT: &str = "contact of two bodies";

/// The distance between two bodies' boundaries (mm), proved to lie between two lengths.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gap {
    /// No less than this.
    pub lower: f64,
    /// No more than this.
    pub upper: f64,
    /// Whether the search came to its end: to the width asked for, or to scx's finest, past which
    /// asking again gives the same. `false` where its work ran out or it was stopped.
    pub through: bool,
}

/// Whether two bodies' interiors share material.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interiors {
    /// They do.
    Overlap,
    /// They don't: the bodies are apart or only touch.
    Disjoint,
    /// Not decided.
    Undecided,
}

/// `b` moved by `place_b` (column-major) into `a`'s frame, and the bracket's width to ask for:
/// `width`, or scx's finest at the bodies' largest coordinate where that is coarser.
fn placed(a: &Body, b: &Body, place_b: &[[f64; 4]; 4], width: f64) -> Result<(Body, Aim)> {
    if !(width.is_finite() && width > 0.0) {
        return Err(KernelError::Invalid(format!("{WHAT}: a width of {width} mm")));
    }
    a.require_brep(WHAT)?;
    b.require_brep(WHAT)?;
    let still = std::array::from_fn(|c| std::array::from_fn(|r| if c == r { 1.0 } else { 0.0 }));
    let b = if *place_b == still { b.clone() } else { crate::transform_matrix(b, *place_b)? };
    let finest = match Aim::finest(largest_coordinate(&[a, &b])) {
        Aim::Width(finest) => finest,
        _ => width,
    };
    Ok((b, Aim::Width(width.max(finest))))
}

/// scx's bracket, and whether what cut the search short was its own precision.
fn bracket(gap: scx_surface::Bracket, short: Option<Short>) -> Gap {
    Gap { lower: gap.lower(), upper: gap.upper(), through: matches!(short, None | Some(Short::Precision)) }
}

/// How near the boundaries of `a` and of `b`, moved by `place_b` into `a`'s frame, come: bracketed
/// to `width` mm, or to scx's finest where that is coarser; and whether their interiors overlap.
///
/// # Errors
/// A mesh body, a width that is not a length above zero, a placement the body can't be moved by,
/// and the kernel's refusal of a query.
pub fn faces_contact(a: &Body, b: &Body, place_b: &[[f64; 4]; 4], width: f64) -> Result<(Gap, Interiors)> {
    let (b, aim) = placed(a, b, place_b, width)?;
    let (ra, rb) = (a.scx()?, b.scx()?);
    let (mut budget, stop) = (Budget::new(WORK), crate::scx::call_stop());
    match guard(WHAT, || Ok(scx_bodyq::contact(ra, rb, aim, &mut budget, &stop)))? {
        Ok(c) => {
            let interiors = match c.interiors {
                scx_bodyq::Interiors::Overlap => Interiors::Overlap,
                scx_bodyq::Interiors::Disjoint => Interiors::Disjoint,
                scx_bodyq::Interiors::Undecided => Interiors::Undecided,
            };
            Ok((bracket(c.closest.gap, None), interiors))
        }
        // The bracket is what it reached; of the interiors nothing was told.
        Err(short) => {
            let (found, why) = reached(Err(short))?;
            Ok((bracket(found.gap, why), Interiors::Undecided))
        }
    }
}

/// [`faces_contact`]'s gap alone, for a caller that knows the bodies to be apart.
///
/// # Errors
/// As [`faces_contact`].
pub fn boundary_gap(a: &Body, b: &Body, place_b: &[[f64; 4]; 4], width: f64) -> Result<Gap> {
    let (b, aim) = placed(a, b, place_b, width)?;
    let (ra, rb) = (a.scx()?, b.scx()?);
    let faces = |x: &scx_brep::Brep| x.faces().map(|f| f.id()).collect::<Vec<_>>();
    let (fa, fb) = (faces(ra), faces(rb));
    let (mut budget, stop) = (Budget::new(WORK), crate::scx::call_stop());
    let (found, short) = reached(guard(WHAT, || Ok(scx_bodyq::faces_contact(ra, &fa, rb, &fb, aim, &mut budget, &stop)))?)?;
    Ok(bracket(found.gap, short))
}

#[cfg(test)]
mod tests {
    use solidcraft_values::Vec3;

    use super::*;

    fn shift(x: f64, y: f64, z: f64) -> [[f64; 4]; 4] {
        [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [x, y, z, 1.0]]
    }

    /// Two balls of radius 5 and 3 whose centres are 10 apart are 2 apart; 7 apart they overlap. A
    /// ball of radius 1 in the middle of the larger has its boundary 4 inside and shares material.
    #[test]
    fn balls_are_as_far_apart_as_their_centres_less_their_radii() {
        let big = crate::sphere(Vec3::ZERO, 5.0).unwrap();
        let small = crate::sphere(Vec3::ZERO, 3.0).unwrap();
        // 6 and 8 across: 10 from centre to centre.
        let (gap, interiors) = faces_contact(&big, &small, &shift(6.0, 0.0, 8.0), 1e-7).unwrap();
        assert!(gap.lower <= 2.0 + 1e-12 && gap.upper >= 2.0 - 1e-12 && gap.upper - gap.lower <= 1e-7, "{gap:?}");
        assert!(gap.through && interiors == Interiors::Disjoint, "{gap:?} {interiors:?}");
        let alone = boundary_gap(&big, &small, &shift(6.0, 0.0, 8.0), 1e-7).unwrap();
        assert!(alone.lower <= 2.0 + 1e-12 && alone.upper >= 2.0 - 1e-12 && alone.through, "{alone:?}");
        assert_eq!(faces_contact(&big, &small, &shift(7.0, 0.0, 0.0), 1e-7).unwrap().1, Interiors::Overlap);
        let core = crate::sphere(Vec3::ZERO, 1.0).unwrap();
        let (gap, interiors) = faces_contact(&big, &core, &shift(0.0, 0.0, 0.0), 1e-3).unwrap();
        assert!(gap.lower <= 4.0 + 1e-12 && gap.upper >= 4.0 - 1e-12 && interiors == Interiors::Overlap, "{gap:?} {interiors:?}");
    }

    /// A mesh body has no exact boundary, and a width is a length above zero.
    #[test]
    fn a_mesh_and_a_width_of_nothing_are_refused() {
        let ball = crate::sphere(Vec3::ZERO, 5.0).unwrap();
        let mesh = crate::mesh_body(&[Vec3::ZERO, Vec3::X, Vec3::Y], &[[0, 1, 2]]).unwrap();
        assert!(faces_contact(&ball, &mesh, &shift(9.0, 0.0, 0.0), 1e-6).is_err());
        assert!(boundary_gap(&mesh, &ball, &shift(9.0, 0.0, 0.0), 1e-6).is_err());
        for width in [0.0, -1.0, f64::NAN] {
            assert!(boundary_gap(&ball, &ball, &shift(20.0, 0.0, 0.0), width).is_err(), "{width}");
        }
    }

    /// A stopped search says that it did not come to its end.
    #[test]
    fn a_stopped_search_is_not_through() {
        let ball = crate::sphere(Vec3::ZERO, 5.0).unwrap();
        let stop = crate::stop::Stop::new();
        stop.stop();
        let gap = stop.within(|| boundary_gap(&ball, &ball, &shift(20.0, 0.0, 0.0), 1e-6));
        assert!(gap.as_ref().map_or(true, |g| !g.through), "{gap:?}");
    }
}
