//! Two guide rails that pass each other round a loft's sections, refused by name before scx lofts them.
//!
//! To be dropped once scx refuses them itself. scx (623d5272bd) names rails that ask for two places of
//! one point only where they stretch the sections (`LoftRefusal::RailsMeetApart`). Where they scale
//! them it builds a solid that is turned over past that height, without a word. SolidCraft's main refuses
//! such a loft (6b85c1cdf5d), and so does this, by the same rule on the sections as scx matches them.

use scx_make::loft::{Loft, Section};
use solidcraft_geom::prelude::*;
use solidcraft_math::rails_pass::{between_places, crossing_near, guided_place, guided_points_meet, polylines_apart};
use solidcraft_values::{Plane, Seg2, Vec3};

use crate::loft_shape::{LoftPoint, loft_section_point};
use crate::{KernelError, RailFit, Result};

/// A section as the loft matches it, with the place on it and the point each of the two rails guides.
struct Guided {
    plane: Plane,
    segs: Vec<Seg2>,
    /// The matched curve's number plus the fraction of it, by rail.
    places: [f64; 2],
    /// Where along its rail each point is.
    on_rail: [f64; 2],
}

impl Guided {
    /// `None` where a rail does not reach the section, which scx names.
    fn of(section: &scx_make::loft::MatchedSection, rails: &[Vec<Vec3>; 2]) -> Result<Option<Self>> {
        let plane = crate::build::frame_plane(&section.frame)?;
        let segs = crate::build::matched_segs(section)?;
        let centre = segs.iter().fold(Vec3::ZERO, |sum, s| sum + plane.to_world(s.start())) * (1.0 / segs.len().max(1) as f64);
        let (mut places, mut on_rail) = ([0.0; 2], [0.0; 2]);
        for ((rail, place), along) in rails.iter().zip(&mut places).zip(&mut on_rail) {
            let Some((t, at)) = crossing_near(rail, centre, plane.normal()) else { return Ok(None) };
            let Some((LoftPoint { piece, fraction }, _)) = loft_section_point(&plane, &segs, at)? else { return Ok(None) };
            (*place, *along) = (piece as f64 + fraction, t);
        }
        Ok(Some(Self { plane, segs, places, on_rail }))
    }

    /// The point at `place`.
    fn point(&self, place: f64) -> Option<Vec3> {
        let piece = (place.floor().max(0.0) as usize).min(self.segs.len().checked_sub(1)?);
        Some(self.plane.to_world(self.segs.get(piece)?.point_at(place - piece as f64)))
    }
}

/// Refuses the loft through the closed `sections`, made `how`, whose two `rails` (each from the first
/// section to the last) pass each other round them, `tolerance` mm being how near two rails are at one
/// point. Nothing is said of any other number of rails, of rails that stretch the sections, or of a loft
/// whose sections or rails cannot be read: that is scx's to refuse.
///
/// Between two sections of a loft of two, the rails are at one point where both cross the plane the
/// guided points meet in. Across more sections the plane's height is the skin's, so there the rails are
/// refused where they come within `tolerance` of each other nowhere between the two.
pub(crate) fn refuse(sections: &[Section], how: &Loft, rails: &[scx_nurbs::NurbsCurve<3>], fit: RailFit, tolerance: f64) -> Result<()> {
    let [first, second] = rails else { return Ok(()) };
    if !matches!(fit, RailFit::Scale | RailFit::LeaningWarp) {
        return Ok(());
    }
    let matched = match crate::scx::with_cx(|cx| scx_make::loft::matched_sections(sections, how, rails, cx)) {
        Ok(matched) => matched,
        // the loft itself is refused for it, in its own words
        Err(_) => return Ok(()),
    };
    let points = |c: &scx_nurbs::NurbsCurve<3>| c.points().iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect::<Vec<_>>();
    let rails = [points(first), points(second)];
    let Some(guided) = matched.iter().map(|m| Guided::of(m, &rails)).collect::<Result<Option<Vec<_>>>>()? else { return Ok(()) };
    for (i, span) in guided.windows(2).enumerate() {
        let [a, b] = span else { continue };
        let curves = a.segs.len();
        let ends = [[a.places[0], b.places[0]], [a.places[1], b.places[1]]];
        for f in guided_points_meet(ends, curves, true).unwrap_or_default() {
            let together = if guided.len() == 2 {
                let place = guided_place(a.places[0], b.places[0], f, curves);
                let (Some(p), Some(q)) = (a.point(place), b.point(place)) else { continue };
                let (at, normal) = (p + (q - p) * f, a.plane.normal() + (b.plane.normal() - a.plane.normal()) * f);
                match rails.each_ref().map(|r| crossing_near(r, at, normal)) {
                    [Some((_, p)), Some((_, q))] => p.dist(q) <= tolerance,
                    // a rail that turns back short of the plane, which scx names
                    _ => true,
                }
            } else {
                let part = |r: usize| rails.get(r).zip(a.on_rail.get(r)).zip(b.on_rail.get(r)).map(|((p, from), to)| between_places(p, *from, *to));
                part(0).zip(part(1)).is_none_or(|(p, q)| polylines_apart(&p, &q) <= tolerance)
            };
            if !together {
                return Err(passing(i + 1));
            }
        }
    }
    Ok(())
}

/// The refusal of two rails that pass each other between sections `one` and the next, in main's words.
pub(crate) fn passing(one: usize) -> KernelError {
    KernelError::Invalid(format!(
        "the two guide rails pass each other round the sections between sections {one} and {}: each has to end on its own side of the other, or cross it at one point",
        one + 1
    ))
}
