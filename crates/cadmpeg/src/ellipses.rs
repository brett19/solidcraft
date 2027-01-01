//! Ellipses that CADIR states as a stretched circle.
//!
//! cadmpeg states an ellipse trimmed to start off its axes as the unit circle under an affine map whose
//! columns are two conjugate semi-diameters, its angle 0 where the trim starts, and places that again
//! with its solid. Neither cadmpeg's STEP writer nor scx's reader takes a carrier that its placement
//! stretches, so the edges on one are moved onto the exact ellipse first.
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use cadmpeg_ir::document::CadIr;
use cadmpeg_ir::geometry::analytic::EllipseCurve;
use cadmpeg_ir::geometry::{Curve, CurveGeometry, SolvedCurveGeometry};
use cadmpeg_ir::ids::CurveId;
use cadmpeg_ir::math::{Point3, Vector3};
use cadmpeg_ir::topology::EdgeCarrier;
use solidcraft_math::conjugate::{first_turn, semi_axes};
use solidcraft_math::prelude::*;
use solidcraft_values::Vec3;

/// Deepest chain of placed carriers followed.
const MAX_PLACEMENTS: usize = 16;

/// How far a placement's columns may be from one length and from square to each other, relative to their
/// length, for it to stretch nothing: the rounding of a matrix written to double precision.
const SIMILARITY: f64 = 64.0 * f64::EPSILON;

/// `ir` with [`restate_stretched_ellipses`] done: itself where there is none.
pub(crate) fn restated(ir: &CadIr) -> Cow<'_, CadIr> {
    if !ir.geometry.curves.iter().any(|c| stretched(&c.geometry, ir.tolerances.linear.get()).is_some()) {
        return Cow::Borrowed(ir);
    }
    let mut own = ir.clone();
    restate_stretched_ellipses(&mut own);
    Cow::Owned(own)
}

/// The edges of `ir` on a circle or ellipse that a placement stretches, moved onto the exact ellipse it
/// is, each edge's interval on that ellipse's angle. The ellipse is a curve of its own, named after the
/// one it restates, which whatever else refers to it still finds with its own parameter. A carrier with
/// a construction is left as it is, and so is one that a placement flattens.
pub(crate) fn restate_stretched_ellipses(ir: &mut CadIr) {
    let tolerance = ir.tolerances.linear.get();
    let mut restated: BTreeMap<CurveId, (CurveId, f64)> = BTreeMap::new();
    let mut ellipses = Vec::new();
    let taken: BTreeSet<&str> = ir.geometry.curves.iter().map(|c| c.id.as_str()).filter(|id| id.ends_with("-ellipse")).collect();
    for curve in &ir.geometry.curves {
        let Some((ellipse, ahead)) = stretched(&curve.geometry, tolerance) else { continue };
        let Ok(id) = CurveId::try_from(format!("{}-ellipse", curve.id)) else { continue };
        if taken.contains(id.as_str()) {
            continue;
        }
        ellipses.push(Curve {
            id: id.clone(),
            geometry: CurveGeometry::Solved(SolvedCurveGeometry::Ellipse(ellipse)),
            parameter_range: None,
            source_object: curve.source_object.clone(),
        });
        restated.insert(curve.id.clone(), (id, ahead));
    }
    if ellipses.is_empty() {
        return;
    }
    for edge in &mut ir.geometry.edges {
        let Some((id, ahead)) = edge.curve().and_then(|c| restated.get(c)) else { continue };
        let interval = edge.param_range().map(|r| first_turn(r.get(), *ahead));
        if let Ok(carrier) = EdgeCarrier::new(Some(id.clone()), interval) {
            edge.carrier = carrier;
        }
    }
    ir.geometry.curves.extend(ellipses);
    // CADIR holds its entities in the order of their ids.
    ir.geometry.curves.sort_by(|a, b| a.id.as_str().cmp(b.id.as_str()));
}

/// The exact ellipse that `g` is, where it is a circle or ellipse that its placements stretch, and what
/// its angle is less than the carrier's. `None` for any other, for one flattened, and where the rounding
/// of the placements may move it by more than `tolerance` (mm).
fn stretched(g: &CurveGeometry, tolerance: f64) -> Option<(EllipseCurve, f64)> {
    let CurveGeometry::Solved(at) = g else { return None };
    let mut at = at;
    // The image of the axes and the move, over all the placements; the outermost comes first.
    let mut map = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO];
    // The sum of the lengths added on the way, whose rounding moves the curve.
    let mut lengths = 0.0;
    let mut placed = 0;
    while let SolvedCurveGeometry::Transformed(t) = at {
        placed += 1;
        if placed > MAX_PLACEMENTS {
            return None;
        }
        let [r0, r1, r2, _] = t.transform().rows();
        let column = |i: usize| Vec3::new(r0[i], r1[i], r2[i]);
        let inner = [0, 1, 2, 3].map(column);
        lengths += map[3].len() + stretch(&map) * inner[3].len();
        map = [along(&map, inner[0]), along(&map, inner[1]), along(&map, inner[2]), along(&map, inner[3]) + map[3]];
        at = t.basis();
    }
    if placed == 0 || similar(&map) {
        return None;
    }
    let (center, frame, radii) = match at {
        SolvedCurveGeometry::Circle(c) => (c.center().get(), c.frame(), [c.radius().get(); 2]),
        SolvedCurveGeometry::Ellipse(e) => (e.center().get(), e.frame(), [e.major_radius().get(), e.minor_radius().get()]),
        _ => return None,
    };
    let (z, x) = (frame.axis().as_raw(), frame.reference().as_raw());
    let (z, x) = (Vec3::new(z.x, z.y, z.z), Vec3::new(x.x, x.y, x.z));
    let center = Vec3::new(center.x, center.y, center.z);
    let axes = semi_axes(along(&map, x) * radii[0], along(&map, z.cross(x)) * radii[1])?;
    lengths += stretch(&map) * (center.len() + radii[0].max(radii[1])) + map[3].len();
    if !(64.0 * f64::EPSILON * lengths <= tolerance) {
        return None;
    }
    let center = along(&map, center) + map[3];
    let direction = |d: Vec3| Vector3::new(d.x, d.y, d.z);
    let normal = direction(axes.major.cross(axes.minor));
    let ellipse = EllipseCurve::try_new(Point3::new(center.x, center.y, center.z), normal, direction(axes.major), axes.radii[0], axes.radii[1]);
    Some((ellipse.ok()?, axes.ahead))
}

/// The direction `d` under the map whose columns are `map`, without its move.
fn along(map: &[Vec3; 4], d: Vec3) -> Vec3 {
    map[0] * d.x + map[1] * d.y + map[2] * d.z
}

/// The most the map makes a length longer, or more.
fn stretch(map: &[Vec3; 4]) -> f64 {
    (map[0].len2() + map[1].len2() + map[2].len2()).sqrt()
}

/// Whether the map keeps every shape: its columns of one length and square to each other, but for
/// rounding.
fn similar(map: &[Vec3; 4]) -> bool {
    let [x, y, z, _] = *map;
    let scale = x.len();
    let square = SIMILARITY * scale * scale;
    (y.len() - scale).abs() <= SIMILARITY * scale
        && (z.len() - scale).abs() <= SIMILARITY * scale
        && x.dot(y).abs() <= square
        && y.dot(z).abs() <= square
        && x.dot(z).abs() <= square
}
