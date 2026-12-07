//! Clean-up after operations: faces on one surface that meet along an edge become one face, and
//! two edges on one curve meeting at a vertex nothing else uses become one edge
//! (`scx_stitch::merge_faces`), keeping apart the faces split on purpose along the body's split
//! lines.

use std::collections::BTreeSet;

use scx_brep::{EdgeId, FaceId};
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::Result;
use crate::body::Body;

pub(crate) fn find(p: &mut [usize], mut i: usize) -> usize {
    while let Some(&q) = p.get(i) {
        if q == i {
            break;
        }
        i = q;
    }
    i
}

fn line_tol(line: &[Vec3]) -> f64 {
    let seg = line.windows(2).filter_map(|w| Some(w.first()?.dist(*w.get(1)?))).fold(0.0, f64::max);
    1e-6 * (1.0 + seg) + if line.len() > 2 { seg * 0.1 } else { 0.0 }
}

fn point_on_line(q: Vec3, line: &[Vec3], tol: f64) -> bool {
    line.windows(2).any(|w| w.first().zip(w.get(1)).is_some_and(|(a, b)| q.dist_to_segment(*a, *b) <= tol))
}

/// Do the points lie along the lines faces were split along on purpose (polylines;
/// chords of a curved line sag by under a tenth of their length)?
///
/// Healing can remove a degree-2 vertex between two consecutive split edges on one curve,
/// merging them into one edge that spans multiple recorded lines in `keep` (#21864). Every
/// sample point must lie on some line in `keep`, not necessarily all on the same single entry.
pub(crate) fn on_split_line(pts: &[Vec3], keep: &[Vec<Vec3>]) -> bool {
    let Some(&first) = pts.first() else { return false };
    let mut hint: Option<(&[Vec3], f64)> = None;
    for line in keep {
        let tol = line_tol(line);
        if point_on_line(first, line, tol) {
            if pts.iter().skip(1).all(|&q| point_on_line(q, line, tol)) {
                return true;
            }
            hint.get_or_insert((line, tol));
        }
    }
    let Some((first_line, first_tol)) = hint else { return false };
    pts.iter().skip(1).all(|&q| point_on_line(q, first_line, first_tol) || keep.iter().any(|line| point_on_line(q, line, line_tol(line))))
}

/// Points along edge `e` of `b`: its ends and three inside, evenly in its parameter (the
/// middle one at the middle of its interval). A collapsed edge gives its one point.
pub(crate) fn edge_points(b: &scx_brep::Brep, e: EdgeId) -> Vec<Vec3> {
    let Some(edge) = b.edge(e) else { return Vec::new() };
    match edge.shape() {
        scx_brep::EdgeShape::Curve { curve, interval } => curve_points(curve, [interval.min(), interval.max()]),
        _ => vec![v3(edge.start().point())],
    }
}

/// [`edge_points`] of an edge on `curve` over `interval`.
pub(crate) fn curve_points(curve: &scx_curve::Curve, interval: [f64; 2]) -> Vec<Vec3> {
    let [t0, t1] = interval;
    if !(t0.is_finite() && t1.is_finite()) {
        return Vec::new();
    }
    (0..=4).map(|k| v3(curve.point(t0 + (t1 - t0) * k as f64 / 4.0))).filter(|p| p.is_finite()).collect()
}

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// `body` with its faces on one surface merged and its edges on one curve joined, except along
/// the lines in `keep` (its split lines, as Split Face made them): each face and edge of the
/// result comes from those of `body` as scx's changes say (a merged face from every face
/// merged into it), over `[body]`.
///
/// `merge_faces` leaves alone an edge with a fin on a face not asked for, so the faces are
/// merged in classes: faces joined across smooth edges off the split lines are one group, and groups
/// that meet along a split line are put in different classes, so no class holds both sides of
/// a split edge. A split line inside one group (one that does not cut its face apart) is not
/// kept.
/// The angle (radians) within which two faces' normals across an edge make it smooth: faces on
/// one surface meet tangent.
const SMOOTH: f64 = 1e-3;

pub(crate) fn heal(body: &Body, keep: &[Vec<Vec3>]) -> Result<Body> {
    let _span = solidcraft_profile::span("kernel", "heal");
    let held = body.scx_held()?;
    let brep = held.brep();
    let faces: Vec<FaceId> = brep.faces().map(|f| f.id()).collect();
    let index = |f: FaceId| faces.binary_search(&f).ok();
    // Each edge along a split line, with its two faces.
    let mut kept: Vec<(usize, usize)> = Vec::new();
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    for e in brep.edges() {
        let fins: Vec<usize> = e.fins().filter_map(|f| index(f.face)).collect();
        let [a, b] = fins.as_slice() else { continue };
        if a == b {
            continue;
        }
        if !keep.is_empty() && on_split_line(&edge_points(brep, e.id()), keep) {
            kept.push((*a, *b));
        } else if !keep.is_empty()
            && matches!(scx_bodyq::convex_mid(brep, e.id(), SMOOTH), Ok(scx_bodyq::Convexity::Convex | scx_bodyq::Convexity::Concave))
        {
            // Faces meeting at a corner lie on no one surface: they are never merged, and a
            // group joined through them would hold both sides of a split the corner goes round.
        } else {
            let (ra, rb) = (find(&mut parent, *a), find(&mut parent, *b));
            if let Some(slot) = parent.get_mut(ra.max(rb)) {
                *slot = ra.min(rb);
            }
        }
    }
    let group: Vec<usize> = (0..faces.len()).map(|f| find(&mut parent, f)).collect();
    // Groups that meet along a split line, then a colour per group with no two such alike.
    let mut apart: BTreeSet<(usize, usize)> = BTreeSet::new();
    for (a, b) in kept {
        let (Some(&ga), Some(&gb)) = (group.get(a), group.get(b)) else { continue };
        if ga != gb {
            apart.insert((ga, gb));
            apart.insert((gb, ga));
        }
    }
    let roots: BTreeSet<usize> = group.iter().copied().collect();
    let mut colour: std::collections::BTreeMap<usize, usize> = std::collections::BTreeMap::new();
    for &g in &roots {
        let taken: BTreeSet<usize> = apart.range((g, 0)..=(g, usize::MAX)).filter_map(|&(_, n)| colour.get(&n).copied()).collect();
        let c = (0..).find(|c| !taken.contains(c)).unwrap_or(0);
        colour.insert(g, c);
    }
    let classes = colour.values().copied().max().map_or(0, |m| m + 1);
    let mut current: Option<(scx_brep::Brep, scx_brep::Changes)> = None;
    for c in 0..classes {
        let set: Vec<FaceId> = faces.iter().zip(&group).filter(|(_, g)| colour.get(*g) == Some(&c)).map(|(f, _)| *f).collect();
        if set.len() < 2 {
            continue;
        }
        let on = current.as_ref().map_or(brep, |(b, _)| b);
        // Faces absorbed by an earlier class are gone; the survivors keep their ids.
        let set: Vec<FaceId> = set.into_iter().filter(|f| on.face(*f).is_some()).collect();
        let merged = crate::scx::with_cx(|cx| scx_stitch::merge_faces(on, &set, cx)).map_err(|e| crate::scx::failed("healing", e))?;
        let done = merged.done;
        current = Some(match current {
            None => (done.body, done.changes),
            Some((_, before)) => {
                let changes = before.then(done.changes, &done.body, |o| o);
                (done.body, changes)
            }
        });
    }
    let Some((healed, changes)) = current else {
        return Ok(body.clone());
    };
    Ok(Body::held(crate::scx::made(healed, &changes, &[held])?).with_split_lines(body.splits.clone()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Regression test for #21834: `heal` and `offset_faces` succeed on a body with many
    /// edges lying along split lines.
    #[test]
    fn heal_and_offset_face_handle_many_split_edges() {
        use solidcraft_values::{Loop2, Plane, Region2, Vec2};
        use std::sync::Arc;

        let segs = 1_025usize;
        let len = segs as f64;
        let w = 10.0_f64;
        let h = 10.0_f64;
        let mut ring2 = Vec::with_capacity((segs + 1) * 2);
        for i in 0..=segs {
            ring2.push(Vec2::new(i as f64, 0.0));
        }
        for i in 0..=segs {
            ring2.push(Vec2::new(len - i as f64, w));
        }
        let bar = crate::extrude(&Plane::XY, &[Region2 { outer: Loop2::polygon(&ring2), holes: vec![] }], 0.0, h).unwrap().remove(0);
        assert_eq!(bar.edge_count(), (segs * 2 + 2) * 3);

        let keep = vec![
            vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(len, 0.0, 0.0)],
            vec![Vec3::new(0.0, 0.0, h), Vec3::new(len, 0.0, h)],
            vec![Vec3::new(0.0, w, 0.0), Vec3::new(len, w, 0.0)],
            vec![Vec3::new(0.0, w, h), Vec3::new(len, w, h)],
            vec![Vec3::new(500.0, 0.0, 0.0), Vec3::new(500.0, 0.0, h)],
        ];

        // Unkept vertical coplanar seams merge, while the kept vertical split at x=500 on y=0
        // stays apart.
        let healed = heal(&bar, &keep).unwrap();
        assert_eq!(healed.face_count(), 7);

        let with_splits = bar.with_split_lines(Some(Arc::new(keep)));
        let raised = crate::offset_faces(&with_splits, &[Vec3::new(0.0, w * 0.5, h * 0.5)], 2.0).unwrap();
        assert_eq!(raised.face_count(), 7);
        let vol_after = raised.volume_at(1e-6).unwrap();
        let expected_vol = (len + 2.0) * w * h;
        assert!((vol_after - expected_vol).abs() < 1e-3, "expected volume ~{expected_vol}, got {vol_after}");
    }
}
