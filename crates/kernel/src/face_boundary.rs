//! Reads of faces' exact boundaries that main's router added as `Body` methods (solidcore's
//! `ops` body there): the extreme points of faces' trims along a direction
//! ([`Body::face_boundary_ends`]), whether a cylinder's generator meets trimmed faces
//! ([`Body::cylinder_generator_meets_faces`]), a planar face's loops' areas and openings
//! ([`Body::planar_boundary_openings`]) and whether blends made in one call kept to their
//! copies ([`Body::blends_kept_apart_from`]).
//!
//! The first two are scx's ports of the same solidcore reads ([`scx_bodyq::face_boundary_ends`],
//! [`scx_bodyq::cylinder_generator_meets_faces`]), exact on an edge of any curve. A planar face's
//! loops are read from scx's edge curves: lines and circles here, any other curve by scx's own area
//! of it ([`scx_curve::Curve::area_part`]).

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_geom::Aabb3;
use solidcraft_geom::prelude::*;
use solidcraft_math::det;
use solidcraft_values::{Plane, Vec3};

use crate::body::{Body, PointClass};
use crate::{KernelError, Result};

/// One use of an edge in a face's loop, in the loop's direction.
enum Piece {
    /// A straight edge from the first point to the second.
    Line(Vec3, Vec3),
    /// An arc of the circle `centre + radius (cos t x + sin t y)` from `from` to `to` (either
    /// way round).
    Arc { centre: Vec3, x: Vec3, y: Vec3, radius: f64, from: f64, to: f64 },
    /// Any other curve (an ellipse, a spline), from parameter `from` to `to` (either way round).
    Other { curve: scx_curve::Curve, from: f64, to: f64 },
}

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn xv(v: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

impl Body {
    /// The pieces of face `face`'s loops, each loop's uses in order and direction.
    fn boundary_pieces(&self, face: usize) -> Result<Vec<Vec<Piece>>> {
        let loops = self.topology().face_edge_loops(face).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
        let mut out = Vec::with_capacity(loops.len());
        for uses in loops {
            let mut pieces = Vec::with_capacity(uses.len());
            for (edge, forward) in uses {
                let e = edge as usize;
                let Some((curve, [t0, t1])) = self.edge_exact(e) else { continue };
                let (from, to) = if forward { (t0, t1) } else { (t1, t0) };
                let point =
                    |t: f64| crate::route::curves::curve_point(&curve, t).ok_or_else(|| KernelError::Invalid(format!("edge {e} does not evaluate")));
                pieces.push(match curve {
                    scx_curve::Curve::Line(_) => Piece::Line(point(from)?, point(to)?),
                    scx_curve::Curve::Circle(c) => {
                        let f = c.frame();
                        Piece::Arc {
                            centre: v3(f.origin()),
                            x: xv(f.x().as_vec()),
                            y: xv(f.y().as_vec()) * c.sense().sign(),
                            radius: c.radius().mm(),
                            from,
                            to,
                        }
                    }
                    _ => Piece::Other { curve, from, to },
                });
            }
            out.push(pieces);
        }
        Ok(out)
    }

    /// Two extreme points of the exact trim curves of `faces` in the direction `axis`: the
    /// lowest and the highest along it. `None` when the faces have no boundary curve. Main's
    /// router asks solidcore's `measure::Body::face_boundary_ends` (each edge's
    /// `Curve::directional_ends`); scx's port of it is [`scx_bodyq::face_boundary_ends`]
    /// (each edge's `Curve::ends_along`), read here, so an edge of any curve (the intersection
    /// of a hole with a shaft) gives its exact extremes.
    ///
    /// # Errors
    /// A mesh body, a face the body does not have, an axis with no direction, or an edge whose
    /// extremes scx cannot prove.
    pub fn face_boundary_ends(&self, faces: &[usize], axis: Vec3) -> Result<Option<[Vec3; 2]>> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("face boundary ends need an exact body".into()));
        }
        let brep = self.scx()?;
        let ids = faces.iter().map(|&f| self.face_id(f)).collect::<Result<Vec<_>>>()?;
        // The guard spends the token's work limit when the read runs out of it (`within_polls`).
        let (mut budget, stop) = (crate::scx::budget(), crate::scx::call_stop());
        let ends = scx_bodyq::face_boundary_ends(brep, &ids, crate::scx::vector([axis.x, axis.y, axis.z]), &mut budget, &stop)
            .map_err(|e| crate::body::bodyq_error("face boundary ends", e))?;
        Ok(ends.map(|ends| ends.map(v3)))
    }

    /// Whether the cylinder's generator through `through` along `axis` reaches the trimmed
    /// `faces` (the plane through the generator with normal `plane_normal` holds the cylinder's
    /// axis), each point read within `tolerance`. Main's router asks solidcore's
    /// `measure::Body::cylinder_generator_meets_faces`; scx's port of it is
    /// [`scx_bodyq::cylinder_generator_meets_faces`], read here: the rims' exact cuts of the
    /// plane on the generator first, then whether the generator between two cuts, or at one, lies
    /// on a face.
    ///
    /// # Errors
    /// A mesh body, a face the body does not have, a direction with no length, a tolerance that is
    /// not positive, or scx's refusal of the cuts or of a point on a face.
    pub fn cylinder_generator_meets_faces(&self, faces: &[usize], through: Vec3, axis: Vec3, plane_normal: Vec3, tolerance: f64) -> Result<bool> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("line on faces needs an exact body".into()));
        }
        let brep = self.scx()?;
        let ids = faces.iter().map(|&f| self.face_id(f)).collect::<Result<Vec<_>>>()?;
        // The guard spends the token's work limit when the read runs out of it (`within_polls`).
        let (mut budget, stop) = (crate::scx::budget(), crate::scx::call_stop());
        scx_bodyq::cylinder_generator_meets_faces(
            brep,
            &ids,
            crate::scx::point([through.x, through.y, through.z]),
            crate::scx::vector([axis.x, axis.y, axis.z]),
            crate::scx::vector([plane_normal.x, plane_normal.y, plane_normal.z]),
            scx_num::units::Length::from_mm(tolerance),
            &mut budget,
            &stop,
        )
        .map_err(|e| crate::body::bodyq_error("line on faces", e))
    }

    /// The loops of planar face `face` (on `plane`): each loop's area (mm²) and whether it bounds
    /// an opening, a point just inside it and `eps` above the face being outside the body. The
    /// largest loop first. An ellipse's or a spline's piece counts what it encloses with the plane's
    /// origin ([`scx_curve::Curve::area_part`]), so a rim of any curves is read (main's #11436).
    ///
    /// # Errors
    /// A face the body does not have, a rim curve whose area scx does not bound, or a point the
    /// kernel cannot classify.
    pub fn planar_boundary_openings(&self, face: usize, plane: &Plane, eps: f64) -> Result<Vec<(f64, bool)>> {
        let n = plane.x.cross(plane.y).normalized().ok_or_else(|| KernelError::Invalid("rim plane".into()))?;
        let local = |p: Vec3| {
            let d = p - plane.origin;
            (d.dot(plane.x), d.dot(plane.y))
        };
        let cross = |a: Vec3, b: Vec3| {
            let ((ax, ay), (bx, by)) = (local(a), local(b));
            ax * by - ay * bx
        };
        let mut result = Vec::new();
        for pieces in self.boundary_pieces(face)? {
            // Twice the signed area: the chords' cross products and each arc's segment.
            let mut twice: f64 = 0.0;
            let mut mids: Vec<(Vec3, Vec3)> = Vec::new();
            for piece in pieces {
                match piece {
                    Piece::Line(a, b) => {
                        twice += cross(a, b);
                        mids.push(((a + b) * 0.5, b - a));
                    }
                    Piece::Arc { centre, x, y, radius, from, to } => {
                        let at = |t: f64| centre + (x * det::cos(t) + y * det::sin(t)) * radius;
                        let sweep = to - from;
                        let t = (from + to) * 0.5;
                        twice += cross(at(from), at(to)) + radius * radius * (sweep - det::sin(sweep)) * x.cross(y).dot(n);
                        mids.push((at(t), (y * det::cos(t) - x * det::sin(t)) * sweep));
                    }
                    Piece::Other { curve, from, to } => {
                        let unread = |what: &str| KernelError::Failed(format!("rim edge: {what}"));
                        let over = scx_num::extent1d::Extent1d::new(from.min(to), from.max(to)).ok_or_else(|| unread("its ends are not finite"))?;
                        let about = scx_num::vector3d::Point3::new(plane.origin.x, plane.origin.y, plane.origin.z);
                        let part = curve.area_part(about, over).ok_or_else(|| unread("the area inside it could not be worked out"))?;
                        // Run the other way, a curve encloses the same the other way round.
                        let way = if from <= to { 1.0 } else { -1.0 };
                        twice += xv(part.twice_area).dot(n) * way;
                        let (mid, along) = crate::bridge::curve_derivs(&curve, (from + to) * 0.5).ok_or_else(|| unread("it does not evaluate"))?;
                        mids.push((mid, along * way));
                    }
                }
            }
            let sign: f64 = if twice < 0.0 { -1.0 } else { 1.0 };
            let mut opening = false;
            for (mid, tangent) in mids.into_iter().take(3) {
                let Some(t) = tangent.normalized() else { continue };
                let probe = mid + n.cross(t) * (sign * eps) + n * eps;
                if self.classify_point(probe)? == PointClass::Outside {
                    opening = true;
                    break;
                }
            }
            result.push((twice.abs() * 0.5, opening));
        }
        result.sort_by(|a, b| b.0.total_cmp(&a.0));
        Ok(result)
    }

    /// Whether blends made in one call on `before`, giving this body, kept to their copies
    /// (#6478): every group of faces they added or changed lies near the picks of exactly one
    /// copy (`copies`, each copy's pick points), judged from both bodies' face boxes within the
    /// larger tolerance. Where the loose boxes of [`Body::face_boxes`] do not show the copies apart and
    /// the blend's size is given (`reach`), this body's faces that meet by them are judged again by
    /// their tight boxes, each widened by `reach`: the faces must stay well clear of each other, not
    /// merely miss. Without `reach` the loose boxes decide. `false` when either body gives no face boxes.
    #[must_use]
    pub fn blends_kept_apart_from(&self, before: &Body, copies: &[Vec<Vec3>], reach: Option<f64>) -> bool {
        let (Some(old), Some(new)) = (before.face_boxes(), self.face_boxes()) else { return false };
        blends_kept_apart(&old, &new, copies, self.tolerance().max(before.tolerance()), |f| {
            let (reach, id) = (reach?, self.face_id(f).ok()?);
            let found = crate::scx::with_cx(|cx| scx_bodyq::tight_boxes(self.scx().ok()?, scx_brep::Entity::Face(id), cx).ok())?;
            let (lo, hi) = (found.outer.min(), found.outer.max());
            Some(Aabb3 { min: v3(lo), max: v3(hi) }.inflated(reach))
        })
    }
}

/// Whether the faces a set of blends added or changed fall in groups that each lie near the picks
/// of exactly one copy.
///
/// `old` and `new` are the boxes of every face of the body before and after the blends, and
/// `copies` holds each copy's pick points, which lie on the edges it blends. A face of `new` whose
/// box matches an unused box of `old` within `tol` (a box worked out again from a rebuilt body may
/// differ in its last bits) is one the blends left alone. The others, each widened by `tol`, are
/// grouped with every one whose widened box meets theirs. A blend changes only the faces about its
/// edges, so two copies whose blends met would share a face, an edge or a vertex in `new`, and
/// their faces would fall in one group: the boxes hold their faces, so groups apart hold blends
/// apart.
///
/// `old` and `new` may be loose boxes: a turned circle boxed by its control points reaches up
/// to √2 times its radius, so two blends that stay apart can have boxes that meet. Where the
/// loose boxes do not show the copies apart, the faces are grouped once more, and two whose
/// boxes meet are joined only if their tight boxes meet too. `tight` gives the tight box of the
/// face at a place in `new`, or `None` where it has none (the pair then stays joined). Faces
/// that share an edge or a vertex have tight boxes that meet, so blends that meet stay in one
/// group. Which copies a face lies near is judged from the boxes of `new` both times.
///
/// `false` when a group lies within `tol` of two copies' picks, or of none (a change no copy
/// explains); `true` otherwise, also when nothing changed. Both the matching and the grouping sort
/// the boxes along x and sweep them, so the cost is about `n log n` for `n` faces when the boxes
/// do not pile up along x. (main's `cad_geom::blend_groups::blends_kept_apart`)
fn blends_kept_apart(old: &[Aabb3], new: &[Aabb3], copies: &[Vec<Vec3>], tol: f64, mut tight: impl FnMut(usize) -> Option<Aabb3>) -> bool {
    let (places, changed): (Vec<usize>, Vec<Aabb3>) = changed_boxes(old, new, tol).into_iter().unzip();
    let loose = groups_of_meeting(&changed, |_, _| true);
    if one_copy_each(&changed, &loose, copies, tol) {
        return true;
    }
    // Each changed face's tight box, widened as the loose one is; asked for once, when needed.
    let mut known: BTreeMap<usize, Option<Aabb3>> = BTreeMap::new();
    let mut tight_of = |i: usize| *known.entry(i).or_insert_with(|| places.get(i).and_then(|&f| tight(f)).map(|b| b.inflated(tol)));
    let groups = groups_of_meeting(&changed, |i, j| match (tight_of(i), tight_of(j)) {
        (Some(a), Some(b)) => a.meets(&b),
        _ => true,
    });
    one_copy_each(&changed, &groups, copies, tol)
}

/// Whether every group of `changed` faces, `groups` naming the group of each, lies within `tol`
/// of the picks of one copy of `copies`, and of no other's.
fn one_copy_each(changed: &[Aabb3], groups: &[usize], copies: &[Vec<Vec3>], tol: f64) -> bool {
    // The copy each group lies near: one at most, and at least one.
    let mut owner: BTreeMap<usize, Option<usize>> = BTreeMap::new();
    for (b, group) in changed.iter().zip(groups.iter()) {
        let near: BTreeSet<usize> =
            copies.iter().enumerate().filter(|(_, picks)| picks.iter().any(|p| b.distance_to(*p) <= tol)).map(|(c, _)| c).collect();
        let slot = owner.entry(*group).or_insert(None);
        for c in near {
            match *slot {
                None => *slot = Some(c),
                Some(o) if o == c => {}
                Some(_) => return false,
            }
        }
    }
    owner.values().all(Option::is_some)
}

/// The boxes of `new` with no match in `old` within `tol`, each with its place in `new` and
/// widened by `tol`. Each box of `old` matches one box of `new` at most.
fn changed_boxes(old: &[Aabb3], new: &[Aabb3], tol: f64) -> Vec<(usize, Aabb3)> {
    let mut old: Vec<Aabb3> = old.to_vec();
    old.sort_by(|a, b| a.min.x.total_cmp(&b.min.x));
    let mut used = vec![false; old.len()];
    let same = |a: &Aabb3, b: &Aabb3| {
        let (ga, gb) = (a.inflated(tol), b.inflated(tol));
        ga.contains(b.min) && ga.contains(b.max) && gb.contains(a.min) && gb.contains(a.max)
    };
    let mut changed = Vec::new();
    for (place, b) in new.iter().enumerate() {
        // The old boxes that can match start within `grown` along x, and stop past it.
        let grown = b.inflated(tol);
        let from = old.partition_point(|o| o.min.x < grown.min.x);
        let found = old
            .iter()
            .zip(used.iter())
            .enumerate()
            .skip(from)
            .take_while(|(_, (o, _))| o.min.x <= grown.max.x)
            .find(|(_, (o, u))| !**u && same(o, b))
            .map(|(i, _)| i);
        match found.and_then(|i| used.get_mut(i)) {
            Some(u) => *u = true,
            None => changed.push((place, grown)),
        }
    }
    changed
}

/// For each box of `boxes`, the group it falls in: boxes that meet and that `joins` (asked with
/// their places) joins, directly or through others, share one group (a union-find over a sweep
/// along x). A group is named by one of its boxes' places.
pub(crate) fn groups_of_meeting(boxes: &[Aabb3], mut joins: impl FnMut(usize, usize) -> bool) -> Vec<usize> {
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| {
        let x = |i: usize| boxes.get(i).map_or(f64::INFINITY, |b| b.min.x);
        x(a).total_cmp(&x(b))
    });
    let mut parent: Vec<usize> = (0..boxes.len()).collect();
    for (k, &i) in order.iter().enumerate() {
        let Some(a) = boxes.get(i) else { continue };
        for &j in order.iter().skip(k + 1) {
            let Some(b) = boxes.get(j) else { continue };
            if b.min.x > a.max.x {
                break;
            }
            if a.meets(b) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                if ri == rj || !joins(i, j) {
                    continue;
                }
                if let Some(slot) = parent.get_mut(ri) {
                    *slot = rj;
                }
            }
        }
    }
    (0..boxes.len()).map(|i| root(&mut parent, i)).collect()
}

/// The root of `i` in the union-find `parent`, halving the path on the way.
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while let Some(&p) = parent.get(i) {
        if p == i {
            break;
        }
        let up = parent.get(p).copied().unwrap_or(p);
        if let Some(slot) = parent.get_mut(i) {
            *slot = up;
        }
        i = p;
    }
    i
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::{Loop2, Region2, Seg2, Vec2};

    fn cube(x: f64, y: f64, z: f64, size: f64) -> Aabb3 {
        Aabb3 { min: Vec3::new(x, y, z), max: Vec3::new(x + size, y + size, z + size) }
    }

    /// The loops of the top and of the bottom of a plate 10 high with the outline `segs`, each face's
    /// plane facing out of the plate.
    fn outlines(segs: Vec<Seg2>) -> [Vec<(f64, bool)>; 2] {
        let outline = Region2 { outer: Loop2 { segs }, holes: Vec::new() };
        let plate = crate::extrude(&Plane::XY, &[outline], 0.0, 10.0).unwrap().pop().unwrap();
        [(10.0, Vec3::Y), (0.0, -Vec3::Y)].map(|(z, y)| {
            let plane = Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y };
            let face = (0..plate.face_count())
                .find(|&f| plate.planar_face(f).is_some_and(|p| p.x.cross(p.y).z.abs() > 0.5 && (p.origin.z - z).abs() < 1e-9))
                .unwrap();
            plate.planar_boundary_openings(face, &plane, 0.01).unwrap()
        })
    }

    /// The loop of an ellipse with half axes 5 and 3, in four pieces, encloses 15π either way round
    /// and wherever it is in the plane; a point just inside it and above the plane is outside the
    /// plate.
    // Test change: main asks `cad_geom::profile::boundary_area_and_probes` of the drawn pieces; here
    // the loop is the one of a plate's top and, the other way round, of its bottom.
    #[test]
    fn a_boundary_of_ellipse_pieces_has_its_exact_area() {
        let quarter = |a: [f64; 2], apex: [f64; 2], b: [f64; 2]| Seg2::Conic {
            a: Vec2::new(40.0 + a[0], a[1] - 7.0),
            apex: Vec2::new(40.0 + apex[0], apex[1] - 7.0),
            b: Vec2::new(40.0 + b[0], b[1] - 7.0),
            w: std::f64::consts::FRAC_1_SQRT_2,
        };
        let round = vec![
            quarter([5.0, 0.0], [5.0, 3.0], [0.0, 3.0]),
            quarter([0.0, 3.0], [-5.0, 3.0], [-5.0, 0.0]),
            quarter([-5.0, 0.0], [-5.0, -3.0], [0.0, -3.0]),
            quarter([0.0, -3.0], [5.0, -3.0], [5.0, 0.0]),
        ];
        for loops in outlines(round) {
            let [(area, open)] = loops[..] else { panic!("one loop: {loops:?}") };
            assert!((area - 15.0 * std::f64::consts::PI).abs() < 1e-11, "{area}");
            assert!(open);
        }
    }

    /// A conic from (0, 0) to (10, 10) with its control point at (0, 10), closed by its chord. At
    /// weight 1 it is a parabola's segment, two thirds of the triangle of its controls (100/3).
    /// At weight `w` it is, with `k = sqrt(w² - 1)`, `50 (w² - w acosh(w) / k) / k²`: 49.99967 at
    /// 1000, where the arc hugs the triangle's legs.
    // Test change: asked of a plate's faces, as the test above.
    #[test]
    fn a_boundary_with_a_heavy_conic_has_its_exact_area() {
        let (a, apex, b) = (Vec2::new(0.0, 0.0), Vec2::new(0.0, 10.0), Vec2::new(10.0, 10.0));
        for w in [1.0f64, 20.0, 1000.0] {
            let k = w * w - 1.0;
            let want = if k == 0.0 { 100.0 / 3.0 } else { 50.0 * (w * w - w * det::acosh(w) / k.sqrt()) / k };
            for loops in outlines(vec![Seg2::Conic { a, apex, b, w }, Seg2::Line { a: b, b: a }]) {
                let [(area, _)] = loops[..] else { panic!("one loop: {loops:?}") };
                assert!((area - want).abs() < 1e-11, "{w}: {area} for {want}");
            }
        }
    }

    /// A tube of radii 5 and 4 cut at 45 degrees: its rim's loops are ellipses, `√2` times the
    /// circles' areas, and the inner one is an opening.
    #[test]
    fn a_sloped_rim_of_a_tube_has_one_opening() {
        let rod = |r: f64| crate::cylinder(Vec3::ZERO, Vec3::Z, r, 20.0).unwrap();
        let tube = crate::boolean(&rod(5.0), &rod(4.0), crate::BoolOp::Cut).unwrap().unwrap();
        let slope = Plane::from_normal(Vec3::new(0.0, 0.0, 10.0), Vec3::new(1.0, 0.0, 1.0)).unwrap();
        let sheet = Region2 {
            outer: Loop2::polygon(&[(-40.0, -40.0), (40.0, -40.0), (40.0, 40.0), (-40.0, 40.0)].map(|(x, y)| Vec2::new(x, y))),
            holes: Vec::new(),
        };
        let above = crate::extrude(&slope, &[sheet], 0.0, 60.0).unwrap().pop().unwrap();
        let cut = crate::boolean(&tube, &above, crate::BoolOp::Cut).unwrap().unwrap();
        let rim = cut.face_within(Vec3::new(4.5, 0.0, 5.5), 1e-6).unwrap().unwrap();
        let loops = cut.planar_boundary_openings(rim, &slope, 0.01).unwrap();
        let [(outer, _), (inner, open)] = loops[..] else { panic!("two loops: {loops:?}") };
        let of = |r: f64| std::f64::consts::PI * r * r * 2f64.sqrt();
        assert!((outer - of(5.0)).abs() < 1e-6 && (inner - of(4.0)).abs() < 1e-6, "{outer} {inner}");
        assert!(open);
    }

    /// The plate's top, unchanged, and two copies' rounds (two faces each), each about its own
    /// pick: kept apart. The same two copies' faces meeting (the second copy's round grown into
    /// the first's): not kept.
    #[test]
    fn blends_about_their_own_picks_are_apart_and_meeting_ones_are_not() {
        let tol = 1e-6;
        let top = Aabb3 { min: Vec3::new(0.0, 0.0, 10.0), max: Vec3::new(60.0, 20.0, 10.0) };
        let old = [top];
        let copies = vec![vec![Vec3::new(11.0, 10.0, 10.0)], vec![Vec3::new(23.0, 10.0, 10.0)]];
        let apart = [top, cube(10.0, 9.0, 9.0, 2.0), cube(10.5, 9.5, 9.0, 1.0), cube(22.0, 9.0, 9.0, 2.0)];
        assert!(blends_kept_apart(&old, &apart, &copies, tol, |_| None));
        let meeting = [top, cube(10.0, 9.0, 9.0, 2.0), cube(11.5, 9.0, 9.0, 11.0), cube(22.0, 9.0, 9.0, 2.0)];
        assert!(!blends_kept_apart(&old, &meeting, &copies, tol, |_| None));
    }

    /// A face whose box moved by less than the tolerance is one the blends left alone; moved by
    /// more, it is a change, and one near no copy's picks keeps the one-by-one path.
    #[test]
    fn a_box_within_the_tolerance_is_unchanged_and_an_unexplained_change_is_not_kept() {
        let tol = 1e-6;
        let wall = cube(100.0, 0.0, 0.0, 5.0);
        let copies = vec![vec![Vec3::new(1.0, 1.0, 1.0)]];
        let round = cube(0.0, 0.0, 0.0, 2.0);
        let nudged = cube(100.0 + 0.5e-6, 0.0, 0.0, 5.0);
        assert!(blends_kept_apart(&[wall], &[nudged, round], &copies, tol, |_| None));
        let moved = cube(100.1, 0.0, 0.0, 5.0);
        assert!(!blends_kept_apart(&[wall], &[moved, round], &copies, tol, |_| None));
    }

    /// No face changed (nothing to judge) is kept; a change with no copies is not.
    #[test]
    fn nothing_changed_is_kept() {
        let wall = cube(0.0, 0.0, 0.0, 5.0);
        assert!(blends_kept_apart(&[wall], &[wall], &[], 1e-6, |_| None));
        assert!(!blends_kept_apart(&[], &[wall], &[], 1e-6, |_| None));
    }

    /// Two copies' faces whose loose boxes meet are kept apart when their tight boxes do not,
    /// and not when the tight boxes meet too or one of the faces has none.
    #[test]
    fn loose_boxes_that_meet_are_judged_again_by_tight_ones() {
        let tol = 1e-6;
        let copies = vec![vec![Vec3::new(0.5, 0.5, 0.5)], vec![Vec3::new(5.5, 0.5, 0.5)]];
        let loose = [cube(0.0, 0.0, 0.0, 4.0), cube(3.0, 0.0, 0.0, 4.0)];
        let apart = [cube(0.0, 0.0, 0.0, 2.0), cube(5.0, 0.0, 0.0, 2.0)];
        let meeting = [cube(0.0, 0.0, 0.0, 4.0), cube(3.0, 0.0, 0.0, 4.0)];
        let judged = |tight: &[Aabb3]| blends_kept_apart(&[], &loose, &copies, tol, |f| tight.get(f).copied());
        assert!(judged(&apart));
        assert!(!judged(&meeting));
        assert!(!judged(&apart[..1]));
    }

    /// A shaft drilled through at 30° (the drawing tests' `inclined_hole`, #33916): the hole's
    /// wall is trimmed by two curves that are neither lines nor circles, read exactly. Its trims
    /// reach ±43/√3 along its axis from (0, 0, 30) (t cos 30° - 1.5 cos p = ±√(400 - 9 sin² p), at
    /// p = 0 and π), and its generators in the front view's plane lie on it.
    #[test]
    fn a_tilted_holes_trims_are_read_exactly() {
        let axis = Vec3::new(3f64.sqrt() / 2.0, 0.0, 0.5);
        let shaft = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, 20.0, 60.0).unwrap();
        let centre = Vec3::new(0.0, 0.0, 30.0);
        let hole = crate::cylinder(centre - axis * 40.0, axis, 3.0, 80.0).unwrap();
        let body = crate::boolean(&shaft, &hole, crate::BoolOp::Cut).unwrap().unwrap();
        let wall: Vec<usize> = (0..body.face_count())
            .filter(|&f| matches!(body.face_exact(f), Some(scx_surface::Surface::Cylinder(c)) if (c.radius().mm() - 3.0).abs() < 1e-9))
            .collect();
        assert!(!wall.is_empty());
        let [low, high] = body.face_boundary_ends(&wall, axis).unwrap().unwrap();
        let reach = 43.0 / 3f64.sqrt();
        let zone = body.tolerance();
        assert!(((high - centre).dot(axis) - reach).abs() <= zone && ((low - centre).dot(axis) + reach).abs() <= zone, "{low:?} {high:?}");
        let u = Vec3::new(-0.5, 0.0, 3f64.sqrt() / 2.0);
        for side in [3.0, -3.0] {
            assert!(body.cylinder_generator_meets_faces(&wall, centre + u * side, axis, Vec3::Y, 1e-6).unwrap(), "side {side}");
        }
    }

    /// A read that runs out of a work limit spends it, as every scx call under the limit does
    /// (`within_polls`): the cylinder's wall read for its ends and for a generator under a limit
    /// of 2 is refused and the limit is spent.
    #[test]
    fn a_boundary_read_past_its_work_limit_spends_it() {
        let body = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, 20.0, 60.0).unwrap();
        let wall: Vec<usize> = (0..body.face_count()).filter(|&f| matches!(body.face_exact(f), Some(scx_surface::Surface::Cylinder(_)))).collect();
        assert!(!wall.is_empty());
        let (ends, spent) = crate::stop::within_polls(2, || body.face_boundary_ends(&wall, Vec3::Z));
        assert!(spent && ends.is_err(), "{ends:?}");
        let (meets, spent) =
            crate::stop::within_polls(2, || body.cylinder_generator_meets_faces(&wall, Vec3::new(20.0, 0.0, 0.0), Vec3::Z, Vec3::Y, 1e-6));
        assert!(spent && meets.is_err(), "{meets:?}");
    }
}
