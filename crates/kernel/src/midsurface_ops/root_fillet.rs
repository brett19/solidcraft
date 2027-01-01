//! A concave round along the foot of a wall (a root fillet) put back to the sharp corner it was
//! rounded from: the sharp edge, the two strips that carry the walls' faces up to it, and the volume
//! between them and the round. Plain plane and line maths on scx's vectors, with scx's halfway-plane
//! line (`planes_meeting`).

use scx_num::units::Resolution;
use scx_num::vector3d::{Point3, UnitVec3, Vec3};

use super::{CylinderFace, Error, Line, OutwardPlane, Result, ap, av, fail, near, p3, planes_meeting, v3};

/// The corner volume behind a root fillet ([`root_fillet`], [`fillet_wedge_holds`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilletWedge {
    /// A point on the fillet cylinder's axis.
    pub axis_point: [f64; 3],
    /// The fillet cylinder's unit axis direction.
    pub axis: [f64; 3],
    /// The fillet cylinder's radius (positive).
    pub radius: f64,
    /// Foot of the cylinder axis on plane A's tangent line.
    pub q_a: [f64; 3],
    /// Unit outward normal of plane A.
    pub n_a: [f64; 3],
    /// Unit direction in plane A from `q_a` toward the sharp corner.
    pub v_a: [f64; 3],
    /// Foot of the cylinder axis on plane B's tangent line.
    pub q_b: [f64; 3],
    /// Unit outward normal of plane B.
    pub n_b: [f64; 3],
    /// Unit direction in plane B from `q_b` toward the sharp corner.
    pub v_b: [f64; 3],
    /// Start of the fillet's span along `axis` from `axis_point`.
    pub t_min: f64,
    /// End of the fillet's span along `axis` from `axis_point`.
    pub t_max: f64,
    /// The plane that ends it at the low end, facing out.
    pub end_lo: Option<OutwardPlane>,
    /// The plane that ends it at the high end, facing out.
    pub end_hi: Option<OutwardPlane>,
}

/// The sharp corner a root fillet was rounded from ([`root_fillet`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RootFillet {
    /// The sharp edge, where the two planes meet.
    pub sharp_edge: [[f64; 3]; 2],
    /// The strip on face A from its tangent edge up to `sharp_edge`.
    pub strip_a: [[f64; 3]; 4],
    /// The strip on face B from its tangent edge up to `sharp_edge`.
    pub strip_b: [[f64; 3]; 4],
    /// A point strictly inside `strip_a`.
    pub probe_a: [f64; 3],
    /// A point strictly inside `strip_b`.
    pub probe_b: [f64; 3],
    /// The middle of `sharp_edge`.
    pub probe_corner: [f64; 3],
    /// How far each tangent edge lies from the sharp one.
    pub setback: f64,
    /// The sharp edge and the middle lines of strips A and B, each with its length.
    pub span_rays: [(Line, f64); 3],
    /// The corner volume behind the fillet.
    pub wedge: FilletWedge,
}

/// The most points one question reads.
const MAX_POINTS: usize = 1_000_000;

fn finite(v: &[f64; 3]) -> bool {
    v.iter().all(|c| c.is_finite())
}

fn unit(v: [f64; 3], why: &str) -> Result<UnitVec3> {
    if !finite(&v) {
        return Err(fail("a direction must be finite"));
    }
    v3(v).length_and_unit().map(|(_, u)| u).ok_or_else(|| fail(why))
}

/// `tol`, no finer than the kernel's own coincidence.
fn accepted(tol: f64) -> Result<f64> {
    if !(tol.is_finite() && tol >= 0.0) {
        return Err(fail("the tolerance must be finite and not negative"));
    }
    Ok(tol.max(Resolution::DEFAULT.zone().mm()))
}

/// Whether two directions are one line's within the angular tolerance.
fn parallel(a: UnitVec3, b: UnitVec3) -> bool {
    a.cross(*b).length() <= slight()
}

fn slight() -> f64 {
    scx_num::fmath::sin(scx_num::consts::PARALLEL_ANGLE_RAD)
}

/// A plane read once: a point of it and its unit normal.
#[derive(Clone, Copy)]
struct Flat {
    point: Point3,
    out: UnitVec3,
}

impl Flat {
    fn of(p: &OutwardPlane) -> Result<Self> {
        if !finite(&p.point) {
            return Err(fail("a plane's point must be finite"));
        }
        Ok(Self { point: p3(p.point), out: unit(p.outward, "a plane's normal has zero length")? })
    }

    /// How far out of it `p` lies.
    fn height(&self, p: Point3) -> f64 {
        p.distance_along(self.point, *self.out)
    }
}

fn checked(points: &[[f64; 3]]) -> Result<()> {
    if points.len() > MAX_POINTS {
        return Err(fail("too many points"));
    }
    if points.iter().all(finite) { Ok(()) } else { Err(fail("every point must be finite")) }
}

/// One wall's side of a fillet: its plane, the line the round leaves it along (through `foot`) and
/// how far along that line from `foot` its edge runs.
struct Leg {
    plane: Flat,
    foot: Point3,
    toward: UnitVec3,
    setback: f64,
    span: [f64; 2],
}

/// Whether the concave cylinder `cyl` is a root fillet between two planar faces, tangent to
/// `plane_a` along the straight `edge_a` and to `plane_b` along `edge_b`, and the sharp corner it
/// rounds; `None` when it isn't: a boss, not tangent all along within `tol`, planes that are
/// parallel, or an end nothing settles.
///
/// `end_planes` are the planes that cut its two ends, in either order, facing out. A plane that holds
/// both tangent edges' ends settles where the sharp edge ends; without one, only a square end is taken.
///
/// # Errors
/// Values that are not finite, a radius not above zero, a negative tolerance, a direction of zero
/// length.
pub fn root_fillet(
    cyl: &CylinderFace,
    plane_a: &OutwardPlane,
    edge_a: [[f64; 3]; 2],
    plane_b: &OutwardPlane,
    edge_b: [[f64; 3]; 2],
    end_planes: [Option<&OutwardPlane>; 2],
    tol: f64,
) -> Result<Option<RootFillet>> {
    let accept = accepted(tol)?;
    if !(finite(&cyl.axis_point) && cyl.radius.is_finite() && edge_a.iter().chain(&edge_b).all(finite)) {
        return Err(fail("the cylinder and the edges must be finite"));
    }
    if cyl.radius <= 0.0 {
        return Err(fail("the cylinder's radius must be positive"));
    }
    let axis = unit(cyl.axis, "the cylinder's axis has zero length")?;
    let (a, b) = (Flat::of(plane_a)?, Flat::of(plane_b)?);
    let ends = end_planes.into_iter().flatten().map(Flat::of).collect::<Result<Vec<_>>>()?;
    let along_both = [a, b].iter().all(|p| axis.dot(*p.out).abs() <= slight());
    if cyl.material_toward_axis || !along_both || parallel(a.out, b.out) {
        return Ok(None);
    }
    let (edge_a, edge_b) = (edge_a.map(p3), edge_b.map(p3));
    let [Some(length), Some(_)] = [edge_a, edge_b].map(|[p, q]| (q - p).length_and_unit().map(|(l, _)| l)) else { return Ok(None) };
    let Some(meet) = planes_meeting(plane_a, plane_b, &near(Resolution::DEFAULT.zone().mm(), length.max(1.0))?)? else { return Ok(None) };
    // The axis read beside the edges: a point of it far off would leave their spans no digits.
    let anchor = edge_a[0].midpoint(edge_a[1]).midpoint(edge_b[0].midpoint(edge_b[1]));
    let axis_point = p3(cyl.axis_point);
    let centre = axis_point + *axis * anchor.distance_along(axis_point, *axis);
    let beside = |p: Point3| centre + *axis * p.distance_along(centre, *axis);
    let touches = |plane: &Flat, c: Point3| (plane.height(c) - cyl.radius).abs() <= accept;
    let tangent = |plane: &Flat, edge: [Point3; 2]| {
        edge.iter().all(|p| {
            let c = beside(*p);
            plane.height(*p).abs() <= accept && touches(plane, c) && (*p - (c + *plane.out * -cyl.radius)).length() <= accept
        })
    };
    if !(centre.is_finite() && touches(&a, centre) && touches(&b, centre) && tangent(&a, edge_a) && tangent(&b, edge_b)) {
        return Ok(None);
    }
    let Some(along) = v3(meet.direction).length_and_unit().map(|(_, u)| if u.dot(*axis) < 0.0 { -u } else { u }) else { return Ok(None) };
    let on_meet = p3(meet.point);
    let corner = on_meet + *along * centre.distance_along(on_meet, *along);
    let at = |from: Point3, t: f64| from + *along * t;
    let leg = |plane: Flat, edge: [Point3; 2]| {
        let foot = centre.project_point_to_plane(plane.point, *plane.out);
        let (setback, toward) = (corner - foot).length_and_unit().filter(|(s, _)| *s > accept)?;
        let t = edge.map(|p| p.distance_along(foot, *along));
        let on = edge.iter().zip(t).all(|(p, t)| p.distance(at(foot, t)) <= accept);
        let span = [t[0].min(t[1]), t[0].max(t[1])];
        (on && span[1] - span[0] > accept).then_some(Leg { plane, foot, toward, setback, span })
    };
    let (Some(a), Some(b)) = (leg(a, edge_a), leg(b, edge_b)) else { return Ok(None) };
    // Where the sharp edge ends, `way` along it, and the plane that says so.
    let end = |k: usize, way: f64| {
        let (ta, tb) = (*a.span.get(k)?, *b.span.get(k)?);
        let (pa, pb) = (at(a.foot, ta), at(b.foot, tb));
        for plane in &ends {
            let lean = along.dot(*plane.out);
            if lean * way <= slight() || [pa, pb].iter().any(|p| plane.height(*p).abs() > accept) {
                continue;
            }
            let t = -plane.height(corner) / lean;
            let p = at(corner, t);
            if p.is_finite() && plane.height(p).abs() <= accept {
                return Some((t, Some(OutwardPlane { point: ap(p), outward: av(*plane.out) })));
            }
        }
        ((ta - tb).abs() <= accept).then_some((0.5 * (ta + tb), None))
    };
    let (Some((lo, end_lo)), Some((hi, end_hi))) = (end(0, -1.0), end(1, 1.0)) else { return Ok(None) };
    let sharp = [at(corner, lo), at(corner, hi)];
    if hi - lo <= accept || !sharp.iter().all(|p| [&a, &b].iter().all(|l| touches(&l.plane, beside(*p)))) {
        return Ok(None);
    }
    let edge = |l: &Leg| l.span.map(|t| at(l.foot, t));
    let middle = |l: &Leg| {
        let [e0, e1] = edge(l);
        [e0.midpoint(sharp[0]), e1.midpoint(sharp[1])]
    };
    let strip = |l: &Leg| {
        let [e0, e1] = edge(l);
        [e0, e1, sharp[1], sharp[0]].map(ap)
    };
    let ray = |[from, to]: [Point3; 2]| {
        let (length, direction) = (to - from).length_and_unit().filter(|(l, _)| l.is_finite() && *l > accept)?;
        Some((Line { point: ap(from), direction: av(*direction) }, length))
    };
    let (mid_a, mid_b) = (middle(&a), middle(&b));
    let (Some(ray_sharp), Some(ray_a), Some(ray_b)) = (ray(sharp), ray(mid_a), ray(mid_b)) else { return Ok(None) };
    let shift = corner.distance_along(centre, *along);
    let wedge = FilletWedge {
        axis_point: ap(centre),
        axis: av(*along),
        radius: cyl.radius,
        q_a: ap(a.foot),
        n_a: av(*a.plane.out),
        v_a: av(*a.toward),
        q_b: ap(b.foot),
        n_b: av(*b.plane.out),
        v_b: av(*b.toward),
        t_min: a.span[0].min(b.span[0]).min(lo) + shift,
        t_max: a.span[1].max(b.span[1]).max(hi) + shift,
        end_lo,
        end_hi,
    };
    Ok(Some(RootFillet {
        sharp_edge: sharp.map(ap),
        strip_a: strip(&a),
        strip_b: strip(&b),
        probe_a: ap(mid_a[0].midpoint(mid_a[1])),
        probe_b: ap(mid_b[0].midpoint(mid_b[1])),
        probe_corner: ap(sharp[0].midpoint(sharp[1])),
        setback: 0.5 * (a.setback + b.setback),
        span_rays: [ray_sharp, ray_a, ray_b],
        wedge,
    }))
}

/// The two planes that cut a round's two ends, from the faces beside its end edges, each with points
/// of that edge: `Some` only when every point lies on its face's plane within `tol` and together they
/// are two planes exactly (faces in one plane facing one way are one).
///
/// # Errors
/// Too many points, values that are not finite, a negative tolerance, a normal of zero length; a stop.
pub fn fillet_end_planes(ends: &[(OutwardPlane, Vec<[f64; 3]>)], tol: f64) -> Result<Option<[OutwardPlane; 2]>> {
    let accept = accepted(tol)?;
    if ends.len() > super::MAX_SHEETS || ends.iter().map(|(_, points)| points.len()).sum::<usize>() > MAX_POINTS {
        return Err(fail("too many end edges or points"));
    }
    let mut read = Vec::with_capacity(ends.len());
    for (plane, points) in ends {
        checked(points)?;
        read.push((Flat::of(plane)?, points));
    }
    let mut planes: Vec<Flat> = Vec::new();
    for (plane, points) in read {
        if crate::watch::cancelled() {
            return Err(Error::stop("end planes: cancelled"));
        }
        if points.iter().any(|p| plane.height(p3(*p)).abs() > accept) {
            return Ok(None);
        }
        let same = |q: &Flat| q.out.dot(*plane.out) > 0.0 && parallel(q.out, plane.out) && q.height(plane.point).abs() <= accept;
        if !planes.iter().any(same) {
            planes.push(plane);
        }
    }
    let back = |p: &Flat| OutwardPlane { point: ap(p.point), outward: av(*p.out) };
    Ok(match planes.as_slice() {
        [lo, hi] => Some([back(lo), back(hi)]),
        _ => None,
    })
}

/// A wedge read once.
struct Wedge {
    axis_point: Point3,
    axis: UnitVec3,
    radius: f64,
    span: [f64; 2],
    /// The walls, and the planes square to them through the axis: the volume lies out of each.
    walls: [Flat; 2],
    past: [Flat; 2],
    ends: Vec<Flat>,
}

impl Wedge {
    fn of(w: &FilletWedge) -> Result<Self> {
        if !(finite(&w.axis_point) && w.radius.is_finite() && w.t_min.is_finite() && w.t_max.is_finite()) {
            return Err(fail("the fillet wedge must be finite"));
        }
        if w.radius <= 0.0 || w.t_max < w.t_min {
            return Err(fail("the fillet wedge's radius must be positive and its span in order"));
        }
        let flat = |point, outward| Flat::of(&OutwardPlane { point, outward });
        Ok(Self {
            axis_point: p3(w.axis_point),
            axis: unit(w.axis, "the axis has zero length")?,
            radius: w.radius,
            span: [w.t_min, w.t_max],
            walls: [flat(w.q_a, w.n_a)?, flat(w.q_b, w.n_b)?],
            past: [flat(w.q_a, w.v_a)?, flat(w.q_b, w.v_b)?],
            ends: [w.end_lo, w.end_hi].iter().flatten().map(Flat::of).collect::<Result<_>>()?,
        })
    }

    /// Where along the axis `p` lies, and how far from it.
    fn along_and_off_axis(&self, p: Point3) -> (f64, f64) {
        let from: Vec3 = p - self.axis_point;
        let t = from.dot(*self.axis);
        // Measured through its unit vector: a great radius squared is more than a number holds.
        (t, (from - *self.axis * t).length_and_unit().map_or(0.0, |(length, _)| length))
    }
}

/// Whether every one of `points` lies within `wedge`, give or take `slack`.
///
/// # Errors
/// Too many points, values that are not finite, a negative slack, a wedge of no radius or span.
pub fn fillet_wedge_holds(wedge: &FilletWedge, points: &[[f64; 3]], slack: f64) -> Result<bool> {
    if !(slack.is_finite() && slack >= 0.0) {
        return Err(fail("the slack is a finite length, zero or more"));
    }
    checked(points)?;
    let w = Wedge::of(wedge)?;
    Ok(points.iter().map(|p| p3(*p)).all(|p| {
        let (t, away) = w.along_and_off_axis(p);
        away >= w.radius - slack
            && t >= w.span[0] - slack
            && t <= w.span[1] + slack
            && w.walls.iter().chain(&w.past).all(|f| f.height(p) >= -slack)
            && w.ends.iter().all(|f| f.height(p) <= slack)
    }))
}

/// Whether any of `points` lies inside `wedge`, more than `margin` from its walls and its ends.
///
/// # Errors
/// As [`fillet_wedge_holds`], `margin` in place of the slack; a stop.
pub fn fillet_wedge_interior(wedge: &FilletWedge, points: &[[f64; 3]], margin: f64) -> Result<bool> {
    if !(margin.is_finite() && margin >= 0.0) {
        return Err(fail("the margin is a finite length, zero or more"));
    }
    if crate::watch::cancelled() {
        return Err(Error::stop("fillet wedge: cancelled"));
    }
    checked(points)?;
    let w = Wedge::of(wedge)?;
    Ok(points.iter().map(|p| p3(*p)).any(|p| {
        let (t, away) = w.along_and_off_axis(p);
        away >= w.radius
            && t > w.span[0] + margin
            && t < w.span[1] - margin
            && w.walls.iter().all(|f| f.height(p) > margin)
            && w.past.iter().all(|f| f.height(p) >= 0.0)
            && w.ends.iter().all(|f| f.height(p) < -margin)
    }))
}

/// Whether a root fillet's `sharp_edge` runs parallel to the joint between `joint_ends` and beside it
/// for more than `tol`.
///
/// # Errors
/// Ends that are not finite, or a negative tolerance.
pub fn sharp_edge_meets_joint(sharp_edge: [[f64; 3]; 2], joint_ends: [[f64; 3]; 2], tol: f64) -> Result<bool> {
    let accept = accepted(tol)?;
    if !sharp_edge.iter().chain(&joint_ends).all(finite) {
        return Err(fail("the ends of the edge and the joint must be finite"));
    }
    let ([s0, s1], [j0, j1]) = (sharp_edge.map(p3), joint_ends.map(p3));
    let long = |p: Point3, q: Point3| (q - p).length_and_unit().filter(|(l, _)| l.is_finite() && *l > accept);
    let (Some((length, along)), Some((_, sharp))) = (long(j0, j1), long(s0, s1)) else { return Ok(false) };
    if !parallel(sharp, along) {
        return Ok(false);
    }
    let (a, b) = (s0.distance_along(j0, *along), s1.distance_along(j0, *along));
    Ok(a.max(b).min(length) - a.min(b).max(0.0) > accept)
}

#[cfg(test)]
mod tests {
    use super::*;

    const Y: [f64; 3] = [0.0, 1.0, 0.0];

    fn plane(point: [f64; 3], outward: [f64; 3]) -> OutwardPlane {
        OutwardPlane { point, outward }
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        p3(a).distance(p3(b)) < 1e-9
    }

    /// An inside round of radius 2 about the axis through `axis_point` along `axis`.
    fn round(axis_point: [f64; 3], axis: [f64; 3]) -> CylinderFace {
        CylinderFace { axis_point, axis, radius: 2.0, material_toward_axis: false }
    }

    /// A floor's top at z = 4 and a rib's side at x = 28.5, each with the edge an R2 round leaves
    /// it along, from y = 0 to `long`.
    fn foot(long: f64) -> (OutwardPlane, [[f64; 3]; 2], OutwardPlane, [[f64; 3]; 2]) {
        (
            plane([0.0, 0.0, 4.0], [0.0, 0.0, 1.0]),
            [[26.5, 0.0, 4.0], [26.5, long, 4.0]],
            plane([28.5, 0.0, 10.0], [-1.0, 0.0, 0.0]),
            [[28.5, 0.0, 6.0], [28.5, long, 6.0]],
        )
    }

    fn of_foot(cyl: &CylinderFace, long: f64) -> Option<RootFillet> {
        let (floor, edge_a, rib, edge_b) = foot(long);
        root_fillet(cyl, &floor, edge_a, &rib, edge_b, [None, None], 1e-4).unwrap()
    }

    /// The corner is (28.5, y, 4), 2 from either edge; the strips reach it, and the volume behind the
    /// round holds the corner and the round itself, not the air before it.
    #[test]
    fn a_root_fillet_gives_back_its_sharp_corner_its_strips_and_the_volume_behind_it() {
        let cyl = round([26.5, 0.0, 6.0], Y);
        let rf = of_foot(&cyl, 100.0).unwrap();
        assert!((rf.setback - 2.0).abs() < 1e-9, "{rf:?}");
        assert!(close(rf.sharp_edge[0], [28.5, 0.0, 4.0]) && close(rf.sharp_edge[1], [28.5, 100.0, 4.0]), "{rf:?}");
        assert!(close(rf.probe_a, [27.5, 50.0, 4.0]) && close(rf.probe_b, [28.5, 50.0, 5.0]), "{rf:?}");
        assert!(close(rf.probe_corner, [28.5, 50.0, 4.0]), "{rf:?}");
        for ((ray, length), from) in rf.span_rays.iter().zip([[28.5, 0.0, 4.0], [27.5, 0.0, 4.0], [28.5, 0.0, 5.0]]) {
            assert!((length - 100.0).abs() < 1e-9 && close(ray.point, from) && close(ray.direction, Y), "{rf:?}");
        }
        let s = 2.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(fillet_wedge_holds(&rf.wedge, &[[26.5 + s, 0.0, 6.0 - s], [28.5, 0.0, 4.0]], 1e-6), Ok(true));
        for outside in [[27.0, 0.0, 5.5], [10.0, 0.0, 2.0], [28.5, -1.0, 4.0]] {
            assert_eq!(fillet_wedge_holds(&rf.wedge, &[outside], 1e-6), Ok(false), "{outside:?}");
        }
        // On the corner, a wall or an end is no inside; before the round is air; behind it is inside:
        // (28.3, 50, 4.2) lies 2.55 from the axis.
        let edge = [[28.5, 50.0, 4.0], [27.5, 50.0, 4.0], [28.5, 50.0, 5.0], [28.2, 0.0, 4.3], [28.2, 100.0, 4.3], [27.0, 50.0, 5.5]];
        assert_eq!(fillet_wedge_interior(&rf.wedge, &edge, 1e-4), Ok(false));
        assert_eq!(fillet_wedge_interior(&rf.wedge, &[], 1e-4), Ok(false));
        assert_eq!(fillet_wedge_interior(&rf.wedge, &[[28.3, 50.0, 4.2]], 1e-4), Ok(true));
        assert!(fillet_wedge_interior(&rf.wedge, &[[28.3, 50.0, 4.2]], -1.0).is_err());
        assert!(fillet_wedge_holds(&rf.wedge, &[[f64::NAN, 0.0, 0.0]], 0.0).is_err());
    }

    /// A boss, a round off its tangent by half a millimetre and one whose axis leans out of it over
    /// the length are none. A point of the axis given far along it is the same round.
    #[test]
    fn a_round_that_is_not_tangent_all_along_is_no_root_fillet() {
        let cyl = round([26.5, 0.0, 6.0], Y);
        assert_eq!(of_foot(&CylinderFace { material_toward_axis: true, ..cyl }, 100.0), None);
        assert_eq!(of_foot(&round([26.0, 0.0, 6.0], Y), 100.0), None);
        assert_eq!(of_foot(&round([26.5, 0.0, 6.0], [0.001, 1.0, 0.0]), 100.0), None);
        let far = of_foot(&round([26.5, 1e16, 6.0], Y), 5.0).unwrap();
        assert!(close(far.sharp_edge[0], [28.5, 0.0, 4.0]) && close(far.sharp_edge[1], [28.5, 5.0, 4.0]), "{far:?}");
        let (floor, edge_a, rib, edge_b) = foot(100.0);
        assert!(root_fillet(&cyl, &floor, edge_a, &rib, edge_b, [None, None], -1.0).is_err());
    }

    /// Cut off aslant by y = x - z, the round's two edges start at y = 2 and y = -2 and the sharp one
    /// at 0: only the cut's plane says so.
    #[test]
    fn a_root_fillet_cut_off_aslant_ends_on_the_cut() {
        let cyl = round([2.0, 0.0, 2.0], Y);
        let (floor, rib) = (plane([0.0; 3], [0.0, 0.0, 1.0]), plane([0.0; 3], [1.0, 0.0, 0.0]));
        let (edge_a, edge_b) = ([[2.0, 2.0, 0.0], [2.0, 100.0, 0.0]], [[0.0, -2.0, 2.0], [0.0, 100.0, 2.0]]);
        assert_eq!(root_fillet(&cyl, &floor, edge_a, &rib, edge_b, [None, None], 1e-4), Ok(None));
        let (lo, hi) = (plane([0.0; 3], [1.0, -1.0, -1.0]), plane([0.0, 100.0, 0.0], Y));
        let rf = root_fillet(&cyl, &floor, edge_a, &rib, edge_b, [Some(&lo), Some(&hi)], 1e-4).unwrap().unwrap();
        assert!(close(rf.sharp_edge[0], [0.0; 3]) && close(rf.sharp_edge[1], [0.0, 100.0, 0.0]), "{rf:?}");
        assert!(close(rf.strip_a[0], [2.0, 2.0, 0.0]) && close(rf.strip_a[3], [0.0; 3]), "{rf:?}");
        assert!(close(rf.strip_b[0], [0.0, -2.0, 2.0]) && close(rf.strip_b[3], [0.0; 3]), "{rf:?}");
        assert_eq!(fillet_wedge_holds(&rf.wedge, &[[0.0; 3]], 1e-6), Ok(true));
        assert_eq!(fillet_wedge_holds(&rf.wedge, &[[0.0, -1.0, 0.0]], 1e-6), Ok(false));
    }

    /// Between walls whose normals lie at `c = cos`, the edges lie r sqrt((1 - c) / (1 + c)) from the
    /// corner: a floor against one 5 degrees off it, and against a rib drafted 3 degrees.
    #[test]
    fn the_setback_follows_the_angle_between_the_walls() {
        for (sin, cos) in [5.0, 87.0].map(|d: f64| scx_num::fmath::sin_cos(d * std::f64::consts::PI / 180.0)) {
            let out = [-sin, 0.0, cos];
            let away = 2.0 / (1.0 + cos);
            let axis_point = [-sin * away, 0.0, (1.0 + cos) * away];
            let foot = |n: [f64; 3], y: f64| [axis_point[0] - 2.0 * n[0], y, axis_point[2] - 2.0 * n[2]];
            let up = [0.0, 0.0, 1.0];
            let edge = |n| [foot(n, 0.0), foot(n, 20.0)];
            let got = root_fillet(&round(axis_point, Y), &plane([0.0; 3], up), edge(up), &plane([0.0; 3], out), edge(out), [None, None], 1e-4);
            let rf = got.unwrap().unwrap();
            let want = 2.0 * scx_num::vector3d::sqrt((1.0 - cos) / (1.0 + cos));
            assert!((rf.setback - want).abs() < 1e-9 && close(rf.sharp_edge[0], [0.0; 3]), "{rf:?}");
        }
    }

    /// The corner lies r sqrt 2 from the axis and the middle between them r / sqrt 2, however great
    /// the radius.
    #[test]
    fn the_volume_behind_a_round_is_read_at_any_radius() {
        for r in [2.0, 1e155] {
            let wedge = FilletWedge {
                axis_point: [r, r, 0.0],
                axis: [0.0, 0.0, 1.0],
                radius: r,
                q_a: [r, 0.0, 0.0],
                n_a: [0.0, 1.0, 0.0],
                v_a: [-1.0, 0.0, 0.0],
                q_b: [0.0, r, 0.0],
                n_b: [1.0, 0.0, 0.0],
                v_b: [0.0, -1.0, 0.0],
                t_min: 0.0,
                t_max: 10.0,
                end_lo: None,
                end_hi: None,
            };
            assert_eq!(fillet_wedge_holds(&wedge, &[[0.5 * r, 0.5 * r, 5.0]], 0.0), Ok(false), "{r}");
            assert_eq!(fillet_wedge_holds(&wedge, &[[0.0, 0.0, 5.0]], 0.0), Ok(true), "{r}");
        }
    }

    #[test]
    fn two_end_planes_are_told_from_one_and_from_three() {
        let lo = (plane([0.0; 3], [0.0, -2.0, 0.0]), vec![[26.5, 0.0, 4.0], [28.5, 0.0, 6.0]]);
        let again = (plane([10.0, 0.0, 5.0], [0.0, -1.0, 0.0]), lo.1.clone());
        let hi = (plane([0.0, 100.0, 0.0], Y), vec![[26.5, 100.0, 4.0], [28.5, 100.0, 6.0]]);
        let third = (plane([0.0, 50.0, 0.0], [1.0, 0.0, 0.0]), vec![[0.0, 50.0, 0.0]]);
        let [a, b] = fillet_end_planes(&[lo.clone(), again, hi.clone()], 1e-4).unwrap().unwrap();
        assert!(close(a.outward, [0.0, -1.0, 0.0]) && close(b.outward, Y));
        assert_eq!(fillet_end_planes(std::slice::from_ref(&lo), 1e-4), Ok(None));
        assert_eq!(fillet_end_planes(&[lo.clone(), hi.clone(), third], 1e-4), Ok(None));
        assert_eq!(fillet_end_planes(&[(lo.0, vec![[26.5, 1.0, 4.0]]), hi.clone()], 1e-4), Ok(None));
        // One plane seen from its two sides is two ends.
        assert!(matches!(fillet_end_planes(&[lo.clone(), (plane([0.0; 3], Y), lo.1.clone())], 1e-4), Ok(Some(_))));
        assert!(fillet_end_planes(&[lo.clone(), hi], -1.0).is_err());
        assert!(fillet_end_planes(&[(plane([0.0; 3], [0.0; 3]), lo.1.clone())], 1e-4).is_err());
        assert!(fillet_end_planes(&[(lo.0, vec![[f64::NAN, 0.0, 0.0]])], 1e-4).is_err());
    }

    #[test]
    fn a_sharp_edge_meets_the_joint_it_runs_beside() {
        let joint = [[28.5, 0.0, 2.0], [28.5, 100.0, 2.0]];
        let meets = |from: [f64; 3], to: [f64; 3]| sharp_edge_meets_joint([from, to], joint, 1e-4);
        assert_eq!(meets([28.5, 10.0, 4.0], [28.5, 90.0, 4.0]), Ok(true));
        assert_eq!(meets([28.5, 90.0, 4.0], [28.5, 10.0, 4.0]), Ok(true));
        assert_eq!(meets([28.5, 110.0, 4.0], [28.5, 150.0, 4.0]), Ok(false));
        assert_eq!(meets([0.0, 50.0, 4.0], [100.0, 50.0, 4.0]), Ok(false));
        assert_eq!(meets([28.5, 50.0, 4.0], [28.5, 50.0, 4.0]), Ok(false));
        assert!(meets([f64::NAN, 0.0, 0.0], joint[1]).is_err());
        assert!(sharp_edge_meets_joint(joint, joint, -1.0).is_err());
    }
}
