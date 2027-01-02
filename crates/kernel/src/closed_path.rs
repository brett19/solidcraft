//! Where a sweep starts along a path that meets the profile's plane more than once, and which way it
//! runs (behaviour decision 316).

use crate::build::PathSeg;
use crate::point_path::{PathPiece, PointPath, SpaceBezier};
use solidcraft_geom::bspline::HPoint;
use solidcraft_geom::prelude::*;
use solidcraft_values::{Plane, Vec3};

/// Places each segment is read at, to find where it crosses the profile's plane.
const SAMPLES: usize = 64;

/// How far apart a closed path's ends may be: the sketches' tolerance for a joint.
const CLOSES: f64 = 1e-5;

/// Where the path meets the profile's plane.
#[derive(Clone, Copy, Debug)]
enum Meets {
    /// At the start of this segment.
    Joint(usize),
    /// Inside this segment, at this parameter of it.
    Inside(usize, f64),
}

/// The path `segs` as a sweep of `profile` runs it: a closed one begun where it crosses `profile`
/// nearest `centre`, the middle of what is drawn there, and run in the direction that leaves that
/// plane. So the sweep starts at the profile, and does not depend on the curve the path is listed
/// from or the way round.
///
/// At a corner with one side in the plane the path runs along the other. Where both sides leave the
/// plane it runs along the one more square to it, or, both alike, as it is listed: the same shape
/// either way. A crossing inside a segment splits it, and the path keeps its direction. Of two
/// crossings equally near, the one first along the plane's x, then its y.
///
/// An open path with both ends in the plane, such as a U with the profile on its last leg, starts
/// at the end nearer the profile. Any other open path is swept as it is listed, from wherever the
/// profile's plane crosses it: `None`. `None` too for a closed path that doesn't cross the plane.
pub fn path_at_profile(segs: &[PathSeg], profile: &Plane, centre: Vec3) -> Option<Vec<PathSeg>> {
    let (first, last) = (segs.first()?, segs.last()?);
    let size: f64 = segs.iter().filter_map(PathSeg::length).sum();
    if !centre.is_finite() || !(size > 0.0 && size.is_finite()) {
        return None;
    }
    let near = (size * 1e-6).max(1e-6);
    let height = |p: Vec3| profile.height(p);
    let (start, end) = (first.start(), last.end());
    if end.dist(start) > CLOSES {
        let other_end = height(start).abs() <= near && height(end).abs() <= near && end.dist(centre) + near < start.dist(centre);
        return other_end.then(|| segs.iter().rev().map(PathSeg::reversed).collect());
    }
    // Each segment's heights over the plane, and whether it runs in the plane.
    let heights: Vec<Vec<f64>> = segs
        .iter()
        .map(|s| (0..=SAMPLES).map(|i| point_at(s, i as f64 / SAMPLES as f64).map(height)).collect::<Option<Vec<f64>>>())
        .collect::<Option<_>>()?;
    let within: Vec<bool> = heights.iter().map(|h| h.iter().all(|h| h.abs() <= near)).collect();
    let n = segs.len();
    let before = |k: usize| (k + n - 1) % n;
    let mut found: Vec<(Meets, Vec3)> = Vec::new();
    for (k, seg) in segs.iter().enumerate() {
        if within[k] {
            if !within[before(k)] {
                found.push((Meets::Joint(k), seg.start()));
            }
            continue;
        }
        if height(seg.start()).abs() <= near {
            found.push((Meets::Joint(k), seg.start()));
        }
        for (i, h) in heights[k].windows(2).enumerate() {
            let &[h0, h1] = h else { continue };
            if h0 * h1 > 0.0 || h0 == h1 || (h0 == 0.0 && i > 0) {
                continue;
            }
            let (mut lo, mut hi) = (i as f64 / SAMPLES as f64, (i + 1) as f64 / SAMPLES as f64);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if (height(point_at(seg, mid)?) < 0.0) == (h0 < h1) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let t = 0.5 * (lo + hi);
            let at = point_at(seg, t)?;
            // A crossing at an end is that joint's: split a hair beside it, the path would have a
            // piece too short to sweep.
            if at.dist(seg.start()) > near && at.dist(seg.end()) > near {
                found.push((Meets::Inside(k, t), at));
            }
        }
    }
    let nearer = |a: Vec3, b: Vec3| {
        let (da, db) = (a.dist(centre), b.dist(centre));
        if (da - db).abs() > near {
            return da < db;
        }
        let (a, b) = (profile.to_local(a), profile.to_local(b));
        if (a.x - b.x).abs() > near { a.x < b.x } else { a.y < b.y }
    };
    let (meets, _) = found.into_iter().reduce(|best, next| if nearer(next.1, best.1) { next } else { best })?;
    let from = |k: usize| segs.iter().cycle().skip(k % n).take(n).copied();
    let normal = profile.normal();
    Some(match meets {
        Meets::Joint(k) => {
            let (arriving, leaving) = (before(k), k);
            let back = match (within[arriving], within[leaving]) {
                (false, true) => true,
                (true, false) => false,
                _ => {
                    let (_, t_in) = segs[arriving].tangents()?;
                    let (t_out, _) = segs[leaving].tangents()?;
                    t_in.dot(normal).abs() > t_out.dot(normal).abs() + 1e-6
                }
            };
            if back { from(k).collect::<Vec<_>>().iter().rev().map(PathSeg::reversed).collect() } else { from(k).collect() }
        }
        Meets::Inside(k, t) => {
            let [head, tail] = split(&segs[k], t)?;
            std::iter::once(tail).chain(from(k + 1).take(n - 1)).chain(std::iter::once(head)).collect()
        }
    })
}

/// [`path_at_profile`] for a path through 3D sketch curves. `None` too where a curve is known only
/// as points.
pub fn point_path_at_profile(path: &PointPath, profile: &Plane, centre: Vec3) -> Option<PointPath> {
    let mut segs = Vec::new();
    for piece in &path.pieces {
        segs.extend(piece.spans().ok()??);
    }
    Some(PointPath { pieces: vec![PathPiece::Segs(path_at_profile(&segs, profile, centre)?)] })
}

/// The point of `seg` at `t` (0 to 1), the parameter [`split`] splits it at.
fn point_at(seg: &PathSeg, t: f64) -> Option<Vec3> {
    match seg {
        PathSeg::Line { a, b } => Some(a.lerp(*b, t)),
        PathSeg::Curve { plane, seg } => Some(plane.to_world(seg.point_at(t))),
        PathSeg::Bezier(b) => b.point(t),
        PathSeg::Arc { .. } | PathSeg::Helix { .. } => seg.along(t).map(|(p, _)| p),
    }
    .filter(|p| p.is_finite())
}

/// `seg` in two at `t` (0 to 1).
fn split(seg: &PathSeg, t: f64) -> Option<[PathSeg; 2]> {
    let at = point_at(seg, t)?;
    Some(match *seg {
        PathSeg::Line { a, b } => [PathSeg::Line { a, b: at }, PathSeg::Line { a: at, b }],
        PathSeg::Arc { a, center, axis, angle } => {
            [PathSeg::Arc { a, center, axis, angle: angle * t }, PathSeg::Arc { a: at, center, axis, angle: angle * (1.0 - t) }]
        }
        PathSeg::Helix { a, center, axis, angle, rise } => {
            [PathSeg::Helix { a, center, axis, angle: angle * t, rise }, PathSeg::Helix { a: at, center, axis, angle: angle * (1.0 - t), rise }]
        }
        PathSeg::Curve { plane, seg } => {
            let (head, tail) = seg.split_at(t);
            [PathSeg::Curve { plane, seg: head }, PathSeg::Curve { plane, seg: tail }]
        }
        PathSeg::Bezier(b) => {
            // de Casteljau: the first and the last point of each step are the two parts' controls.
            let mut row: Vec<HPoint> = b.ctrl().to_vec();
            let (mut head, mut tail) = (Vec::new(), Vec::new());
            while let (Some(&first), Some(&last)) = (row.first(), row.last()) {
                head.push(first);
                tail.push(last);
                row = row.windows(2).map(|w| w[0] * (1.0 - t) + w[1] * t).collect();
            }
            tail.reverse();
            [PathSeg::Bezier(SpaceBezier::new(&head)?), PathSeg::Bezier(SpaceBezier::new(&tail)?)]
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    /// The sides of the polygon `c`, from its corner `k`, backwards when `back`.
    fn round(c: &[Vec3], k: usize, back: bool) -> Vec<PathSeg> {
        let n = c.len();
        let at = |i: usize| c[if back { (k + n * n - i) % n } else { (k + i) % n }];
        (0..n).map(|i| PathSeg::Line { a: at(i), b: at(i + 1) }).collect()
    }

    fn ends(path: &[PathSeg]) -> Vec<Vec3> {
        path.iter().map(PathSeg::start).collect()
    }

    /// Rectangle 40 x 30, the profile's plane x = 0 along one side: from (0, 0) the path runs to
    /// (40, 0), from (0, 30) to (40, 30), however it is listed.
    #[test]
    fn a_closed_path_starts_at_the_profile_and_leaves_its_plane() {
        let c = [v(0.0, 0.0), v(40.0, 0.0), v(40.0, 30.0), v(0.0, 30.0)];
        let plane = Plane::new(v(0.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
        for k in 0..4 {
            for back in [false, true] {
                let path = round(&c, k, back);
                let near = path_at_profile(&path, &plane, v(0.0, -2.0)).unwrap();
                assert_eq!(ends(&near), [c[0], c[1], c[2], c[3]], "from {k}, back {back}");
                let far = path_at_profile(&path, &plane, v(0.0, 33.0)).unwrap();
                assert_eq!(ends(&far), [c[3], c[2], c[1], c[0]], "from {k}, back {back}");
                // As far from either corner: the one first along the plane's x, which is the world's y.
                let between = path_at_profile(&path, &plane, v(0.0, 15.0)).unwrap();
                assert_eq!(ends(&between), [c[0], c[1], c[2], c[3]], "from {k}, back {back}");
            }
        }
        let beside = Plane::new(v(-5.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
        assert!(path_at_profile(&round(&c, 0, false), &beside, v(-5.0, 0.0)).is_none());
    }

    /// A U open at x = 0, its legs along y = 0 and y = 30: both ends in the profile's plane, it starts at
    /// the one nearer the profile. With one end off the plane it is swept as it is listed.
    #[test]
    fn an_open_path_with_both_ends_in_the_plane_starts_at_the_nearer() {
        let c = [v(0.0, 0.0), v(40.0, 0.0), v(40.0, 30.0), v(0.0, 30.0)];
        let plane = Plane::new(v(0.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
        let path = &round(&c, 0, false)[..3];
        assert!(path_at_profile(path, &plane, v(0.0, 2.0)).is_none());
        let back = path_at_profile(path, &plane, v(0.0, 28.0)).unwrap();
        assert_eq!(ends(&back), [c[3], c[2], c[1]]);
        assert_eq!(back[2].end(), c[0]);
        assert!(path_at_profile(path, &plane, v(0.0, 15.0)).is_none(), "as near to either end: as listed");
        assert!(path_at_profile(&path[1..], &plane, v(0.0, 28.0)).is_none(), "one end off the plane");
    }

    /// Triangle (0,0) (30,0) (15,40): the plane x = 0 holds the corner (0,0) alone. The side along
    /// x is square to it, the other is not.
    #[test]
    fn at_a_corner_that_leaves_the_plane_both_ways_the_path_follows_the_squarer_side() {
        let c = [v(0.0, 0.0), v(30.0, 0.0), v(15.0, 40.0)];
        let plane = Plane::new(v(0.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
        for k in 0..3 {
            for back in [false, true] {
                assert_eq!(ends(&path_at_profile(&round(&c, k, back), &plane, v(0.0, 1.0)).unwrap()), c, "from {k}, back {back}");
            }
        }
    }

    /// A start on the plane is not the start where another crossing is nearer: a circle of radius 10
    /// from (10, 0), the profile at (-10, 0); and a crossing inside a side splits it.
    #[test]
    fn the_nearer_crossing_wins_over_a_start_on_the_plane() {
        let circle = [PathSeg::Arc { a: v(10.0, 0.0), center: v(0.0, 0.0), axis: Vec3::Z, angle: std::f64::consts::TAU }];
        let plane = Plane::new(v(0.0, 0.0), Vec3::X, Vec3::Z).unwrap();
        let path = path_at_profile(&circle, &plane, v(-10.0, 0.0)).unwrap();
        assert_eq!(path.len(), 2);
        assert!(path[0].start().dist(v(-10.0, 0.0)) < 1e-9 && path[1].end().dist(v(-10.0, 0.0)) < 1e-9);
        assert!((path.iter().filter_map(PathSeg::length).sum::<f64>() - 20.0 * std::f64::consts::PI).abs() < 1e-9);

        let c = [v(0.0, 0.0), v(40.0, 0.0), v(40.0, 30.0), v(0.0, 30.0)];
        let middle = Plane::new(v(10.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
        let path = path_at_profile(&round(&c, 0, false), &middle, v(10.0, 29.0)).unwrap();
        assert_eq!(path.len(), 5);
        assert!(path[0].start().dist(v(10.0, 30.0)) < 1e-9 && path[0].end() == c[3]);
    }

    /// Both parts of a split segment lie on it, whatever its kind.
    #[test]
    fn a_split_segment_keeps_its_shape() {
        use solidcraft_values::{Seg2, Vec2};
        let p = Vec2::new;
        let h = |x: f64, y: f64, z: f64, w: f64| HPoint::weighted(Vec3::new(x, y, z), w);
        let plane = Plane::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).unwrap();
        for seg in [
            PathSeg::Arc { a: v(5.0, 0.0), center: v(0.0, 0.0), axis: Vec3::Z, angle: -2.0 },
            PathSeg::Helix { a: v(5.0, 0.0), center: v(0.0, 0.0), axis: Vec3::Z, angle: 4.0, rise: 1.5 },
            PathSeg::Curve { plane, seg: Seg2::Cubic { p0: p(0.0, 0.0), p1: p(1.0, 4.0), p2: p(5.0, 4.0), p3: p(6.0, 0.0) } },
            PathSeg::Bezier(SpaceBezier::new(&[h(0.0, 0.0, 0.0, 1.0), h(3.0, 1.0, 2.0, 0.6), h(5.0, 0.0, 6.0, 1.4)]).unwrap()),
        ] {
            let t = 0.3;
            let [head, tail] = split(&seg, t).unwrap();
            assert!(head.start().dist(seg.start()) < 1e-12 && tail.end().dist(seg.end()) < 1e-9, "{seg:?}");
            for i in 0..=8 {
                let f = f64::from(i) / 8.0;
                assert!(point_at(&head, f).unwrap().dist(point_at(&seg, t * f).unwrap()) < 1e-9, "{seg:?}");
                assert!(point_at(&tail, f).unwrap().dist(point_at(&seg, t + (1.0 - t) * f).unwrap()) < 1e-9, "{seg:?}");
            }
        }
    }
}
