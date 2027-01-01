//! Sweeps along 3D point paths (3D sketch curves: projected, intersection and included curves)
//! and the sweep options (orientation, twist, end scale, guide rails; see [`SweepControl`]) that
//! place a profile along a path. A solid along points is the sweep along the lines between them
//! ([`sweep_path_with`]).

use solidcraft_geom::prelude::*;
use solidcraft_values::{Plane, Region2, Vec3};

use crate::body::Body;
use crate::{KernelError, Result};

/// Most path points accepted.
const MAX_PATH_POINTS: usize = 100_000;

pub use solidcraft_kernel_api::{RailFit, SweepOrientation};

/// Sweep options beyond following the path. `twist` turns the profile about the path by that
/// many radians over the path's length (right hand about the direction of travel, in proportion
/// to the length run); `scale` is the profile's size at the end, reached linearly along the
/// path's length, about the path's start point. The default (perpendicular, no twist, scale 1,
/// no rails) is a plain sweep.
///
/// `rails` are guide rails, as polylines from the end nearest the profile. Each station of the
/// path is square to it; a rail meets the station's plane at one point. With one rail, the
/// profile turns about the path so that its point where the rail starts stays on the rail, and
/// is scaled (or stretched, see [`RailFit`]) by how far the rail is from the path compared with
/// the start. With two rails, the profile's points where the rails start stay on both: it moves
/// with the first rail, turns with the line between them and scales (stretches) with their
/// distance apart. Rails decide the profile's turn and size, so they take the default
/// orientation, no twist and scale 1, and a path without sharp corners. `lean` turns the profile
/// about the path's start first, where its orientation is a direction.
pub use solidcraft_kernel_api::SweepOptions as SweepControl;

pub(crate) fn clean(path: &[Vec3]) -> Result<Vec<Vec3>> {
    if path.len() < 2 || path.len() > MAX_PATH_POINTS {
        return Err(KernelError::Invalid("a sweep path needs 2…100000 points".into()));
    }
    let mut out: Vec<Vec3> = Vec::with_capacity(path.len());
    for p in path {
        if !(p.is_finite() && p.x.abs() < 1e9 && p.y.abs() < 1e9 && p.z.abs() < 1e9) {
            return Err(KernelError::Invalid("the sweep path has a bad point".into()));
        }
        if out.last().is_none_or(|l| l.dist(*p) > 1e-9) {
            out.push(*p);
        }
    }
    if out.len() < 2 {
        return Err(KernelError::Invalid("the sweep path has no length".into()));
    }
    Ok(out)
}

/// The orientation of a sweep along `path` at a fixed angle to the `faces` of `body` it lies on,
/// turned by `twist` over its length.
///
/// # Errors
/// [`KernelError::Unsupported`]: scx has no sweep over faces yet.
pub fn sweep_over_faces(_body: &Body, _faces: &[usize], _path: &[crate::PathSeg], _twist: f64) -> Result<SweepOrientation> {
    Err(KernelError::Unsupported(crate::scx::ops::sweep::OVER_FACES.into()))
}

/// [`sweep_over_faces`] along a path through 3D sketch curves.
///
/// # Errors
/// As [`sweep_over_faces`].
pub fn sweep_over_faces_point_path(_body: &Body, _faces: &[usize], _path: &crate::PointPath, _twist: f64) -> Result<SweepOrientation> {
    Err(KernelError::Unsupported(crate::scx::ops::sweep::OVER_FACES.into()))
}

/// Sweep a planar region along a 3D polyline path. The profile keeps its relation to the path
/// (it need not touch it); the path should start near the profile.
pub fn sweep_path(plane: &Plane, region: &Region2, path: &[Vec3]) -> Result<Body> {
    let _span = solidcraft_profile::span("kernel", "sweep_path");
    sweep_path_with(plane, region, path, &SweepControl::default())
}

/// [`sweep_path`] with sweep options: orientation, twist and end scale.
pub fn sweep_path_with(plane: &Plane, region: &Region2, path: &[Vec3], ctl: &SweepControl) -> Result<Body> {
    let _span = solidcraft_profile::span("kernel", "sweep_path_with");
    ctl.check()?;
    sweep_points(plane, region, &crate::PointPath::polyline(path.to_vec()), ctl)
}

/// [`crate::sweep_point_path_with`]: each curve held exactly as its segments (a
/// drawn 3D spline's spans, a sketch curve's or an edge's curve), each polyline as the lines
/// between its points ([`crate::PointPath::segs`]), swept by [`crate::sweep_with`], which mitres
/// the corners. A polyline is the path its points make, however smooth they run: a curve that
/// reaches the kernel only as points is followed as those points.
pub(crate) fn sweep_points(plane: &Plane, region: &Region2, path: &crate::PointPath, ctl: &SweepControl) -> Result<Body> {
    let segs = path.segs()?;
    if segs.is_empty() || segs.len() > 1000 {
        return Err(KernelError::Invalid("the path needs 1…1000 segments".into()));
    }
    crate::sweep_with(plane, region, &segs, ctl)
}

#[cfg(test)]
mod tests {
    use solidcraft_geom::prelude::*;
    use solidcraft_math::det::DetMath;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    use solidcraft_values::{Loop2, Plane, Region2, Vec2, Vec3};

    use super::{SweepControl, SweepOrientation, sweep_path, sweep_path_with};

    fn circle(r: f64) -> Region2 {
        Region2 { outer: Loop2::circle(Vec2::ZERO, r), holes: Vec::new() }
    }

    #[test]
    fn sweeps_along_3d_paths() {
        // A polyline through 41 points of a quarter of a helix-like 3D curve: the profile swept
        // along its 40 lines, mitred at each point, so volume = area × length.
        let path: Vec<Vec3> = (0..=40)
            .map(|i| {
                let t = i as f64 / 40.0 * std::f64::consts::FRAC_PI_2;
                Vec3::new(30.0 * t.det_sin(), 30.0 * (1.0 - t.det_cos()), 10.0 * t)
            })
            .collect();
        let t0 = (path[1] - path[0]).normalized().unwrap();
        let plane = Plane::from_normal(path[0], t0).unwrap();
        let b = sweep_path(&plane, &circle(2.0), &path).unwrap();
        let len: f64 = path.windows(2).map(|w| w[0].dist(w[1])).sum();
        let v = b.mesh(&crate::MeshTolerance::chord(0.01)).unwrap().measure().volume;
        let want = std::f64::consts::PI * 4.0 * len;
        assert!((v - want).abs() < 0.02 * want, "{v} vs {want}");
        // The path is its lines (no wall is fitted through the points): a wall per profile
        // segment (the circle is one closed arc, one edge) along each of the 40 lines,
        // and two caps.
        assert_eq!(b.faces(0.01).unwrap().len(), 40 + 2, "walls along each line");
        // An L-shaped path (a sharp corner) with a holed square: mitred ruled walls.
        let path = [Vec3::ZERO, Vec3::new(0.0, 0.0, 20.0), Vec3::new(20.0, 0.0, 20.0)];
        let plane = Plane::from_normal(Vec3::ZERO, Vec3::Z).unwrap();
        let sq = |h: f64| Loop2::polygon(&[Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)]);
        let region = Region2 { outer: sq(3.0), holes: vec![sq(1.0).reversed()] };
        let b = sweep_path(&plane, &region, &path).unwrap();
        let v = b.mesh(&crate::MeshTolerance::chord(0.01)).unwrap().measure().volume;
        let want = 32.0 * 40.0;
        assert!((v - want).abs() < 0.03 * want, "{v} vs {want}");
        assert!(sweep_path(&plane, &region, &[Vec3::ZERO]).is_err());
        assert!(sweep_path(&plane, &region, &[Vec3::ZERO, Vec3::new(f64::NAN, 0.0, 0.0)]).is_err());
    }

    /// A profile at a slant to its path (drawn flat, the path rising steeply from it) swept
    /// along a polyline whose lines are shorter than the slant: each section reaches past both
    /// mitres of its line, so each line's walls are carried on far enough past the corner for
    /// all of it to meet the mitre. The square's centre is on the path, so the volume is the
    /// section square to the path times the path's length, `16 cos(slant) L`; a line carried
    /// short of a mitre leaves a notch with a face of its section in it. Every face is named.
    #[test]
    fn a_slanted_profile_meets_itself_at_every_mitre() {
        use crate::history::FaceOrigin;
        let path: Vec<Vec3> = (0..=20).map(|i| Vec3::new((f64::from(i) * 0.2).det_sin() * 10.0, 0.0, f64::from(i))).collect();
        let b = sweep_path(&Plane::XY, &square(2.0), &path).unwrap();
        let len: f64 = path.windows(2).map(|w| w[0].dist(w[1])).sum();
        let slant = (path[1] - path[0]).normalized().unwrap().z;
        let want = 16.0 * slant * len;
        let v = b.mesh(&crate::MeshTolerance::chord(0.01)).unwrap().measure().volume;
        assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
        let h = b.history().unwrap();
        let caps = |end: bool| h.faces.iter().filter(|f| f.origins == [FaceOrigin::Cap { end }]).count();
        assert_eq!((caps(false), caps(true)), (1, 1));
        for (i, f) in h.faces.iter().enumerate() {
            assert!(matches!(f.origins[..], [FaceOrigin::Profile { .. }] | [FaceOrigin::Cap { .. }]), "face {i}: {f:?}");
        }
    }

    fn square(h: f64) -> Region2 {
        Region2 { outer: Loop2::polygon(&[Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)]), holes: Vec::new() }
    }

    fn up(h: f64) -> [crate::PathSeg; 1] {
        [crate::PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(0.0, 0.0, h) }]
    }

    /// A circle swept along a line to an end scale is a cone frustum: its volume and lateral
    /// area are analytic, for the solid and for the surface sweep.
    #[test]
    fn scaled_sweep_is_a_frustum() {
        let (big, h, k) = (10.0, 40.0, 0.5);
        let small = big * k;
        let ctl = SweepControl { scale: k, ..SweepControl::default() };
        let b = crate::sweep_with(&Plane::XY, &circle(big), &up(h), &ctl).unwrap();
        let m = b.mesh(&crate::MeshTolerance::chord(0.005)).unwrap().measure();
        let volume = PI * h * (big * big + big * small + small * small) / 3.0;
        let lateral = PI * (big + small) * (h * h + (big - small).det_powi(2)).sqrt();
        let caps = PI * (big * big + small * small);
        assert!((m.volume - volume).abs() < 2e-3 * volume, "volume {} vs {volume}", m.volume);
        assert!((m.area - caps - lateral).abs() < 2e-3 * lateral, "lateral {} vs {lateral}", m.area - caps);
        // The end cap is the scaled circle.
        let top = b
            .mesh(&crate::MeshTolerance::chord(0.005))
            .unwrap()
            .positions
            .iter()
            .filter(|p| (p.z - h).abs() < 1e-6)
            .map(|p| p.x.det_hypot(p.y))
            .fold(0.0, f64::max);
        assert!((top - small).abs() < 1e-3, "end radius {top}");
        // The surface sweep of the circle's curve: the frustum's lateral face alone.
        let sheet = crate::sweep_sheet_with(&Plane::XY, std::slice::from_ref(&circle(big).outer.segs), &up(h), &ctl).unwrap();
        let a = crate::measure(&sheet).unwrap().area;
        assert!((a - lateral).abs() < 2e-3 * lateral, "sheet {a} vs {lateral}");
    }

    /// The corners of a twisted square: each seam edge's angle at `z`.
    fn corner_angles(b: &crate::Body, z: f64) -> Vec<f64> {
        let mesh = b.mesh(&crate::MeshTolerance::chord(0.002)).unwrap();
        let mut out = Vec::new();
        for e in &mesh.edges {
            for w in e.windows(2) {
                let (a, c) = (w[0], w[1]);
                if (a.z - z) * (c.z - z) <= 0.0 && (a.z - c.z).abs() > 1e-9 {
                    let p = a.lerp(c, (z - a.z) / (c.z - a.z));
                    out.push(p.y.det_atan2(p.x));
                }
            }
        }
        out
    }

    /// A square swept along a line with a twist: the section halfway along is turned by half the
    /// twist, the end by all of it; the volume is the prism's.
    #[test]
    fn twisted_sweep_turns_in_proportion() {
        let (h, twist) = (40.0, 90f64.to_radians());
        let ctl = SweepControl { twist, ..SweepControl::default() };
        let b = crate::sweep_with(&Plane::XY, &square(5.0), &up(h), &ctl).unwrap();
        // Twisted walls are saddles: a fine mesh to measure them.
        let v = b.mesh(&crate::MeshTolerance::chord(0.0005)).unwrap().measure().volume;
        assert!((v - 100.0 * h).abs() < 2e-3 * 100.0 * h, "volume {v}");
        // Corners start at 45 deg (and 135, -45, -135): each seam turns by the twist so far.
        let off = |a: f64, want: f64| {
            let d = (a - want).rem_euclid(FRAC_PI_2);
            d.min(FRAC_PI_2 - d)
        };
        for (z, turned) in [(h / 2.0, twist / 2.0), (h, twist), (h / 4.0, twist / 4.0)] {
            let angles = corner_angles(&b, z);
            assert!(angles.len() >= 4, "seams at {z}: {angles:?}");
            for a in &angles {
                assert!(off(*a, FRAC_PI_4 + turned) < 0.2f64.to_radians(), "at {z}: {} vs {}", a.to_degrees(), (FRAC_PI_4 + turned).to_degrees());
            }
        }
        // Right hand about the direction of travel: a positive twist going up turns
        // counter-clockwise seen from above (the corner at 45 deg reaches 90 deg + 45 deg).
        let end = corner_angles(&b, h);
        assert!(end.iter().any(|a| (a - (FRAC_PI_4 + twist)).abs() < 0.2f64.to_radians()), "{end:?}");
        // One wall per side and two caps, as an untwisted sweep.
        assert_eq!(b.faces(0.01).unwrap().len(), 6);
    }

    /// The twist turns the profile about the path, whichever plane it was drawn on
    /// (solidcraft#12337): a line along Y swept 40 along X with a quarter turn is the same
    /// helicoid strip drawn on the XY plane (the path's plane) as on the YZ plane (square to the
    /// path): its far end stands along Z, and its area is the strip's,
    /// 40 ∫₀²⁰ √(1 + (kr)²) dr with k = (π/2)/40, which is 875.9.
    #[test]
    fn twist_turns_about_the_path_whatever_the_profiles_plane() {
        let ctl = SweepControl { twist: FRAC_PI_2, ..SweepControl::default() };
        let path = [crate::PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(40.0, 0.0, 0.0) }];
        let k = FRAC_PI_2 / 40.0;
        let strip = |r: f64| 0.5 * r * (1.0 + (k * r).det_powi(2)).sqrt() + (k * r).det_asinh() / (2.0 * k);
        let area = 40.0 * strip(20.0);
        for (plane, line) in [
            (Plane::XY, solidcraft_values::Seg2::Line { a: Vec2::ZERO, b: Vec2::new(0.0, 20.0) }),
            (Plane::YZ, solidcraft_values::Seg2::Line { a: Vec2::ZERO, b: Vec2::new(20.0, 0.0) }),
        ] {
            let sheet = crate::sweep_sheet_with(&plane, &[vec![line]], &path, &ctl).unwrap_or_else(|e| panic!("{plane:?}: {e}"));
            let mesh = sheet.mesh(&crate::MeshTolerance::chord(0.002)).unwrap();
            let (zmax, ymax) = mesh.positions.iter().fold((0.0f64, 0.0f64), |(z, y), p| (z.max(p.z), y.max(p.y)));
            assert!((zmax - 20.0).abs() < 0.05 && (ymax - 20.0).abs() < 0.05, "{plane:?}: y to {ymax}, z to {zmax}");
            let a = crate::measure(&sheet).unwrap().area;
            assert!((a - area).abs() < 0.01 * area, "{plane:?}: area {a} vs {area}");
        }
    }

    /// Parallel keeps the profile as drawn along a curved path: the volume is its area times
    /// the path's rise across the profile's plane.
    #[test]
    fn parallel_sweep_keeps_the_profile_square_to_its_normal() {
        // An eighth of a circle: the path ends leaning 45 deg from the profile's normal.
        let r = 30.0;
        let path: Vec<Vec3> = (0..=60)
            .map(|i| {
                let t = i as f64 / 60.0 * FRAC_PI_4;
                Vec3::new(r * (1.0 - t.det_cos()), 0.0, r * t.det_sin())
            })
            .collect();
        let rise = r * FRAC_PI_4.det_sin();
        let ctl = SweepControl { orientation: SweepOrientation::Parallel, ..SweepControl::default() };
        let b = sweep_path_with(&Plane::XY, &square(3.0), &path, &ctl).unwrap();
        let mesh = b.mesh(&crate::MeshTolerance::chord(0.005)).unwrap();
        let v = mesh.measure().volume;
        let want = 36.0 * rise;
        assert!((v - want).abs() < 5e-3 * want, "volume {v} vs {want}");
        // The end cap is still horizontal: the body tops out flat at the path's end.
        let top: Vec<&Vec3> = mesh.positions.iter().filter(|p| (p.z - rise).abs() < 1e-6).collect();
        assert!(top.len() >= 4, "flat top");
        assert!(mesh.positions.iter().all(|p| p.z <= rise + 1e-6));
        // A path that turns to run along the profile's plane (a quarter circle) is refused.
        let quarter: Vec<Vec3> = (0..=60)
            .map(|i| {
                let t = i as f64 / 60.0 * FRAC_PI_2;
                Vec3::new(r * (1.0 - t.det_cos()), 0.0, r * t.det_sin())
            })
            .collect();
        assert!(sweep_path_with(&Plane::XY, &square(3.0), &quarter, &ctl).is_err());
    }

    /// A direction keeps the square's sides lined up with it along a curved path; in a plane
    /// square to the direction, that is the rotation-minimising frame too.
    #[test]
    fn direction_orientation_follows_the_vector() {
        let r = 30.0;
        let path: Vec<Vec3> = (0..=60)
            .map(|i| {
                let t = i as f64 / 60.0 * FRAC_PI_2;
                Vec3::new(r * (1.0 - t.det_cos()), 0.0, r * t.det_sin())
            })
            .collect();
        let ctl = SweepControl { orientation: SweepOrientation::Direction(Vec3::Y), ..SweepControl::default() };
        let b = sweep_path_with(&Plane::XY, &square(3.0), &path, &ctl).unwrap();
        let mesh = b.mesh(&crate::MeshTolerance::chord(0.005)).unwrap();
        let len = r * FRAC_PI_2;
        assert!((mesh.measure().volume - 36.0 * len).abs() < 5e-3 * 36.0 * len);
        // The sides facing ±Y stay at y = ±3.
        assert!(mesh.positions.iter().all(|p| p.y.abs() <= 3.0 + 1e-6));
        // The path running along the direction is refused.
        let along = SweepControl { orientation: SweepOrientation::Direction(Vec3::Z), ..SweepControl::default() };
        assert!(crate::sweep_with(&Plane::XY, &square(3.0), &up(10.0), &along).is_err());
    }

    /// Out-of-range options are refused, never a panic; the default options are a plain sweep.
    #[test]
    fn sweep_options_refuse_hostile_values() {
        let bad = [
            SweepControl { twist: f64::NAN, ..SweepControl::default() },
            SweepControl { twist: 1e9, ..SweepControl::default() },
            SweepControl { twist: SweepControl::MAX_TWIST * 1.01, ..SweepControl::default() },
            SweepControl { scale: 0.0, ..SweepControl::default() },
            SweepControl { scale: -1.0, ..SweepControl::default() },
            SweepControl { scale: f64::INFINITY, ..SweepControl::default() },
            SweepControl { scale: 1e6, ..SweepControl::default() },
            SweepControl { orientation: SweepOrientation::Direction(Vec3::ZERO), ..SweepControl::default() },
            SweepControl { orientation: SweepOrientation::Direction(Vec3::new(f64::NAN, 0.0, 1.0)), ..SweepControl::default() },
        ];
        for ctl in bad {
            assert!(crate::sweep_with(&Plane::XY, &circle(2.0), &up(10.0), &ctl).is_err(), "{ctl:?}");
            assert!(crate::sweep_sheet_with(&Plane::XY, std::slice::from_ref(&circle(2.0).outer.segs), &up(10.0), &ctl).is_err(), "{ctl:?}");
            assert!(sweep_path_with(&Plane::XY, &circle(2.0), &[Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)], &ctl).is_err(), "{ctl:?}");
        }
        // The largest twist still builds (a holed profile: ruled walls through dense stations).
        let holed = Region2 { outer: square(3.0).outer, holes: vec![Loop2::circle(Vec2::ZERO, 1.0).reversed()] };
        let max = SweepControl { twist: SweepControl::MAX_TWIST, scale: 0.5, ..SweepControl::default() };
        assert!(crate::sweep_with(&Plane::XY, &holed, &up(10.0), &max).is_ok());
        assert!(SweepControl::default().is_default());
    }

    /// #16145: a custom thread, cut by a tooth swept up a rod's axis through ten turns and through
    /// 50, the most there is. The tooth's section turns about the axis, so at every height the cut
    /// takes away the part of it inside the rod: 1.2 mm wide where it starts, 0.6 deep, its
    /// flanks leaning out by a third.
    #[test]
    fn a_thread_of_many_turns_is_cut_by_a_twisted_sweep() {
        let at = |x: f64, y: f64| Vec2::new(x, y);
        let tooth = Region2 { outer: Loop2::polygon(&[at(4.4, -0.6), at(5.6, -1.0), at(5.6, 1.0), at(4.4, 0.6)]), holes: Vec::new() };
        // Inside the radius 5, twice the area under the flank y = 0.6 + (x - 4.4) / 3 up to the
        // circle, met at the angle `a`, and under the circle from there on.
        let (r, y0) = (5.0f64, 0.6 - 4.4 / 3.0);
        let x = (-y0 / 3.0 + ((y0 / 3.0).det_powi(2) - 10.0 / 9.0 * (y0 * y0 - r * r)).sqrt()) / (10.0 / 9.0);
        let y = y0 + x / 3.0;
        let area = (0.6 + y) * (x - 4.4) + r * r * y.det_atan2(x) - x * y;
        for turns in [10.0, 50.0] {
            let length = 2.0 * turns;
            let ctl = SweepControl { twist: turns * std::f64::consts::TAU, ..SweepControl::default() };
            let cutter = crate::sweep_with(&Plane::XY, &tooth, &up(length), &ctl).unwrap();
            let rod = crate::cylinder(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, r, length - 2.0).unwrap();
            let thread = crate::boolean(&rod, &cutter, crate::BoolOp::Cut).unwrap().unwrap();
            let want = (PI * r * r - area) * (length - 2.0);
            let v = crate::measure(&thread).unwrap().volume;
            assert!((v - want).abs() < 1e-6 * want, "{turns} turns: {v} vs {want}");
        }
    }
}
