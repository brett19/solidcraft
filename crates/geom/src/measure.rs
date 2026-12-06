//! Plain vector measures on points, directions and frames given as numbers: angles between
//! directions, a point's distance from a line or a box's farthest corner, a cone's radius, how
//! far frames and rigid poses moved, and the directions a joint dialog shows its lateral offsets
//! along. Frames and poses are 4×4 arrays whose rows are the x, y and z axes, then the origin.

use scx_num::fmath;

/// A measure refused: an input not finite, or a direction of zero length.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum MeasureRefused {
    /// A coordinate, axis or number is not finite.
    #[error("a coordinate is not finite")]
    NotFinite,
    /// A direction that must have a length has none.
    #[error("a direction of zero length")]
    ZeroLength,
}

/// Below this squared length a vector has no direction.
const ZERO_SQ: f64 = 1.0e-24;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn length(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

fn finite(a: [f64; 3]) -> bool {
    a.iter().all(|x| x.is_finite())
}

/// `a` scaled to unit length; refused for a vector with no direction.
fn unit(a: [f64; 3]) -> Result<[f64; 3], MeasureRefused> {
    let sq = dot(a, a);
    if sq < ZERO_SQ {
        return Err(MeasureRefused::ZeroLength);
    }
    if (sq - 1.0).abs() > ZERO_SQ {
        let l = sq.sqrt();
        return Ok([a[0] / l, a[1] / l, a[2] / l]);
    }
    Ok(a)
}

/// The first three numbers of a frame row (an axis or the origin).
fn row(r: [f64; 4]) -> [f64; 3] {
    [r[0], r[1], r[2]]
}

/// Whether two 3D directions agree within cosine threshold `min_cos` (`a·b >= min_cos`, or
/// `|a·b| >= min_cos` when `unsigned` is true).
#[must_use]
pub fn directions_aligned(a: [f64; 3], b: [f64; 3], min_cos: f64, unsigned: bool) -> bool {
    let d = dot(a, b);
    let score = if unsigned { d.abs() } else { d };
    score >= min_cos
}

/// The angle in degrees, from 0 to 180, between two directions (their lengths do not matter):
/// the arctangent of the cross product's length over the dot product, exact for tiny angles.
#[must_use]
pub fn angle_between_deg(a: [f64; 3], b: [f64; 3]) -> f64 {
    fmath::atan2(length(cross(a, b)), dot(a, b)).to_degrees()
}

/// How far point `p` lies from the line through `origin` along the direction `dir`; from
/// `origin` itself when `dir` has no length.
#[must_use]
pub fn distance_to_line(origin: [f64; 3], dir: [f64; 3], p: [f64; 3]) -> f64 {
    let sq = dot(dir, dir);
    let t = if sq < ZERO_SQ { 0.0 } else { dot(sub(p, origin), dir) / sq };
    let foot = [origin[0] + t * dir[0], origin[1] + t * dir[1], origin[2] + t * dir[2]];
    length(sub(foot, p))
}

/// The radius of a cone of half angle `half_angle` (radians) at `from_apex` along its axis from
/// the apex.
#[must_use]
pub fn cone_radius(from_apex: f64, half_angle: f64) -> f64 {
    from_apex * fmath::tan(half_angle)
}

/// The largest distance from `p` to a point of the box `[lo, hi]`: to its farthest corner.
///
/// # Errors
/// [`MeasureRefused::NotFinite`] for a coordinate that is not finite.
pub fn box_max_distance_to_point(lo: [f64; 3], hi: [f64; 3], p: [f64; 3]) -> Result<f64, MeasureRefused> {
    if !finite(lo) || !finite(hi) || !finite(p) {
        return Err(MeasureRefused::NotFinite);
    }
    let far = |a: f64, b: f64, x: f64| {
        let (min, max) = (a.min(b), a.max(b));
        if (x - min).abs() >= (max - x).abs() { x - min } else { max - x }
    };
    Ok(length([far(lo[0], hi[0], p[0]), far(lo[1], hi[1], p[1]), far(lo[2], hi[2], p[2])]))
}

/// How far a frame's origin and Z axis moved between two transforms: `(origin_shift_mm,
/// z_angle_deg)`.
#[must_use]
pub fn frame_z_deviation(before: &[[f64; 4]; 4], after: &[[f64; 4]; 4]) -> (f64, f64) {
    let shift = length(sub(row(after[3]), row(before[3])));
    let (bz, az) = (row(before[2]), row(after[2]));
    (shift, fmath::atan2(length(cross(bz, az)), dot(bz, az)).to_degrees())
}

/// How far two rigid transforms differ: `(translation_mm, rotation_deg)`.
#[must_use]
pub fn rigid_pose_delta(a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]) -> (f64, f64) {
    let t = length(sub(row(a[3]), row(b[3])));
    let (ax, ay, az) = (row(a[0]), row(a[1]), row(a[2]));
    let (bx, by, bz) = (row(b[0]), row(b[1]), row(b[2]));
    let (c00, c11, c22) = (dot(ax, bx), dot(ay, by), dot(az, bz));
    let (c12, c21, c20, c02, c01, c10) = (dot(ay, bz), dot(az, by), dot(az, bx), dot(ax, bz), dot(ax, by), dot(ay, bx));
    let sin2 = length([c12 - c21, c20 - c02, c01 - c10]);
    (t, fmath::atan2(sin2, c00 + c11 + c22 - 1.0).to_degrees())
}

/// The unit directions Offset X and Offset Y go along on a plane with normal `normal` (not
/// unit): world X and Y laid onto the plane, with world Z in place of the one the normal is
/// closest to (ties prefer Z, then X). A plane square to world Z gives exactly world X and Y.
///
/// # Errors
/// [`MeasureRefused`] for a normal that is not finite or is zero-length.
pub fn joint_offset_axes(normal: [f64; 3]) -> Result<[[f64; 3]; 2], MeasureRefused> {
    if !finite(normal) {
        return Err(MeasureRefused::NotFinite);
    }
    let n = unit(normal)?;
    let (ax, ay, az) = (n[0].abs(), n[1].abs(), n[2].abs());
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let [u, v] = if az >= ax && az >= ay {
        [x, y]
    } else if ax >= ay {
        [z, y]
    } else {
        [x, z]
    };
    // Each world axis is at least ~35 degrees off the normal here (the normal's largest
    // component is the one replaced), so its part in the plane is never zero.
    let on = |w: [f64; 3]| {
        let d = dot(w, n);
        unit([w[0] - n[0] * d, w[1] - n[1] * d, w[2] - n[2] * d])
    };
    Ok([on(u)?, on(v)?])
}

/// How Offset X and Offset Y (side A's origin from side B's, along [`joint_offset_axes`] of A's
/// normal) become the joint's own offsets along A's frame: `frame = m · shown`. `a_frame` is
/// A's frame in the world as rows (x, y, z, origin); only its axes are read. `sign` is -1 when
/// side A is the dialog's Component 2, else 1.
///
/// A's picked point sits at B's origin less A's offsets, `P_A - P_B = -(ox x + oy y)`, so each
/// row is minus a frame axis dotted with the two shown directions.
///
/// # Errors
/// [`MeasureRefused`] for a frame that is not finite or whose z is zero-length.
pub fn joint_offset_map(a_frame: &[[f64; 4]; 4], sign: f64) -> Result<[[f64; 2]; 2], MeasureRefused> {
    let (x, y, z) = (row(a_frame[0]), row(a_frame[1]), row(a_frame[2]));
    if !finite(x) || !finite(y) || !finite(z) || !sign.is_finite() {
        return Err(MeasureRefused::NotFinite);
    }
    let [u, v] = joint_offset_axes(z)?;
    Ok([[-sign * dot(u, x), -sign * dot(v, x)], [-sign * dot(u, y), -sign * dot(v, y)]])
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: [[f64; 4]; 4] = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn directions_align_signed_or_not() {
        assert!(directions_aligned([0.0, 0.0, 1.0], [0.0, 0.0, 1.0], 0.99, false));
        assert!(!directions_aligned([0.0, 0.0, 1.0], [0.0, 0.0, -1.0], 0.99, false));
        assert!(directions_aligned([0.0, 0.0, 1.0], [0.0, 0.0, -1.0], 0.99, true));
    }

    #[test]
    fn angles_between_directions_ignore_their_lengths() {
        assert!(near(angle_between_deg([2.0, 0.0, 0.0], [0.0, 5.0, 0.0]), 90.0));
        assert!(near(angle_between_deg([1.0, 0.0, 0.0], [-3.0, 0.0, 0.0]), 180.0));
        let tiny = angle_between_deg([0.0, 0.0, 1.0], [1e-10, 0.0, 1.0]);
        assert!(tiny > 0.0 && near(tiny, 1e-10_f64.to_degrees()));
    }

    #[test]
    fn a_point_is_measured_square_to_the_line() {
        assert!(near(distance_to_line([0.0; 3], [0.0, 0.0, 2.0], [3.0, 4.0, 7.0]), 5.0));
        // No direction: the distance from the origin.
        assert!(near(distance_to_line([0.0; 3], [0.0; 3], [3.0, 4.0, 0.0]), 5.0));
    }

    #[test]
    fn a_cone_widens_with_its_half_angle() {
        assert!(near(cone_radius(2.0, std::f64::consts::FRAC_PI_4), 2.0));
        assert!(near(cone_radius(0.0, 0.3), 0.0));
    }

    #[test]
    fn a_box_is_farthest_at_its_far_corner() {
        let d = box_max_distance_to_point([0.0; 3], [1.0, 2.0, 2.0], [0.0; 3]);
        assert_eq!(d, Ok(3.0));
        assert_eq!(box_max_distance_to_point([0.0; 3], [1.0; 3], [f64::NAN, 0.0, 0.0]), Err(MeasureRefused::NotFinite));
    }

    #[test]
    fn frames_and_poses_report_their_moves() {
        let mut moved = ID;
        moved[3] = [3.0, 4.0, 0.0, 1.0];
        let (shift, angle) = frame_z_deviation(&ID, &moved);
        assert!(near(shift, 5.0) && near(angle, 0.0));
        // A quarter turn about x: z goes to -y.
        let turned = [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
        assert!(near(frame_z_deviation(&ID, &turned).1, 90.0));
        let (t, r) = rigid_pose_delta(&turned, &ID);
        assert!(near(t, 0.0) && near(r, 90.0), "{t} {r}");
        assert_eq!(rigid_pose_delta(&ID, &ID), (0.0, 0.0));
    }

    #[test]
    fn joint_offset_axes_on_a_top_face_are_world_x_and_y() {
        assert_eq!(joint_offset_axes([0.0, 0.0, 1.0]), Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]));
        assert_eq!(joint_offset_axes([1.0, 0.0, 0.0]), Ok([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]]));
    }

    #[test]
    fn joint_offset_axes_on_a_tilted_face_lie_in_its_plane() {
        let n = [0.0, 0.6, 0.8];
        let Ok(axes) = joint_offset_axes(n) else { panic!("axes") };
        for w in axes {
            assert!(dot(w, n).abs() < 1e-12 && near(length(w), 1.0), "{w:?}");
        }
        assert_eq!(joint_offset_axes([0.0; 3]), Err(MeasureRefused::ZeroLength));
        assert_eq!(joint_offset_axes([f64::NAN, 0.0, 1.0]), Err(MeasureRefused::NotFinite));
    }

    #[test]
    fn joint_offset_map_turns_world_x_into_the_frame() {
        let up = [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
        let Ok(m) = joint_offset_map(&up, 1.0) else { panic!("map") };
        // Offset X = 10 is the joint's y = 10 (and x = 0).
        assert_eq!([m[0][0] * 10.0, m[1][0] * 10.0], [-0.0, 10.0]);
        assert_eq!(joint_offset_map(&[[f64::INFINITY; 4]; 4], 1.0), Err(MeasureRefused::NotFinite));
    }
}
