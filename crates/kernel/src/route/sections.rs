//! The router's blend sections, as `solidcraft_kernel::sections`: the frames of a cross-section
//! given by its points, and which open sections of a blend to turn round so that each runs the
//! way the one before it does (`scx_make::point_frames`, `scx_make::open_section_turns`).

use scx_brep::Document;
use scx_num::vector3d::{Point3, Vec3};

pub use solidcraft_kernel_api::sections::{BlendFrame, FramesRefused, TurnRefusal};

fn p3([x, y, z]: [f64; 3]) -> Point3 {
    Point3::new(x, y, z)
}

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The frames of the section through `points` (a polyline) at `stations` stations of even arc
/// length, each leaving along `leave` with no bend.
///
/// # Errors
/// The kernel's refusal, in its words.
pub fn point_frames(points: &[[f64; 3]], leave: [f64; 3], stations: usize) -> Result<Vec<BlendFrame>, FramesRefused> {
    let points: Vec<Point3> = points.iter().copied().map(p3).collect();
    let [x, y, z] = leave;
    let frames = scx_make::point_frames(&points, Vec3::new(x, y, z), stations).map_err(|e| FramesRefused(e.to_string()))?;
    Ok(frames
        .into_iter()
        .map(|f| BlendFrame { p: [f.p.x, f.p.y, f.p.z], leave: arr(f.leave), bend: arr(f.bend), bend_change: arr(f.bend_change) })
        .collect())
}

/// Which open sections (by their ends) to turn so each runs the way the one before it does.
///
/// # Errors
/// [`TurnRefusal::Closed`] for a closed section; [`TurnRefusal::Refused`] for anything else.
pub fn open_section_turns(ends: &[[[f64; 3]; 2]]) -> Result<Vec<bool>, TurnRefusal> {
    let ends: Vec<[Point3; 2]> = ends.iter().map(|e| e.map(p3)).collect();
    scx_make::open_section_turns(&ends, &Document::default()).map_err(|e| match e {
        scx_make::SheetBlendError::Unsupported(scx_make::SheetBlendUnsupported::ClosedSection { .. }) => TurnRefusal::Closed(e.to_string()),
        e => TurnRefusal::Refused(e.to_string()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sections_frame_and_turn() {
        let pts = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [10.0, 2.0, 0.0]];
        let frames = point_frames(&pts, [0.0, 0.0, 1.0], 5).unwrap();
        assert_eq!(frames.len(), 5);
        assert_eq!(frames[0].p, pts[0]);
        assert_eq!(frames[4].p, pts[2]);
        let ends = [[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], [[10.0, 0.0, 5.0], [0.0, 0.0, 5.0]]];
        assert_eq!(open_section_turns(&ends).unwrap(), vec![false, true]);
        let closed = [[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]], [[0.0, 0.0, 5.0], [10.0, 0.0, 5.0]]];
        assert!(matches!(open_section_turns(&closed), Err(TurnRefusal::Closed(_))));
        assert!(point_frames(&pts, [0.0, 0.0, 1.0], 0).is_err());
    }
}
