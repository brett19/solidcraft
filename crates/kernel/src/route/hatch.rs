//! The router's hatching, as `solidcraft_kernel::hatch`: line families clipped to a region into
//! marks, and a pen dot (`scx_drawing::line_family`). The families, marks and refusals are
//! scx's.

use scx_num::budget::Budget;
use scx_num::units::Resolution;
use solidcraft_values::{Region2, Vec2};

pub use scx_drawing::line_family::{Dash, HatchError, LineFamily, LineFamilyError, MAX_ANGLE, MAX_DASHES, MAX_FAMILIES, MAX_LENGTH, Mark};

/// Each family's lines clipped, in turn, to `region` under one work budget, or refused without
/// partial geometry.
///
/// # Errors
/// The kernel's refusal: too many families, a boundary it does not take, arithmetic it cannot
/// settle, or the work budget spent. A region scx cannot build reads as
/// [`HatchError::Undecided`].
pub fn clip_line_family(families: &[LineFamily], region: &Region2) -> Result<Vec<Mark>, HatchError> {
    let region = super::planar::checked_region(region).map_err(|_| HatchError::Undecided)?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(scx_drawing::line_family::PIN_WORK);
    scx_drawing::line_family::clip(families, &region, &scx_drawing::line_family::Caps::default(), &mut budget, &stop)
}

/// The filled disk of a dot drawn by a pen `width` across, centred at `at`; `None` for a width
/// that makes no disk there.
#[must_use]
pub fn dot_region(at: Vec2, width: f64) -> Option<Region2> {
    let disk = scx_drawing::line_family::dot_region(super::planar::pt(at), width, Resolution::DEFAULT)?;
    super::planar::region2_of(&disk)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Loop2;

    #[test]
    fn hatching_clips_and_dots() {
        let p = Vec2::new;
        let square = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)]), holes: Vec::new() };
        let family = LineFamily::new(0.5, scx_num::vector2d::Point2::new(0.0, 0.0), 0.0, 1.5, &[]).unwrap();
        let marks = clip_line_family(&[family], &square).unwrap();
        assert!(!marks.is_empty());
        assert!(dot_region(p(1.0, 2.0), 0.5).is_some());
        assert!(dot_region(p(1.0, 2.0), 0.0).is_none());
    }
}
