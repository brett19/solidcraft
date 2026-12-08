//! Hole stacks for the crate's callers ([`hole_stacks`]).

use crate::hole_stacks_api::HoleStacksRefused;
use crate::hole_stacks_data::{Options, Stacks};
use solidcraft_kernel::view::View;

/// The hole stacks among `records`: every set of coaxial holes through two or more touching
/// bodies, and the holes in no stack, shaped by `o`.
///
/// # Errors
/// The refusal, in its words.
pub fn hole_stacks(records: &[View<'_>], o: &Options) -> Result<Stacks, HoleStacksRefused> {
    crate::ops::hole_stacks::hole_stacks(records, o)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Vec3;

    #[test]
    fn routed_hole_stacks_are_the_ops() {
        let a = solidcraft_kernel::box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 2.0)).unwrap();
        let b = solidcraft_kernel::box_solid(Vec3::new(0.0, 0.0, 2.0), Vec3::new(10.0, 10.0, 4.0)).unwrap();
        let records = [a.view().unwrap(), b.view().unwrap()];
        let o = Options { touching: 0.1, axis_tolerance: 0.01, slots: true, diameters: Vec::new() };
        let routed = hole_stacks(&records, &o).unwrap();
        assert_eq!(routed, crate::ops::hole_stacks::hole_stacks(&records, &o).unwrap());
        assert!(routed.stacks.is_empty() && routed.lone.is_empty(), "two plain blocks have no holes: {routed:?}");
    }
}

#[cfg(test)]
#[path = "hole_stacks_body_tests.rs"]
mod body_tests;
