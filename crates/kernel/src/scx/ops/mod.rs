//! The operations the scx kernel ports, by family.

pub(crate) mod blend;
pub(crate) mod boolean;
pub(crate) mod offset;
pub(crate) mod profile;
pub(crate) mod split;
pub(crate) mod sweep;
pub(crate) mod sweeps;

/// The Bézier of degree `n` of the first `n + 1` of `p`, each mapped by `at`, as scx's segment:
/// a line, cubic or `scx_planar::Segment::bezier` by its degree.
pub(crate) fn bezier(
    n: u8,
    p: &[solidcraft_kernel_api::Vec2],
    at: impl Fn(solidcraft_kernel_api::Vec2) -> scx_num::vector2d::Point2,
) -> Result<scx_planar::Segment, solidcraft_kernel_api::BackendError> {
    let pts: Vec<scx_num::vector2d::Point2> = p.iter().take(usize::from(n) + 1).map(|q| at(*q)).collect();
    let bad = || solidcraft_kernel_api::BackendError::Invalid(format!("scx: a profile Bézier of degree {n}"));
    match pts[..] {
        [a, b] => Ok(scx_planar::Segment::line(a, b)),
        [a, c, b] => scx_planar::Segment::conic(a, c, b, 1.0).ok_or_else(bad),
        [a, c1, c2, b] => Ok(scx_planar::Segment::cubic(a, c1, c2, b)),
        _ => scx_planar::Segment::bezier(&pts).ok_or_else(bad),
    }
}
