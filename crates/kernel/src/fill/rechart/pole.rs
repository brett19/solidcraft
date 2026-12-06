use crate::{KernelError, Result};

/// The Duffy triangle of `source` on `corners` (`scx_forms::fill::rechart::triangle`).
pub(super) fn triangle(source: &scx_nurbs_surface::NurbsSurface<3>, corners: [usize; 3]) -> Result<scx_nurbs_surface::NurbsSurface<3>> {
    scx_forms::fill::rechart::triangle(source, corners).map_err(|e| KernelError::Invalid(format!("subdivision pole chart: {e}")))
}
