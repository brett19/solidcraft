//! Authoring adapter for scx's exact straight UV restrictions (`scx_nurbs_surface::parameter_line`).
use super::{HPoint, NurbsSurface, SplineError, SplineResult};

pub(super) fn error(error: solidcraft_kernel_services::parameter_line::ParameterLineError) -> SplineError {
    use solidcraft_kernel_services::parameter_line::ParameterLineError as Error;
    match error {
        Error::Invalid(message) => SplineError::Invalid(message.into()),
        Error::Discontinuous => SplineError::Unsupported("the parameter line crosses a discontinuous knot".into()),
        Error::Degree { degree } => SplineError::Unsupported(format!("a parameter line of degree {degree}")),
        Error::TooLarge | Error::Exhausted(_) => SplineError::TooLarge("the parameter line exceeds its work budget".into()),
        other => SplineError::Invalid(other.to_string()),
    }
}

impl NurbsSurface {
    /// Exact rational curve S(a+t*(b-a)), with knot cuts represented as Bezier pieces.
    pub fn parameter_line(&self, a: [f64; 2], b: [f64; 2]) -> SplineResult<(Vec<f64>, Vec<HPoint>)> {
        let mut remaining = usize::MAX;
        self.parameter_line_bounded(a, b, &mut remaining)
    }

    /// Charge the shared knot-scan, crossing and tensor-product work budget (scx
    /// `parameter_line::extract`).
    pub fn parameter_line_bounded(&self, a: [f64; 2], b: [f64; 2], remaining: &mut usize) -> SplineResult<(Vec<f64>, Vec<HPoint>)> {
        // scx takes only surfaces continuous across their knots.
        let surface = self.to_scx().ok_or_else(|| SplineError::Unsupported("a parameter line of a discontinuous or invalid surface".into()))?;
        let mut budget = scx_num::budget::Budget::new(u64::try_from(*remaining).unwrap_or(u64::MAX));
        let result = solidcraft_kernel_services::parameter_line::extract(&surface, a, b, &mut budget);
        *remaining = remaining.saturating_sub(usize::try_from(budget.used()).unwrap_or(usize::MAX));
        let curve = result.map_err(error)?;
        let points = solidcraft_kernel_services::parameter_line::homogeneous_points(&curve);
        Ok((curve.knots().to_vec(), points.into_iter().map(|[x, y, z, w]| HPoint { x, y, z, w }).collect()))
    }
}
