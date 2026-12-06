//! Thin portable ordered-solve façade for the fill assemblers.
use crate::bspline::SplineError;
use solidcraft_kernel_services::ordered_solve as ops;
pub(crate) use solidcraft_kernel_services::ordered_solve::{Band, Normal};
impl From<ops::SolveError> for SplineError {
    fn from(error: ops::SolveError) -> Self {
        let text = match error {
            ops::SolveError::InvalidShape => "the fit's equations are out of shape",
            ops::SolveError::FitSingular => "the fit's equations are singular",
            ops::SolveError::FitNonFinite => "the fit is not finite",
            ops::SolveError::PatchSingular => "the patch's equations are singular",
            ops::SolveError::PatchNonFinite => "the patch's equations have no finite solution",
            ops::SolveError::BlocksNonFinite => "the patches' equations have no finite solution",
            ops::SolveError::SharedLimit { given } => {
                return SplineError::TooLarge(format!("{given} unknowns shared by the patches about the centre (at most 4000)"));
            }
            ops::SolveError::TooLarge => return SplineError::TooLarge("the ordered solve dimension exceeds its limit".into()),
            ops::SolveError::Allocation => return SplineError::TooLarge("the ordered solve storage cannot be allocated".into()),
            _ => "the ordered solve refused",
        };
        SplineError::Invalid(text.into())
    }
}
