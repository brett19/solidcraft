//! Adapt fitted rim definitions to the shared kernel's continuous gap proof.
use super::{CurveN, SplineError, SplineResult};
use scx_num::budget::Budget;
use solidcraft_kernel_services::rational_rim as kernel;

fn curve(source: &CurveN<4>) -> SplineResult<scx_nurbs::NurbsCurve<3>> {
    source.to_scx()
}

fn pieces(source: &[([f64; 2], CurveN<4>)]) -> SplineResult<Vec<([f64; 2], scx_nurbs::NurbsCurve<3>)>> {
    if source.is_empty() || source.len() > kernel::MAX_PIECES {
        return super::invalid("rational rim requires a bounded complete piece sequence");
    }
    source.iter().map(|(range, source)| Ok((*range, curve(source)?))).collect()
}

fn error(error: kernel::RimError) -> SplineError {
    match error {
        kernel::RimError::Invalid => SplineError::Invalid(error.to_string()),
        _ => SplineError::TooLarge(error.to_string()),
    }
}

/// Run a proof on a work budget of `work` units, charging what it used.
fn charged<T>(work: &mut usize, proof: impl FnOnce(&mut Budget) -> Result<T, kernel::RimError>) -> SplineResult<T> {
    let mut budget = Budget::new(u64::try_from(*work).unwrap_or(u64::MAX));
    let result = proof(&mut budget);
    *work = work.saturating_sub(usize::try_from(budget.used()).unwrap_or(usize::MAX));
    result.map_err(error)
}

fn borrowed(pieces: &[([f64; 2], scx_nurbs::NurbsCurve<3>)]) -> Vec<kernel::Piece<'_>> {
    pieces.iter().map(|(range, curve)| (*range, curve)).collect()
}

/// Certify the maximum Euclidean gap over the complete paired unit domain.
/// Each reversal flag changes one input's parameter direction. The input
/// pieces must contain packed Bezier spans.
pub fn rational_rim_gap(
    first: &[([f64; 2], CurveN<4>)],
    second: &[([f64; 2], CurveN<4>)],
    reversed: [bool; 2],
    tolerance: f64,
    work: &mut usize,
) -> SplineResult<Option<f64>> {
    let (first, second) = (pieces(first)?, pieces(second)?);
    charged(work, |budget| kernel::rational_rim_gap(&borrowed(&first), &borrowed(&second), reversed, tolerance, budget))
}

/// Certify a fitted rim against a native unit-domain B-spline, including
/// outward-rounded knot insertion in the native curve.
pub fn rational_rim_to_native_gap(
    fitted: &[([f64; 2], CurveN<4>)],
    native: &CurveN<4>,
    reversed: [bool; 2],
    tolerance: f64,
    work: &mut usize,
) -> SplineResult<Option<f64>> {
    let (fitted, native) = (pieces(fitted)?, curve(native)?);
    charged(work, |budget| kernel::rational_rim_to_native_gap(&borrowed(&fitted), &native, reversed, tolerance, budget))
}
