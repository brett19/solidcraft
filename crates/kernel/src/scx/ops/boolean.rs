//! scx boolean errors as the kernel's. The booleans themselves run through the held kernel
//! (`crate::route::boolean`).

use scx_boolean::BooleanError;

use crate::KernelError;
use crate::scx::gaps::{Gap, unported};

/// An scx boolean error as the kernel's: what scx does not answer yet tagged as a gap.
pub(crate) fn boolean_error(stage: &str, e: &BooleanError) -> KernelError {
    match e {
        BooleanError::Unsupported(_) => unported(Gap::ScxRefuses, format!("{stage}: {e}")).into(),
        BooleanError::Refused(_) => KernelError::Invalid(format!("{stage}: {e}")),
        _ => KernelError::Failed(format!("scx {stage}: {e}")),
    }
}
