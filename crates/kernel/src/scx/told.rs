//! scx's answer where it made nothing, as the kernel interface's error, sorted by scx's own kind of
//! failure, never by its words.
//!
//! - What scx doesn't do: [`BackendError::Unsupported`], "not supported yet: …".
//! - What scx does, but not with this input: [`BackendError::Refused`], with scx's reason.
//! - What scx should have done and didn't: [`BackendError::Failed`], a fault to report.

use scx_num::error::ErrorKind;
use solidcraft_kernel_api::BackendError;

/// scx's error `e`, of kind `kind`, as the error of `what` (in the user's words: "the revolve").
pub(crate) fn told(what: &str, kind: ErrorKind, e: impl std::fmt::Display) -> BackendError {
    let words = || format!("{what}: {}", super::ops::blend::without_row_codes(&e.to_string()));
    match kind {
        ErrorKind::Refused => BackendError::Refused(words()),
        ErrorKind::Unsupported => BackendError::Unsupported(words()),
        ErrorKind::Cancelled => BackendError::Cancelled(what.to_owned()),
        ErrorKind::Exhausted => BackendError::Numerical(words()),
        ErrorKind::Defect => BackendError::Failed(words()),
    }
}

/// What isn't made yet, in the user's words.
pub(crate) fn not_yet(what: impl std::fmt::Display) -> BackendError {
    BackendError::Unsupported(what.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each kind has words of its own: only what scx doesn't do is "not supported yet".
    #[test]
    fn scxs_kind_says_what_the_error_is() {
        let said = |kind| told("the revolve", kind, "a reason (row BL16)").to_string();
        assert_eq!(said(ErrorKind::Refused), "refused: the revolve: a reason");
        assert_eq!(said(ErrorKind::Unsupported), "not supported yet: the revolve: a reason");
        for kind in [ErrorKind::Exhausted, ErrorKind::Defect, ErrorKind::Cancelled] {
            assert!(!said(kind).contains("supported"), "{kind:?}: {}", said(kind));
        }
    }
}
