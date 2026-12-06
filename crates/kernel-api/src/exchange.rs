//! File exchange: what a STEP writer refuses. CADIR (cadmpeg's neutral CAD model) is not part of
//! the interface: foreign formats come in through the application's readers (RFC 0021,
//! `docs/rfcs/0021-cadmpeg-boundary.md`).

/// Why a body could not be written as native STEP geometry.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct StepRefused(pub String);

