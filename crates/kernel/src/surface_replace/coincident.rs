//! A contained skin touching planar base walls: each wall trimmed in its own plane by the skin
//! faces on it, those skin faces left out, and what remains sewn. The wall trim needs a skin
//! face rebuilt on its wall's plane and a planar difference of two sheets, which
//! is not made on scx yet: not supported until then.

use std::collections::BTreeMap;

use crate::scx::told::not_yet;
use crate::{Body, Result};

pub(super) fn cut(_base: &Body, _opening: usize, _skin: &Body, _contacts: &BTreeMap<usize, Vec<usize>>, _tolerance: f64) -> Result<Option<Body>> {
    Err(not_yet("replacing a surface where a face of the skin lies on a wall of the body").into())
}
