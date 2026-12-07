//! A contained skin touching planar base walls: each wall trimmed in its own plane by the skin
//! faces on it, those skin faces left out, and what remains sewn. The wall trim needs a skin
//! face rebuilt on its wall's plane and a planar difference of two sheets, which the port to
//! scx has not wired yet: refused until then.

use std::collections::BTreeMap;

use crate::scx::gaps::{Gap, unported};
use crate::{Body, Result};

pub(super) fn cut(_base: &Body, _opening: usize, _skin: &Body, _contacts: &BTreeMap<usize, Vec<usize>>, _tolerance: f64) -> Result<Option<Body>> {
    Err(unported(
        Gap::FormWallContacts,
        "surface replace: a skin face coincident with a base wall (the wall's planar difference was solidcore record surgery and a planar boolean before the port to scx)",
    )
    .into())
}
