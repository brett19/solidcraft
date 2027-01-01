//! A joint origin between two faces can save `last: true` on one of its walls: that wall gives the
//! frame's z although its name comes first. The names order the two walls, and a design whose faces
//! were renamed when it was opened (`crate::former_names`) would otherwise have its frame turned
//! around. Saved only where the order by name would be another than before. Older designs have none:
//! their walls are ordered by name, as before. The last release warns about the newer format number,
//! opens what it can read and keeps the rest: it ignores `last` and orders the walls by name, so such
//! a frame is turned around there.
