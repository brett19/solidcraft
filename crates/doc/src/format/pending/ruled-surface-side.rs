//! A `surface_ruled` feature may save `side`: the way the chain its strips are made along runs along
//! one of its edges (`edge`, that edge's place in `edges`, and `along`, whether the chain runs from
//! the body's edge's start to its end). An edit that changed the list of edges wrote it, so that an
//! edge that stays went on facing the way it did (#43662). It is read still; the next such edit saves
//! `chain_side` in its place (`ruled-surface-keeps-side`). A design saved before has none, and a
//! strip without one faces as the order of its edges gives, as it always did; nothing is rewritten.
//! The last release opens a design that has it with a warning about the newer format, and builds the
//! strip on the side the order of its edges gives, which may be the other one.
