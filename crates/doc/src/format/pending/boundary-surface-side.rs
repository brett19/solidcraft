//! A `surface_network` feature (Boundary Surface through a curve network) that makes a new body
//! saves `side`: the side its sheet faces, said by its curves. `of` is what it is measured against:
//! `crossing` (the first `u` curve, from the first `v` curve to the last, turned toward the last `u`
//! curve) or `first_curve` (the way the first curve that is no point runs, turned toward the
//! others; `runs` is that way when the curve is a body's edges); `faces` is `with` that turn, by the
//! right hand's rule, or `against` it. `open` stands there only until the step is first built. A
//! rebuild turns the sheet to that side, so an offset or a thicken made from it stays where it is
//! when a kernel takes the side otherwise (decision 287). New steps save it. Older designs need no
//! transformation: opening one takes the side from the saved model where that shows it. The last
//! release warns about the newer format and lets the sheet face as it is built.
