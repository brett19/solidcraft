//! A Fillet with `fit: reduce` that keeps the radii another version built it with (`saved_radii`)
//! also saves `outline` for each face near the rounded edge: how many faces are beside it, the
//! length of its boundary and how far that lies from the edge. By it the face is known again
//! wherever a kernel ends its edges. Older designs have none and are compared by the places of
//! the face's edges, as before. The last release warns about the newer format, compares by those
//! places too and keeps the field it can't read.
