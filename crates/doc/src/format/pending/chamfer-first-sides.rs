//! A Chamfer by two distances, or a distance and an angle, saves `first_sides`: for each edge where
//! neither of its two faces looks up most (an upright edge), the edge's name and the name of the face
//! that has the first distance, before Flip (behaviour decision 288). The chamfer is built by it again,
//! so an edit of an earlier step or a later version doesn't swap the two distances. A design saved
//! before has none: as it opens, the sides are read from the bodies saved with it, else they go by the
//! way each edge runs, as for a new Chamfer. No step rewrites it. The last release warns about the newer
//! format number, keeps the field it doesn't read and goes by the way each edge runs, so there the two
//! distances can be the other way round.
