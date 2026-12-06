//! Which of a face's trim loops is its exterior: scx keeps a face's outer loop first, so the
//! exterior is the first loop of its uses, and a face with none is an error, never a guess.
use super::*;

pub(super) fn positive_loop(face: scx_brep::Face<'_>) -> Result<usize> {
    if face.loops().len() == 0 {
        return Err(invalid("face has no exterior trim"));
    }
    Ok(0)
}
