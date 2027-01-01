//! An scx body given in the neutral model alone, as another kernel gives one: what the code says of
//! a body another kernel holds, asked of bodies whose values are known by hand.

use solidcraft_kernel::Body;
use solidcraft_kernel::api::{BackendError, BackendId, HeldBody, NeutralBody};

#[derive(Debug)]
struct Given(Body);

impl HeldBody for Given {
    fn backend(&self) -> BackendId {
        BackendId("given")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<NeutralBody, BackendError>> {
        self.0.held_body()?.to_neutral()
    }
}

/// `body` as another kernel holds it: every answer is read from the model it hands over.
pub fn handed_over(body: &Body) -> Body {
    let held = Body::held(std::sync::Arc::new(Given(body.clone())));
    assert!(held.held_elsewhere());
    held
}

/// For each face of `held` ([`handed_over`]), the face of the body it was given from.
pub fn given_faces(held: &Body) -> Vec<usize> {
    held.scx().unwrap();
    let pairs = &held.taken().unwrap().faces;
    let of = |face: usize| {
        let mut from = pairs.iter().filter(|(_, to)| held.face_index(*to) == Some(face)).map(|(from, _)| *from as usize);
        let one = from.next().unwrap();
        assert_eq!(from.next(), None, "face {face} is from one face");
        one
    };
    (0..held.face_count()).map(of).collect()
}
