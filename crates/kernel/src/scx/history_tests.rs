//! Whether a face is told to bound the region it did ([`super::same_region`]). The first tests and
//! their many-sided prism follow bherbruck's for main's adapter.

use scx_brep::{Changes, EdgeId, Entity, FaceId, Operand, Origin, Origins, Touch};
use solidcraft_kernel_api::HeldHistory;
use solidcraft_kernel_api::history::{Change, FaceOrigin};
use solidcraft_math::det::DetMath;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use super::of;
use crate::scx::ScxBody;
use crate::{Body, BoolOp, boolean, box_solid, chamfer, extrude};

fn history(made: &ScxBody, changes: &Changes, ops: &[&ScxBody]) -> HeldHistory {
    of(made, changes, ops).unwrap()
}

/// A prism 10 high on `segs`.
fn prism(segs: Vec<Seg2>, holes: Vec<Loop2>) -> Body {
    extrude(&Plane::XY, &[Region2 { outer: Loop2 { segs }, holes }], 0.0, 10.0).unwrap().remove(0)
}

fn sides(corners: &[Vec2]) -> Vec<Seg2> {
    corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&a, &b)| Seg2::Line { a, b }).collect()
}

/// A prism on a polygon of 256 corners, 100 from the middle.
fn many_sided() -> Body {
    let corner = |i: u32| {
        let turn = f64::from(i) / 256.0 * std::f64::consts::TAU;
        Vec2::new(100.0 * turn.det_cos(), 100.0 * turn.det_sin())
    };
    prism(sides(&(0..256).map(corner).collect::<Vec<_>>()), Vec::new())
}

/// The face at z = 0, with its edges.
fn floor(body: &ScxBody) -> (FaceId, Vec<EdgeId>) {
    let at_zero =
        |f: &scx_brep::Face<'_>| f.uses().flat_map(|u| u.edge().ends()).filter_map(|v| body.body.vertex(v)).all(|v| v.point().z.abs() < 1e-9);
    let face = body.body.faces().find(at_zero).unwrap();
    (face.id(), face.uses().map(|u| u.edge().id()).collect())
}

fn change_of(face: FaceId, told: &HeldHistory, made: &ScxBody) -> Change {
    told.faces[made.ids().face_index(face).unwrap()].1.change
}

/// Each of `edges` new, a piece of the one it was.
fn renewed(edges: &[EdgeId]) -> Vec<(EdgeId, Origins)> {
    let mut edges = edges.to_vec();
    edges.sort_unstable();
    edges.into_iter().map(|e| (e, Origins::new(vec![Origin::Edge(e)]))).collect()
}

/// A face of 256 edges bounds what it did: where its boundary was only touched, and where each of
/// its edges is new.
#[test]
fn a_face_of_many_edges_keeps_its_region() {
    let body = many_sided();
    let body = body.scx_held().unwrap();
    let (cap, edges) = floor(body);
    assert_eq!(edges.len(), 256);
    let mut changes = Changes::default();
    changes.faces.replaced = vec![(cap, Touch::Boundary)];
    assert_eq!(change_of(cap, &history(body, &changes, &[body]), body), Change::Kept);
    changes.edges.created = renewed(&edges);
    assert_eq!(change_of(cap, &history(body, &changes, &[body]), body), Change::Kept);
}

/// A plate with 300 holes joined to a small block, as the second body: the block meets one side of
/// the plate only, so its top and bottom, with an edge for each hole, are as they were.
#[test]
fn a_plate_of_many_holes_keeps_its_faces_in_a_join() {
    let hole = |i: i32| Loop2::circle(Vec2::new(f64::from(i % 20) * 5.0 + 5.0, f64::from(i / 20) * 5.0 + 5.0), 1.0);
    let corners = [(0.0, 0.0), (105.0, 0.0), (105.0, 80.0), (0.0, 80.0)].map(|(x, y)| Vec2::new(x, y));
    let plate = prism(sides(&corners), (0..300).map(hole).collect());
    let block = box_solid(Vec3::new(-10.0, 30.0, 3.0), Vec3::new(11.0, 10.0, 4.0)).unwrap();
    let made = boolean(&block, &plate, BoolOp::Union).unwrap().unwrap();
    let told = made.history().unwrap();
    let flat: Vec<usize> =
        (0..).zip(plate.faces(1e-3).unwrap()).filter(|(_, f)| f.centroid.z < 1e-6 || f.centroid.z > 10.0 - 1e-6).map(|(i, _)| i).collect();
    assert_eq!(flat.len(), 2);
    for face in flat {
        let from = [FaceOrigin::Face { operand: 1, face }];
        let changes: Vec<Change> = told.faces.iter().filter(|f| f.origins == from).map(|f| f.change).collect();
        assert_eq!(changes, [Change::Kept], "face {face} of the plate");
    }
}

/// Only the first operand's ids live on in the result. Here a face comes from the second, with every
/// corner it had there; its edges have the ids of its old ones, and one of them bulges out now.
#[test]
fn an_edge_of_the_second_operand_is_not_known_by_its_id_alone() {
    let corners = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)].map(|(x, y)| Vec2::new(x, y));
    let straight = sides(&corners);
    let mut round = straight.clone();
    let (start, sweep) = (-std::f64::consts::FRAC_PI_4, std::f64::consts::FRAC_PI_2);
    round[1] = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 200f64.sqrt(), start, sweep };
    let (made, second) = (prism(round, Vec::new()), prism(straight, Vec::new()));
    let (made, second) = (made.scx_held().unwrap(), second.scx_held().unwrap());
    let (cap, edges) = floor(made);
    assert_eq!((cap, &edges), (floor(second).0, &floor(second).1));
    let mut changes = Changes::default();
    changes.faces.created = vec![(cap, Origins::new(vec![Origin::Operand(Operand::from_raw(1), Entity::Face(cap))]))];
    assert_eq!(change_of(cap, &history(made, &changes, &[made, second]), made), Change::Modified);
}

/// A block 200 x 100 x 20 whose lower edge at y = 100 is beveled by 1 mm gets the same bevel along its
/// lower edge at x = 200, as a chamfer and as a cut with a wedge. The two bevels meet at the corner
/// (200, 100, 1) of the face y = 100. The chamfer makes that corner anew at its place: the face bounds the
/// region it did.
#[test]
fn a_face_beside_a_corner_made_anew_at_its_place_is_kept() {
    let block = box_solid(Vec3::ZERO, Vec3::new(200.0, 100.0, 20.0)).unwrap();
    let block = chamfer(&block, &[Vec3::new(100.0, 100.0, 0.0)], 1.0).unwrap();
    let side = (0..).zip(block.faces(1e-3).unwrap()).find(|(_, f)| (f.centroid.y - 100.0).abs() < 1e-6).unwrap().0;
    let across = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    let corners = [(199.0, 0.0), (199.0, -1.0), (202.0, -1.0), (202.0, 3.0)].map(|(x, z)| Vec2::new(x, z));
    let wedge = extrude(&across, &[Region2 { outer: Loop2 { segs: sides(&corners) }, holes: Vec::new() }], -101.0, 1.0).unwrap().remove(0);
    let chamfered = chamfer(&block, &[Vec3::new(200.0, 50.0, 0.0)], 1.0).unwrap();
    let cut = boolean(&block, &wedge, BoolOp::Cut).unwrap().unwrap();
    for (made, how) in [(chamfered, "chamfer"), (cut, "cut")] {
        // It takes 100 x 1/2 away, less what the first bevel took of that: the integral of (1 - z)², 1/3.
        let taken = block.volume_at(0.0).unwrap() - made.volume_at(0.0).unwrap();
        assert!((taken - (50.0 - 1.0 / 3.0)).abs() < 1e-6, "{how}: {taken}");
        let from = [FaceOrigin::Face { operand: 0, face: side }];
        let changes: Vec<Change> = made.history().unwrap().faces.iter().filter(|f| f.origins == from).map(|f| f.change).collect();
        assert_eq!(changes, [Change::Kept], "{how}");
    }
}

// NEW: what follows asks for the stop, which the code before the repair swallowed.

/// The look at a face's edges ends once the stop is set, and the face isn't known to be as it was.
#[test]
fn a_stop_ends_the_look_at_a_face() {
    let body = many_sided();
    let body = body.scx_held().unwrap();
    let (cap, edges) = floor(body);
    let mut changes = Changes::default();
    changes.faces.replaced = vec![(cap, Touch::Boundary)];
    changes.edges.created = renewed(&edges);
    let stop = scx_num::budget::Stop::new();
    assert_eq!(change_of(cap, &super::told(body, &changes, &[body], &stop), body), Change::Kept);
    stop.set();
    assert_eq!(change_of(cap, &super::told(body, &changes, &[body], &stop), body), Change::Modified);
}

/// A cancel gives no history: what was found by then is not taken for an answer.
#[test]
fn a_cancelled_history_is_an_error() {
    let body = many_sided();
    let body = body.scx_held().unwrap();
    let mut changes = Changes::default();
    changes.faces.replaced = vec![(floor(body).0, Touch::Boundary)];
    let stop = crate::Stop::new();
    stop.stop();
    let told = stop.within(|| of(body, &changes, &[body]).map(|_| ()));
    assert!(matches!(told, Err(solidcraft_kernel_api::BackendError::Cancelled(_))), "{told:?}");
}
