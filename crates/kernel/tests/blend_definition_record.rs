//! A round on a bore's rim (a plane square to a cylinder's axis) survives save and reopen, the
//! reopened body takes later operations, and a ray onto it meets one of its faces with its
//! outward normal.

use scx_surface::Surface;
use solidcraft_geom::prelude::*;
use solidcraft_kernel::*;
use solidcraft_values::Vec3;

/// The faces of the body that are neither planes nor cylinders: the round's.
fn blends(body: &Body) -> Vec<usize> {
    let brep = body.scx().unwrap();
    (0..body.face_count())
        .filter(|&i| !matches!(brep.face(body.face_id(i).unwrap()).unwrap().surface(), Surface::Plane(_) | Surface::Cylinder(_)))
        .collect()
}

fn rounded_bore() -> Body {
    let block = box_solid(Vec3::ZERO, Vec3::new(30.0, 30.0, 10.0)).unwrap();
    let bore = cylinder(Vec3::new(15.0, 15.0, 0.0), Vec3::Z, 5.0, 10.0).unwrap();
    let drilled = boolean(&block, &bore, BoolOp::Cut).unwrap().unwrap();
    fillet(&drilled, &[Vec3::new(20.0, 15.0, 10.0)], 0.3).unwrap()
}

/// Saved and reopened, the body has the same round faces and the same measure.
#[test]
fn a_round_survives_save_and_reopen() {
    let body = rounded_bore();
    let faces = blends(&body);
    assert!(!faces.is_empty(), "the bore's rim is rounded");
    let reopened = decode_native_body(&encode_native_body(&body).unwrap()).unwrap();
    assert_eq!(blends(&reopened), faces, "reopened, the same faces are the round's");
    let (a, b) = (measure(&body).unwrap(), measure(&reopened).unwrap());
    assert_eq!((a.faces, a.edges, a.vertices), (b.faces, b.edges, b.vertices));
    assert!((a.volume - b.volume).abs() < 1e-9, "{} vs {}", a.volume, b.volume);
}

/// A reopened body with a round takes later operations: a shell open at the top.
#[test]
fn a_reopened_round_takes_a_shell() {
    let body = rounded_bore();
    let reopened = decode_native_body(&encode_native_body(&body).unwrap()).unwrap();
    let shelled = shell(&reopened, &[Vec3::new(2.0, 2.0, 0.0)], 1.0).unwrap();
    assert!(shelled.validity().is_empty(), "{:?}", shelled.validity());
}

/// A ray onto the round meets one of its blend faces, evaluated on its net: halfway around the
/// rim's torus (bore radius 5, round 0.3), at 45° between the top and the bore, the point is on
/// the round and the normal its outward one there, into the bore and up.
#[test]
fn a_ray_onto_the_round_meets_its_blend_face_with_its_normal() {
    let body = rounded_bore();
    let faces = blends(&body);
    let h = 0.5f64.sqrt();
    let normal = Vec3::new(-h, 0.0, h);
    let point = Vec3::new(15.0 + 5.3 - 0.3 * h, 15.0, 9.7 + 0.3 * h);
    let hit = body.fire_ray(point + normal * 10.0, normal * -1.0).unwrap().expect("the ray meets the round");
    assert!(faces.contains(&hit.face), "face {} is not one of the blends {faces:?}", hit.face);
    assert!((hit.point - point).len() < 1e-6, "{hit:?}");
    assert!((hit.normal - normal).len() < 1e-6, "{hit:?}");
    assert!((hit.depth - 10.0).abs() < 1e-6, "{hit:?}");
}
