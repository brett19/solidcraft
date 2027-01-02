#![allow(clippy::unwrap_used, clippy::panic)]

use std::f64::consts::{FRAC_PI_2, PI};

use solidcraft_kernel::{BoolOp, api, boolean, box_solid, cylinder, extrude, transform_matrix};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use super::hole_stacks;

/// #11615: the entry rise of a hole tilted along (3, 0, 4) / 5 on the top of a plate with twelve bores
/// looks only at the faces whose boxes hold the position, here the top face, and
/// still finds that face's rise, reach x 0.6 / 0.8. The old loop looked at every face.
#[test]
fn the_entry_rise_looks_only_at_faces_whose_boxes_hold_the_position() {
    let mut plate = box_solid(Vec3::ZERO, Vec3::new(80., 60., 10.)).unwrap();
    for i in 0..4 {
        for j in 0..3 {
            let bore = cylinder(Vec3::new(10. + 20. * f64::from(i), 10. + 20. * f64::from(j), -5.), Vec3::Z, 3.0, 20.0).unwrap();
            plate = boolean(&plate, &bore, BoolOp::Cut).unwrap().unwrap();
        }
    }
    let (s, c) = (0.6, 0.8);
    let at = Vec3::new(20., 30., 10.);
    let reach = 2.0;
    crate::entry_rise_body::FACES_LOOKED_AT.with(|n| n.set(0));
    let rise = crate::entry_rise_body::body_entry_rise(&plate, at, Vec3::new(s, 0., c), reach, 1e-6);
    let looked = crate::entry_rise_body::FACES_LOOKED_AT.with(core::cell::Cell::get);
    let faces = plate.face_count();
    assert!(faces >= 18, "{faces} faces");
    assert!((rise - reach * s / c).abs() < 1e-9, "rise {rise}, expected {}", reach * s / c);
    assert!(looked <= 3, "{looked} of {faces} faces looked at");
}

/// A hole of a body mirrored in the kernel is still a bore, where the mirror puts it: its wall's NURBS
/// form runs against its cylinder, and the shell's side is read as the cylinder's.
#[test]
fn a_mirrored_hole_is_still_a_bore() {
    let plate = box_solid(Vec3::ZERO, Vec3::new(30., 40., 20.)).unwrap();
    let hole = cylinder(Vec3::new(20., 20., -5.), Vec3::Z, 5.0, 30.0).unwrap();
    let holed = boolean(&plate, &hole, BoolOp::Cut).unwrap().unwrap();
    // The mirror in x = 0.
    let mirror = [[-1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
    let mirrored = transform_matrix(&holed, mirror).unwrap();
    let o = crate::hole_stacks_data::Options { touching: 0.05, axis_tolerance: 0.1, slots: false, diameters: Vec::new() };
    for (what, body, x) in [("source", &holed, 20.0), ("mirrored", &mirrored, -20.0)] {
        let Ok(read) = hole_stacks(&[body], &o) else { panic!("{what}: hole stacks refused") };
        assert_eq!(read.lone.len(), 1, "{what}: {:?}", read.lone);
        let h = &read.lone[0];
        assert!((h.at.x - x).abs() < 1e-6 && (h.at.y - 20.).abs() < 1e-6, "{what}: {h:?}");
        assert!((h.d - 10.).abs() < 1e-9 && (h.depth - 20.).abs() < 1e-6, "{what}: {h:?}");
        // From one face of the plate to the other, either way along z.
        let end = h.at.z + h.axis.z * h.depth;
        assert!(h.axis.z.abs() > 1. - 1e-9, "{what}: {h:?}");
        assert!([h.at.z, end].iter().all(|z| z.abs() < 1e-6 || (z - 20.).abs() < 1e-6) && (end - h.at.z).abs() > 19., "{what}: {h:?}");
    }
}

/// Test change: main asks this of a body another kernel holds, whose answers come from a solidcore
/// record; here the depths and sizes worked out by hand are asked of our own body.
///
/// By hand, in a 60 x 40 x 20 plate: a Ø10 bore
/// through it is 20 deep; one with a 2 mm chamfer at its top is 20 deep with the chamfer; a Ø6 slot
/// 10 between its ends' axes is one bore; a bore with a keyway beside it is one bore of its arc; and
/// a Ø8 bore leaning by the angle whose tangent is 3/4 reaches 20 / 0.8 = 25 along its axis between
/// the points where the axis meets the faces, and 8/2 * 3/4 = 3 further at each end.
#[test]
fn the_bores_of_a_plate_are_as_deep_as_worked_out_by_hand() {
    let plate = || box_solid(Vec3::ZERO, Vec3::new(60., 40., 20.)).unwrap();
    let cut = |body: solidcraft_kernel::Body, tool: solidcraft_kernel::Body| boolean(&body, &tool, BoolOp::Cut).unwrap().unwrap();
    let rod = |x: f64, y: f64, r: f64| cylinder(Vec3::new(x, y, -5.), Vec3::Z, r, 30.0).unwrap();
    let block = |min: [f64; 3], max: [f64; 3]| box_solid(Vec3::from(min), Vec3::from(max)).unwrap();
    let through = cut(plate(), rod(20., 20., 5.));
    let chamfered = solidcraft_kernel::chamfer(&through, &[Vec3::new(25., 20., 20.)], 2.0).unwrap();
    let end = |x: f64, start: f64| Seg2::Arc { center: Vec2::new(x, 20.), radius: 3., start, sweep: -PI };
    let side = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) };
    let round_ended = Loop2 { segs: vec![side([20., 23.], [30., 23.]), end(30., FRAC_PI_2), side([30., 17.], [20., 17.]), end(20., -FRAC_PI_2)] };
    let outline = Loop2::polygon(&[Vec2::new(0., 0.), Vec2::new(60., 0.), Vec2::new(60., 40.), Vec2::new(0., 40.)]);
    let slot = extrude(&Plane::XY, &[Region2 { outer: outline, holes: vec![round_ended] }], 0., 20.).unwrap().remove(0);
    let keyway = cut(through.clone(), block([20., 18., -5.], [28., 22., 25.]));
    let lean = Vec3::new(0.6, 0., 0.8);
    let leaning = cut(plate(), cylinder(Vec3::new(30., 20., 10.) - lean * 40., lean, 4.0, 80.0).unwrap());
    let two = cut(chamfered.clone(), rod(45., 20., 2.));
    for (what, body, depths, d) in [
        ("through", through, &[20.0][..], &[10.0][..]),
        ("chamfered", chamfered, &[20.0], &[10.0]),
        ("slot", slot, &[20.0], &[6.0]),
        ("keyway", keyway, &[20.0], &[10.0]),
        ("leaning", leaning, &[31.0], &[8.0]),
        ("two", two, &[20.0, 20.0], &[10.0, 4.0]),
        ("plain", plate(), &[], &[]),
    ] {
        let mut found = super::hole_bores(&body).unwrap();
        found.sort_by(|a, b| b.d.total_cmp(&a.d));
        assert_eq!(found.len(), depths.len(), "{what}: {found:?}");
        for ((b, depth), d) in found.iter().zip(depths).zip(d) {
            assert!((b.t[1] - b.t[0] - depth).abs() < 2e-5, "{what}: {b:?}, {depth} deep");
            assert!((b.d - d).abs() < 1e-9 && b.slot.is_some() == (what == "slot"), "{what}: {b:?}, diameter {d}");
        }
    }
}

/// A mesh body has no faces to read: it is a body without holes, alone and beside a plate.
#[test]
fn a_mesh_body_is_one_without_holes() {
    let corners = [Vec3::new(100., 0., 0.), Vec3::new(101., 0., 0.), Vec3::new(100., 1., 0.), Vec3::new(100., 0., 1.)];
    let mesh = solidcraft_kernel::mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]).unwrap();
    assert!(mesh.is_mesh() && super::hole_bores(&mesh).unwrap().is_empty());
    let plate = box_solid(Vec3::ZERO, Vec3::new(30., 40., 20.)).unwrap();
    let holed = boolean(&plate, &cylinder(Vec3::new(20., 20., -5.), Vec3::Z, 5.0, 30.0).unwrap(), BoolOp::Cut).unwrap().unwrap();
    let o = crate::hole_stacks_data::Options { touching: 0.05, axis_tolerance: 0.1, slots: false, diameters: Vec::new() };
    let read = hole_stacks(&[&mesh, &holed], &o).unwrap();
    assert!(read.stacks.is_empty() && read.lone.len() == 1 && read.lone[0].body == 1, "{read:?}");
}

/// A body of a kernel that gives neither its topology nor its faces is refused, not taken for one
/// without holes.
///
/// Test change: no kernel gives a record here, so `Mute` has none to fail at.
#[test]
fn a_held_body_that_answers_nothing_has_no_hole_answer() {
    #[derive(Debug)]
    struct Mute;
    impl api::HeldBody for Mute {
        fn backend(&self) -> api::BackendId {
            api::BackendId("mute")
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
    }
    let body = solidcraft_kernel::Body::held(std::sync::Arc::new(Mute));
    assert!(super::hole_bores(&body).is_err());
    let o = crate::hole_stacks_data::Options { touching: 0.05, axis_tolerance: 0.1, slots: false, diameters: Vec::new() };
    assert!(hole_stacks(&[&body], &o).is_err());
}
