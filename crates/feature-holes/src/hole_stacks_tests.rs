//! Tests for [`super`]: bores read from a body's faces, and the stacks among bodies' bores.
//! Every expected value is derived by hand from the fixture's geometry.

#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcraft_kernel::{BoolOp, Body, boolean, extrude, revolve};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use super::{Bore, Options, Slot, bores, stacks};

fn p(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn line(a: Vec2, b: Vec2) -> Seg2 {
    Seg2::Line { a, b }
}

fn arc(center: Vec2, radius: f64, start: f64, sweep: f64) -> Seg2 {
    Seg2::Arc { center, radius, start, sweep }
}

/// A 20 mm square about the origin.
fn square() -> Loop2 {
    Loop2::polygon(&[p(-10.0, -10.0), p(10.0, -10.0), p(10.0, 10.0), p(-10.0, 10.0)])
}

/// `regions` on the XY plane extruded from z = `z0` to `z1`, as one body.
fn plate(regions: &[Region2], z0: f64, z1: f64) -> Body {
    let mut bodies = extrude(&Plane::XY, regions, z0, z1).unwrap();
    assert_eq!(bodies.len(), 1);
    bodies.remove(0)
}

/// The square plate from z = `z0` to `z1` with the hole `hole` (clockwise) through it.
fn holed(hole: Loop2, z0: f64, z1: f64) -> Body {
    plate(&[Region2 { outer: square(), holes: vec![hole] }], z0, z1)
}

/// The bores of `body`.
fn bores_of(body: &Body) -> Vec<Bore> {
    bores(&body.view().unwrap()).unwrap_or_default()
}

/// A bore's wall's extent in world z, low to high (each fixture's axis is along z).
fn span_z(b: &Bore) -> [f64; 2] {
    let (a, c) = (b.point.z + b.t[0] * b.axis.z, b.point.z + b.t[1] * b.axis.z);
    [a.min(c), a.max(c)]
}

fn near(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6
}

/// The plate with the profile `outline` (in the XZ half plane x >= 0, as (x, z)) turned a full
/// turn about the z axis cut out of it: a hole with the outline's steps and cones.
fn turned_hole(z0: f64, z1: f64, outline: &[Vec2]) -> Body {
    let plate = plate(&[Region2 { outer: square(), holes: Vec::new() }], z0, z1);
    // The profile plane: sketch x = +X, sketch y = +Z.
    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    let region = Region2 { outer: Loop2::polygon(outline), holes: Vec::new() };
    let cutter = revolve(&xz, &[region], Vec2::ZERO, Vec2::new(0.0, 1.0), TAU).unwrap();
    assert_eq!(cutter.len(), 1);
    boolean(&plate, &cutter[0], BoolOp::Cut).unwrap().unwrap()
}

#[test]
fn two_halves_of_one_cylinder_close_into_one_round_hole() {
    // A hole drawn as two half circles: its wall comes as two half faces on one cylinder, each
    // with two sides on one diameter and no seam, the halves' openings opposed.
    let body = holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -PI), arc(Vec2::ZERO, 2.5, PI, -PI)] }, 0.0, 2.5);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.5]), "{b:?}");
    assert_eq!(b[0].slot, None, "{b:?}");
}

#[test]
fn a_round_hole_is_one_bore_with_its_extent() {
    // A 2 mm plate with a Ø5 hole through it.
    let b = bores_of(&holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -TAU)] }, 0.0, 2.0));
    assert_eq!(b.len(), 1, "{b:?}");
    assert!(b[0].point.x.abs() < 1e-9 && b[0].point.y.abs() < 1e-9, "{b:?}");
    assert!((b[0].axis.z.abs() - 1.0).abs() < 1e-9, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
    assert_eq!(b[0].slot, None);
}

#[test]
fn a_boss_is_not_a_bore() {
    // A solid round pin: its wall's material is inside the cylinder.
    let pin = plate(&[Region2 { outer: Loop2::circle(Vec2::ZERO, 2.5), holes: Vec::new() }], 0.0, 2.0);
    assert!(bores_of(&pin).is_empty());
}

#[test]
fn two_facing_half_walls_are_one_slot() {
    // An obround slot Ø6 and 3 mm thick, its ends' centres at the origin and at (0, 6): the end
    // at the origin bulges −y, the other +y, so the slot is 12 mm long overall. Clockwise.
    let slot = Loop2 {
        segs: vec![
            arc(Vec2::ZERO, 3.0, 0.0, -PI),
            line(p(-3.0, 0.0), p(-3.0, 6.0)),
            arc(p(0.0, 6.0), 3.0, PI, -PI),
            line(p(3.0, 6.0), p(3.0, 0.0)),
        ],
    };
    let b = bores_of(&holed(slot, 0.0, 3.0));
    assert_eq!(b.len(), 1, "{b:?}");
    let s = b[0].slot.expect("one slot");
    assert!(b[0].point.x.abs() < 1e-9 && (b[0].point.y - 3.0).abs() < 1e-9, "{b:?}");
    assert!((b[0].d - 6.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 3.0]), "{b:?}");
    assert!((s.length - 12.0).abs() < 1e-9, "{s:?}");
    assert!((s.along.y.abs() - 1.0).abs() < 1e-9, "{s:?}");
}

#[test]
fn a_countersink_extends_the_walls_extent() {
    // The wall (Ø5) from z = 0 to 0.5, and above it a 90° countersink from Ø5 to Ø8 at the top
    // face z = 2, which the wall's extent runs through.
    let body = turned_hole(0.0, 2.0, &[p(0.0, -1.0), p(2.5, -1.0), p(2.5, 0.5), p(4.0, 2.0), p(4.0, 3.0), p(0.0, 3.0)]);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
}

#[test]
fn a_drill_point_does_not_extend_the_wall() {
    // A blind Ø5 hole from the top face z = 2 down to z = 0, and below it a cone whose rim
    // matches the wall but which narrows away from it (to Ø4 at z = -0.5): the bore's own
    // closed tip, not an opening, so the wall keeps its own extent.
    let body = turned_hole(-1.0, 2.0, &[p(0.0, -0.5), p(2.0, -0.5), p(2.5, 0.0), p(2.5, 3.0), p(0.0, 3.0)]);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
}

#[test]
fn a_bitten_wall_is_not_a_bore() {
    // A quarter of a Ø6 hole at a plate's corner: two sides a quarter turn apart, no seam.
    let outline = Loop2 {
        segs: vec![
            line(p(3.0, 0.0), p(10.0, 0.0)),
            line(p(10.0, 0.0), p(10.0, 10.0)),
            line(p(10.0, 10.0), p(0.0, 10.0)),
            line(p(0.0, 10.0), p(0.0, 3.0)),
            arc(Vec2::ZERO, 3.0, FRAC_PI_2, -FRAC_PI_2),
        ],
    };
    let body = plate(&[Region2 { outer: outline, holes: Vec::new() }], 0.0, 2.0);
    assert!(bores_of(&body).is_empty());
}

fn hole(point: [f64; 3], t: [f64; 2], d: f64) -> Bore {
    Bore { point: Vec3::from(point), axis: Vec3::new(0.0, 0.0, 1.0), d, t, slot: None }
}

fn opts() -> Options {
    Options { touching: 0.05, axis_tolerance: 0.1 }
}

#[test]
fn three_coaxial_holes_are_one_stack() {
    let (a, b, c) = (hole([20.0, 15.0, 0.0], [0.0, 2.0], 5.2), hole([20.0, 15.0, 2.0], [0.0, 3.0], 5.2), hole([20.0, 15.0, 5.0], [0.0, 2.0], 5.2));
    let s = stacks(&[&[a], &[b], &[c]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    // From the top down: −z, starting on the top plate's top face.
    assert_eq!(st.axis, Vec3::new(0.0, 0.0, -1.0));
    assert!((st.start.x - 20.0).abs() < 1e-9 && (st.start.y - 15.0).abs() < 1e-9 && (st.start.z - 7.0).abs() < 1e-9, "{st:?}");
    assert!((st.grip - 7.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.iter().map(|l| l.body).collect::<Vec<_>>(), vec![2, 1, 0]);
    assert_eq!(st.layers[0].t, [0.0, 2.0]);
    assert_eq!(st.layers[1].t, [2.0, 5.0]);
    assert_eq!(st.layers[2].t, [5.0, 7.0]);
    assert!(s.lone.is_empty(), "{s:?}");
}

#[test]
fn a_hole_two_tenths_off_is_no_stack() {
    let (a, b) = (hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0), hole([0.2, 0.0, 2.0], [0.0, 2.0], 5.0));
    let s = stacks(&[std::slice::from_ref(&a), std::slice::from_ref(&b)], &opts()).unwrap();
    assert!(s.stacks.is_empty(), "{s:?}");
    assert_eq!(s.lone.iter().map(|h| (h.body, h.d)).collect::<Vec<_>>(), vec![(0, 5.0), (1, 5.0)]);
    let loose = Options { touching: 0.05, axis_tolerance: 0.3 };
    let s = stacks(&[&[a], &[b]], &loose).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
}

#[test]
fn a_counterbore_and_its_hole_are_one_layer_of_their_narrowest_opening() {
    let through = hole([0.0, 0.0, 0.0], [0.0, 0.8], 5.0);
    let cbore = hole([0.0, 0.0, 0.8], [0.0, 1.2], 9.0);
    let plate = hole([0.0, 0.0, 2.0], [0.0, 2.0], 5.5);
    let s = stacks(&[&[through, cbore], &[plate]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    assert!((st.grip - 4.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.len(), 2, "{st:?}");
    assert_eq!(st.layers[0].d, 5.5);
    assert_eq!(st.layers[0].t, [0.0, 2.0]);
    assert_eq!(st.layers[1].d, 5.0);
    assert_eq!(st.layers[1].t, [2.0, 4.0]);
    assert!(s.lone.is_empty(), "{s:?}");
}

#[test]
fn plates_a_millimetre_apart_are_no_stack() {
    let (a, b) = (hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0), hole([0.0, 0.0, 3.0], [0.0, 2.0], 5.0));
    let s = stacks(&[std::slice::from_ref(&a), std::slice::from_ref(&b)], &opts()).unwrap();
    assert!(s.stacks.is_empty(), "{s:?}");
    assert_eq!(s.lone.len(), 2);
    let wide = Options { touching: 1.0, axis_tolerance: 0.1 };
    let s = stacks(&[&[a], &[b]], &wide).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
}

#[test]
fn two_stacks_on_one_axis() {
    let (a, b, c, d) = (
        hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 2.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 10.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 12.0], [0.0, 2.0], 5.0),
    );
    let s = stacks(&[&[a, c], &[b, d]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 2, "{s:?}");
    assert!(s.stacks.iter().all(|st| (st.grip - 4.0).abs() < 1e-9), "{s:?}");
}

#[test]
fn a_round_hole_over_a_slot_is_a_stack() {
    let sl = Bore {
        point: Vec3::new(20.0, 15.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(0.0, 1.0, 0.0) }),
    };
    // The round hole sits 2 mm off the slot's centre, over its length.
    let round = hole([20.0, 17.0, 3.0], [0.0, 2.0], 6.0);
    let s = stacks(&[&[sl], &[round]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    assert!((st.grip - 5.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.len(), 2, "{st:?}");
    assert!(st.layers[0].slot.is_none(), "{st:?}");
    assert!(st.layers[1].slot.is_some(), "{st:?}");
}

#[test]
fn slots_on_one_centre_line_stack_through_their_shared_middle() {
    let sl = |x: f64| Bore {
        point: Vec3::new(x, 10.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
    };
    let s = stacks(&[&[sl(10.0)], &[sl(11.0)]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    assert!((s.stacks[0].grip - 3.0).abs() < 1e-9, "{s:?}");
    assert_eq!(s.stacks[0].layers.len(), 2, "{s:?}");
    // Through the middle of the length they share ([8, 13] in x): the first slot's own
    // centre (x=10) would be the wrong answer.
    let st = &s.stacks[0];
    assert!((st.start.x - 10.5).abs() < 1e-9 && (st.start.y - 10.0).abs() < 1e-9 && (st.start.z - 3.0).abs() < 1e-9, "{st:?}");
    assert!(st.axis.z < -0.999, "{st:?}");
}

#[test]
fn a_chain_of_slots_past_its_own_start_stacks_in_runs() {
    // Four slots, each centred 5 mm from the last: every pair meets its neighbour, but the
    // first and last share nothing, so no one axis runs through all four. Two bodies carry
    // the same chain: it answers two stacks (the runs [0, 5] and [10, 15]), not one on the
    // first slot's centre.
    let sl = |x: f64| Bore {
        point: Vec3::new(x, 10.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
    };
    let a = [sl(0.0), sl(5.0), sl(10.0), sl(15.0)];
    let b = a.clone();
    let s = stacks(&[&a, &b], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 2, "{s:?}");
    assert_eq!(s.lone.len(), 0, "{s:?}");
    // The runs' axes: through the middle of what each shares (x = 2.5 and 12.5).
    let starts: Vec<f64> = s.stacks.iter().map(|st| st.start.x).collect();
    assert!(starts.iter().any(|x| (x - 2.5).abs() < 1e-9) && starts.iter().any(|x| (x - 12.5).abs() < 1e-9), "{s:?}");
}

#[test]
fn a_bore_far_along_the_axis_holds_no_slot() {
    // A round bore a hundred millimetres along the slots' axis, within the axis tolerance of
    // the lower slot but past it from the upper: it never runs with either, so the slots
    // still stack with each other and the bore answers lone.
    let sl = |y: f64, z0: f64| Bore {
        point: Vec3::new(0.0, y, z0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 2.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
    };
    // Across the slots' length (their centre segments swallow any offset along it): the
    // bore 0.06 from the lower slot and 0.15 from the upper, the slots 0.09 apart.
    let a = [sl(10.0, 0.0), hole([0.0, 9.94, 100.0], [0.0, 2.0], 6.0)];
    let b = [sl(10.09, 2.0)];
    let s = stacks(&[&a, &b], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    assert_eq!(s.stacks[0].layers.len(), 2, "{s:?}");
    assert_eq!(s.lone.len(), 1, "{s:?}");
}

#[test]
fn too_many_nearly_coaxial_holes_refuse() {
    let far: Vec<Bore> = (0..2000).map(|i| hole([0.0, 0.0, f64::from(i)], [0.0, 0.1], 5.0)).collect();
    let near: Vec<Bore> = (0..2000).map(|i| hole([0.1, 0.0, f64::from(i)], [0.0, 0.1], 5.0)).collect();
    assert!(stacks(&[&far, &near], &opts()).is_err());
}
