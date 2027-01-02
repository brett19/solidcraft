//! Two boxes, 20 x 20 x 10 and 10 x 10 x 10 on top of it, taken apart and all 12 faces stitched: one
//! body of two solids that touch along a wall, 5000 mm³ and 2200 mm² with the wall on both sides. Once
//! with the upper box inside the lower one's edges, once flush with its front.
//!
//! The tests whose names end in `over_the_wall` fail on scx 0.10.0 and on the commits after it known
//! so far: given such a body as one operand, scx refuses every tool that reaches over the wall ("the
//! imprint's walk lost its way"). That is a fault of scx and is cured there. Until then the two solids
//! as two operands build. The values are by hand.

use std::f64::consts::PI;

use solidcraft_values::{Plane, Vec3};

use crate::build::{box_solid, cylinder};
use crate::ops::boolean;
use crate::{Body, BoolOp, SplitTool};

fn block(at: [f64; 3], size: [f64; 3]) -> Body {
    let a = Vec3::new(at[0], at[1], at[2]);
    box_solid(a, a + Vec3::new(size[0], size[1], size[2])).unwrap()
}

/// The lower box and the upper one, which starts at y = `y`.
fn boxes(y: f64) -> [Body; 2] {
    [block([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]), block([5.0, y, 10.0], [10.0, 10.0, 10.0])]
}

fn stitched(y: f64) -> Body {
    let faces: Vec<Body> = boxes(y).iter().flat_map(|b| crate::surfaces::unstitch(b, &[]).unwrap().0).collect();
    crate::surfaces::stitch_at_requested_tolerance(&faces.iter().collect::<Vec<_>>(), 0.0).unwrap()
}

/// The volume, the area and the number of solids.
fn size(body: &Body) -> (f64, f64, usize) {
    let area = (0..body.face_count()).map(|f| body.face_area(f).unwrap().unwrap()).sum();
    (crate::measure_mass(body).unwrap().volume, area, body.material_region_count())
}

#[track_caller]
fn is(what: &str, body: &Body, volume: f64, area: f64, solids: usize) {
    let (v, a, n) = size(body);
    assert!((v - volume).abs() < 1e-5 && (a - area).abs() < 1e-5 && n == solids, "{what}: {v}, {a}, {n} for {volume}, {area}, {solids}");
}

#[track_caller]
fn made(what: &str, a: &Body, b: &Body, op: BoolOp) -> Body {
    boolean(a, b, op).unwrap_or_else(|e| panic!("{what}: {e}")).unwrap_or_else(|| panic!("{what}: nothing is left"))
}

/// The places of the upper box: inside the lower one's edges, and flush with its front.
const PLACES: [f64; 2] = [5.0, 0.0];

/// A 10 x 4 x 10 box that reaches over the wall and out of both solids' sides.
fn bar(y: f64) -> Body {
    block([12.0, y + 2.0, 5.0], [10.0, 4.0, 10.0])
}

#[test]
fn the_stitch_is_one_body_of_two_solids() {
    for y in PLACES {
        is("stitch", &stitched(y), 5000.0, 2200.0, 2);
    }
}

#[test]
fn a_cut_beside_the_wall_leaves_the_other_solid() {
    for y in PLACES {
        let tool = cylinder(Vec3::new(2.5, 15.0, -1.0), Vec3::Z, 1.0, 22.0).unwrap();
        is("cut beside", &made("cut beside", &stitched(y), &tool, BoolOp::Cut), 5000.0 - 10.0 * PI, 2200.0 + 18.0 * PI, 2);
    }
}

/// The way round the fault, and what the Booleans below must add up to.
#[test]
fn the_two_solids_as_two_operands_build() {
    for y in PLACES {
        let solids = stitched(y).lumps().unwrap();
        assert_eq!(solids.len(), 2);
        is("join", &made("join", &solids[0], &solids[1], BoolOp::Union), 5000.0, 2000.0, 1);
        let tool = cylinder(Vec3::new(10.0, y + 2.0, -1.0), Vec3::Z, 1.0, 22.0).unwrap();
        let cut: Vec<_> = solids.iter().map(|s| size(&made("cut", s, &tool, BoolOp::Cut))).collect();
        let (volume, area) = (cut[0].0 + cut[1].0, cut[0].1 + cut[1].1);
        assert!((volume - (5000.0 - 20.0 * PI)).abs() < 1e-5 && (area - (2200.0 + 36.0 * PI)).abs() < 1e-5, "{volume}, {area}");
    }
}

/// Each solid keeps its side of the wall, with a hole of radius 2 in it.
#[test]
fn a_hole_over_the_wall() {
    for y in PLACES {
        let through = cylinder(Vec3::new(10.0, y + 2.5, -1.0), Vec3::Z, 2.0, 22.0).unwrap();
        is("through", &made("through", &stitched(y), &through, BoolOp::Cut), 5000.0 - 80.0 * PI, 2200.0 + 64.0 * PI, 2);
        let blind = cylinder(Vec3::new(10.0, y + 2.5, 5.0), Vec3::Z, 2.0, 16.0).unwrap();
        is("blind", &made("blind", &stitched(y), &blind, BoolOp::Cut), 5000.0 - 60.0 * PI, 2200.0 + 52.0 * PI, 2);
    }
}

#[test]
fn a_box_cut_over_the_wall() {
    for y in PLACES {
        is("cut", &made("cut", &stitched(y), &bar(y), BoolOp::Cut), 4780.0, 2310.0, 2);
    }
}

#[test]
fn what_a_box_shares_over_the_wall() {
    for y in PLACES {
        is("intersect", &made("intersect", &stitched(y), &bar(y), BoolOp::Intersect), 220.0, 278.0, 2);
    }
}

/// A box that joins both solids makes them one, and the wall goes.
#[test]
fn a_box_joined_over_the_wall() {
    for y in PLACES {
        is("join", &made("join", &stitched(y), &bar(y), BoolOp::Union), 5180.0, 2106.0, 1);
    }
}

#[test]
fn a_box_less_both_solids_over_the_wall() {
    for y in PLACES {
        is("as the tool", &made("as the tool", &bar(y), &stitched(y), BoolOp::Cut), 180.0, 226.0, 1);
    }
}

/// Half of each box on either side. Only the box at the front fails today.
#[test]
fn a_plane_across_both_solids_over_the_wall() {
    let plane = Plane { origin: Vec3::new(10.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z };
    for y in PLACES {
        let halves = crate::split_body(&stitched(y), &SplitTool::Plane(plane)).unwrap_or_else(|e| panic!("split at {y}: {e}"));
        assert_eq!(halves.len(), 2, "split at {y}");
        for half in &halves {
            is("half", half, 2500.0, 1400.0, 2);
        }
    }
}
