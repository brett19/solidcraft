//! Parts as scx builds them: one cut in half, a round of its own, and a face that is not read. The
//! tests in `tests.rs` are main's.
use std::f64::consts::{PI, TAU};

use solidcraft_kernel::{Body, FaceSurface, box_solid, face_surface, fillet, loft, measure_mass, revolve_whole, sphere};
use solidcraft_math::det::DetMath;
use solidcraft_math::prelude::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};

use super::*;

type Mat = [[f64; 4]; 4];

/// The touch band (mm).
const TOUCH: f64 = 2e-5;
const IDENTITY: Mat = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

fn shift(by: Vec3) -> Mat {
    let [x, y, z, _] = IDENTITY;
    [x, y, z, [by.x, by.y, by.z, 1.0]]
}

/// The solid of the closed outline `points` (radius and height) turned whole about z.
fn turned(points: &[(f64, f64)]) -> Body {
    let corners: Vec<Vec2> = points.iter().map(|&(r, z)| Vec2::new(r, z)).collect();
    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    revolve_whole(&xz, &[Region2 { outer: Loop2::polygon(&corners), holes: Vec::new() }], Vec2::ZERO, Vec2::Y, TAU).unwrap().remove(0)
}

fn read(b: &Body) -> Curved {
    curved(b).expect("read as a curved part")
}

/// `a` where it is and `b` moved by `by`: clear by exactly `gap`, both ways round.
fn clear(a: &Curved, b: &Curved, by: [f64; 3], gap: f64) {
    let by = Vec3::new(by[0], by[1], by[2]);
    for got in [a.contact(&IDENTITY, b, &shift(by), TOUCH), b.contact(&IDENTITY, a, &shift(-by), TOUCH)] {
        let CurvedContact::Clear { gap: found, exact: true } = got else { panic!("{got:?}, true gap {gap}") };
        assert!(found <= gap + 1e-14 && found >= gap - GAP_EPS - 1e-14, "{found}, true {gap}");
    }
}

/// Half of a solid turned about z, the half where y is above 0. `at` are the corners (radius and
/// height) of its section, turning left, and `round` the centre of each side that is an arc (its
/// shorter one) and not straight.
fn half_turned(at: &[[f64; 2]], round: &[Option<[f64; 2]>]) -> Body {
    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
    let segs = (0..at.len())
        .map(|k| {
            let (a, b) = (v(at[k]), v(at[(k + 1) % at.len()]));
            let Some(center) = round[k].map(v) else { return Seg2::Line { a, b } };
            let (from, to) = (a - center, b - center);
            let sweep = from.cross(to).det_atan2(from.dot(to));
            Seg2::Arc { center, radius: from.len(), start: from.y.det_atan2(from.x), sweep }
        })
        .collect();
    // A turn goes toward the sketch's normal, which is -y here.
    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    let half = revolve_whole(&xz, &[Region2 { outer: Loop2 { segs }, holes: Vec::new() }], Vec2::ZERO, Vec2::Y, -PI).unwrap().remove(0);
    let middle = measure_mass(&half).unwrap().centroid;
    assert!(middle.y > 0.0, "the half where y is above 0: {middle:?}");
    half
}

/// The section of a block 8 high round a hole of radius 2.931 with a chamfer of 1.992 at its top.
const COUNTERSINK: [[f64; 2]; 5] = [[2.931, 0.0], [10.0, 0.0], [10.0, 8.0], [4.923, 8.0], [2.931, 6.008]];

/// A cone over a countersink cut in half, on its axis, its rims starting in the plane of the cut. It is
/// steeper than the countersink, so it comes down on the edge where that ends and the hole starts,
/// and with `left` to go that edge is `left` times the sine of its half-angle from its side. On the way
/// its lower rim, narrower than the hole, passes through the countersink's surface drawn on into the
/// hole, 0.496 before: that is not part of the block.
#[test]
fn a_cone_in_a_countersink_cut_in_half_is_as_near_as_its_edge() {
    let block = read(&half_turned(&COUNTERSINK, &[None; 5]));
    let ([low, top], height) = ([2.014, 4.669], 4.091);
    let slope: f64 = (top - low) / height;
    let cone = read(&turned(&[(0.0, 0.0), (low, 0.0), (top, height), (0.0, height)]));
    let [hole, edge] = COUNTERSINK[4];
    let rests = edge - (hole - low) / slope;
    assert!((25.979 - rests - 21.384).abs() < 5e-4, "{rests}");
    let sine = slope / 1f64.det_hypot(slope);
    // Where the rim is on the surface drawn on: a chamfer goes down 1 for each 1 in.
    let drawn_on = edge - (hole - low) - rests;
    assert!((drawn_on - 0.496).abs() < 5e-4, "{drawn_on}");
    for left in [0.7, drawn_on, 0.4, 0.1, 0.01] {
        clear(&block, &cone, [0.0, 0.0, rests + left], left * sine);
    }
}

/// Points of a face's surface past its ends, in line with the straight edges or arcs where it is cut
/// in half: none is on the face, whatever the surface.
#[test]
fn a_surface_past_the_end_of_its_face_is_off_it() {
    // The hole's wall, and what is between it and the top: a cone, a sphere, a torus.
    let cup = [COUNTERSINK[0], COUNTERSINK[1], COUNTERSINK[2], [24f64.sqrt(), 8.0], [2.931, 9.0 - (25.0 - 2.931 * 2.931f64).sqrt()]];
    let rounded = [COUNTERSINK[0], COUNTERSINK[1], COUNTERSINK[2], [4.931, 8.0], [2.931, 6.0]];
    for (at, centre) in [(COUNTERSINK, None), (cup, Some([0.0, 9.0])), (rounded, Some([4.931, 6.0]))] {
        let half = half_turned(&at, &[None, None, None, centre, None]);
        let (a, b) = (at[3], at[4]);
        // The section's side from the top to the wall, `t` of the way along.
        let along = |t: f64| match centre {
            None => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t],
            Some(c) => {
                let angle = |p: [f64; 2]| (p[1] - c[1]).det_atan2(p[0] - c[0]);
                let (from, to) = (angle(a), angle(b));
                // The shorter way round.
                let by = (to - from + 3.0 * PI).rem_euclid(TAU);
                let (s, co) = (from + (by - PI) * t).det_sin_cos();
                let r = (a[0] - c[0]).det_hypot(a[1] - c[1]);
                [c[0] + r * co, c[1] + r * s]
            }
        };
        let off = |faces: &[usize], [r, z]: [f64; 2], x: f64, y: f64| {
            solidcraft_kernel::point_closest(Vec3::new(x * r, y * r, z), &half, solidcraft_kernel::Members::Faces(faces)).unwrap().unwrap().distance
        };
        // The face in the middle of each side, by a point halfway round it.
        let face = |p: [f64; 2]| {
            let on: Vec<usize> = (0..half.face_count()).filter(|&f| off(&[f], p, 0.6, 0.8) < 1e-9).collect();
            let [f] = on[..] else { panic!("{centre:?}: {on:?} hold {p:?}") };
            f
        };
        let (bevel, hole) = (face(along(0.5)), face([2.931, 3.0]));
        let wall = |z: f64| (hole, [2.931, z], z > 0.0 && z < b[1]);
        let points = [-0.3, 0.5, 1.3].map(|t| (bevel, along(t), t > 0.0 && t < 1.0));
        for (f, p, on) in points.into_iter().chain([wall(-1.0), wall(3.0), wall(7.0)]) {
            for (x, y) in [(1.0, 0.0), (-1.0, 0.0), (0.6, 0.8)] {
                let d = off(&[f], p, x, y);
                assert!(if on { d < 1e-9 } else { d > 1e-3 }, "{centre:?}: face {f} at {p:?}, {x}: {d}");
            }
        }
    }
}

/// A box 20 wide with its upright edge at (10, 10) rounded 3 by the kernel: the round is read as a
/// cylinder about (7, 7), and a ball off it along the diagonal is its distance from that axis less
/// both radii away.
#[test]
fn a_round_of_the_kernels_own_is_measured_as_its_cylinder() {
    let block = box_solid(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 12.0)).unwrap();
    let rounded = fillet(&block, &[Vec3::new(10.0, 10.0, 6.0)], 3.0).unwrap();
    let rounds = (0..rounded.face_count())
        .filter(|&f| matches!(face_surface(&rounded, f), Some(FaceSurface::Cylinder { radius, .. }) if (radius - 3.0).abs() < 1e-9))
        .count();
    assert_eq!(rounds, 1);
    let ball = read(&sphere(Vec3::ZERO, 2.0).unwrap());
    let way = 0.5f64.sqrt();
    for gap in [1.0, 0.1, 1e-3] {
        let out = 7.0 + (3.0 + 2.0 + gap) * way;
        clear(&read(&rounded), &ball, [out, out, 6.0], gap);
    }
    // 0.5 deep in the round.
    let out = 7.0 + (3.0 + 2.0 - 0.5) * way;
    let got = read(&rounded).contact(&IDENTITY, &ball, &shift(Vec3::new(out, out, 6.0)), TOUCH);
    assert!(matches!(got, CurvedContact::Overlap { depth } if depth > TOUCH && depth <= 0.5 + 1e-9), "{got:?}");
}

/// A part with a free-form side is no curved part, so its contacts are left to the solids, which
/// do find them.
#[test]
fn a_part_with_a_free_form_side_is_left_to_the_solids() {
    let at = |z: f64, h: f64| {
        let corners = [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)];
        (Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y }, Region2 { outer: Loop2::polygon(&corners), holes: Vec::new() })
    };
    let bulged = loft(&[at(0.0, 5.0), at(10.0, 7.0), at(20.0, 5.0)]).unwrap();
    assert!((0..bulged.face_count()).any(|f| face_surface(&bulged, f).is_none()), "a free-form side");
    assert!(curved(&bulged).is_none());
    // Its side is 7 out at half its height: a ball of 1 at 7.5 is in it, one at 9 is not.
    for (x, shares) in [(7.5, true), (9.0, false)] {
        let ball = sphere(Vec3::new(x, 0.0, 10.0), 1.0).unwrap();
        let common = solidcraft_kernel::boolean(&bulged, &ball, solidcraft_kernel::BoolOp::Intersect);
        let volume: f64 = common.map_or(0.0, |b| measure_mass(&b).map_or(0.0, |m| m.volume));
        assert_eq!(volume > 0.1, shares, "{x}: {volume}");
    }
}
