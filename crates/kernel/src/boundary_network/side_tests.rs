use super::*;
use crate::boundary_surface;
use crate::continuity_order::Continuity;

fn curve(source: CurveSource<'_>) -> BoundaryCurve<'_> {
    BoundaryCurve { label: "c".into(), source, continuity: Continuity::G0, strength: 1.0 }
}

fn line(a: [f64; 3], b: [f64; 3], back: bool) -> BoundaryCurve<'static> {
    let (a, b) = (Vec3::from(a), Vec3::from(b));
    curve(CurveSource::Points(if back { vec![b, a] } else { vec![a, b] }))
}

fn point(p: [f64; 3]) -> BoundaryCurve<'static> {
    curve(CurveSource::Point(Vec3::from(p)))
}

/// The one face's outside, at a point inside it.
fn normal(body: &Body) -> Vec3 {
    body.face_normal_at(0, body.point_inside_face(0).unwrap()).unwrap().unwrap()
}

/// `made`'s side, checked against the way its face is seen to face: `turn` is the way the side is
/// measured against. The sheet turned over has the other side.
fn checked(made: &Body, u: &[BoundaryCurve], v: &[BoundaryCurve], turn: Vec3, what: &str) -> NetworkSide {
    let side = network_side(made, u, v).unwrap().unwrap_or_else(|| panic!("{what}: no side"));
    let seen = normal(made).dot(turn);
    assert!(seen.abs() > 0.3, "{what}: {seen}");
    assert_eq!(side.with, seen > 0.0, "{what}");
    let over = crate::reverse_faces(made, &[]).unwrap();
    assert_eq!(network_side(&over, u, v).unwrap(), Some(side.turned()), "{what}: turned over");
    side
}

/// Four lines round a square, each drawn either way and each pair listed either way round: the
/// side is measured against the lists, never against how a line is drawn.
#[test]
fn crossing_curves_say_the_side_by_their_order_alone() {
    for case in 0..64 {
        let bit = |k: u32| case >> k & 1 == 1;
        let mut u = [line([0.0, 0.0, 0.0], [10.0, 0.0, 1.0], bit(0)), line([0.0, 10.0, 0.0], [10.0, 10.0, 0.0], bit(1))];
        let mut v = [line([0.0, 0.0, 0.0], [0.0, 10.0, 0.0], bit(2)), line([10.0, 0.0, 1.0], [10.0, 10.0, 0.0], bit(3))];
        if bit(4) {
            u.reverse();
        }
        if bit(5) {
            v.reverse();
        }
        let made = boundary_surface(&u, &v).unwrap();
        let turn = if bit(4) == bit(5) { Vec3::Z } else { Vec3::Z * -1.0 };
        assert_eq!(checked(&made, &u, &v, turn, &format!("case {case:06b}")).of, SideOf::Crossing);
    }
}

/// A side that is a point, in either direction and at either end.
#[test]
fn a_three_sided_surface_says_its_side() {
    let far = || line([10.0, -4.0, 0.0], [10.0, 6.0, 0.0], false);
    let legs = || [line([0.0, 0.0, 0.0], [10.0, -4.0, 0.0], false), line([10.0, 6.0, 0.0], [0.0, 0.0, 0.0], false)];
    for flip in [false, true] {
        let mut ends = [point([0.0; 3]), far()];
        if flip {
            ends.reverse();
        }
        let up = if flip { Vec3::Z * -1.0 } else { Vec3::Z };
        // The first leg runs from the point to the far line, and the second lies on its left.
        let made = boundary_surface(&legs(), &ends).unwrap();
        checked(&made, &legs(), &ends, up, "legs first");
        let made = boundary_surface(&ends, &legs()).unwrap();
        checked(&made, &ends, &legs(), up * -1.0, "point first");
    }
}

/// Two or three lines one way: the side is measured from the first one's own direction.
#[test]
fn curves_in_one_direction_say_the_side_by_the_first_ones_direction() {
    for (n, back, up) in (2..=3).flat_map(|n| [(n, false, 1.0), (n, true, -1.0)]) {
        let u: Vec<_> = (0..n).map(|k| line([0.0, 5.0 * f64::from(k), 0.0], [10.0, 5.0 * f64::from(k), 0.0], back && k == 0)).collect();
        let made = boundary_surface(&u, &[]).unwrap();
        let side = checked(&made, &u, &[], Vec3::Z * up, &format!("{n} lines, first back: {back}"));
        assert_eq!(side.of, SideOf::Along { runs: None });
    }
}

/// Edges of a block: the direction the kernel stored the first edge in is saved with the side, so
/// that an edge stored the other way round next time still says the same side.
#[test]
fn an_edges_own_direction_goes_with_the_side() {
    let block = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 6.0, 4.0)).unwrap();
    let edge = |x: f64, y: f64, z: f64| curve(CurveSource::Edges { body: &block, at: vec![Vec3::new(x, y, z)] });
    let u = [edge(5.0, 0.0, 4.0), line([0.0, 0.0, 9.0], [10.0, 0.0, 9.0], false)];
    let made = boundary_surface(&u, &[]).unwrap();
    let side = network_side(&made, &u, &[]).unwrap().unwrap();
    let SideOf::Along { runs: Some(runs) } = side.of else { panic!("{side:?}") };
    assert!(runs.y.abs() < 1e-9 && runs.z.abs() < 1e-9 && (runs.x.abs() - 10.0).abs() < 1e-6, "{runs:?}");
    checked(&made, &u, &[], runs.cross(Vec3::Z).normalized().unwrap(), "an edge first");

    let stored = |runs: Vec3, with: bool| NetworkSide { of: SideOf::Along { runs: Some(runs) }, with };
    let there = stored(Vec3::X, true);
    assert_eq!(there.faces_as(&stored(Vec3::X * 7.0, true)), Some(true));
    assert_eq!(there.faces_as(&stored(Vec3::X * -1.0, true)), Some(false), "the edge runs the other way");
    assert_eq!(there.faces_as(&stored(Vec3::X * -1.0, false)), Some(true));
    assert_eq!(there.faces_as(&stored(Vec3::Y, true)), None, "square to it says nothing");
    assert_eq!(there.faces_as(&NetworkSide { of: SideOf::Crossing, with: true }), None);
}

/// Two circles over each other: a ring has no ends, and its own direction says the side.
#[test]
fn a_tube_between_rings_says_its_side() {
    use solidcraft_values::Vec2;
    use std::f64::consts::TAU;
    for (sweep, out) in [(TAU, 1.0), (-TAU, -1.0)] {
        let ring = |z: f64| {
            let plane = Plane { origin: Vec3::new(0.0, 0.0, z), ..Plane::XY };
            let segs = vec![Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 5.0, start: 0.0, sweep }];
            curve(CurveSource::Sketch { plane, segs })
        };
        let u = [ring(0.0), ring(8.0)];
        let made = boundary_surface(&u, &[]).unwrap();
        // Counterclockwise from above and up: the turn from the ring's way to up points outward.
        let at = made.point_inside_face(0).unwrap();
        checked(&made, &u, &[], Vec3::new(at.x, at.y, 0.0).normalized().unwrap() * out, "ring");
    }
}
