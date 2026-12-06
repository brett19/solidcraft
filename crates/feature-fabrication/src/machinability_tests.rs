//! Tests for [`super`]: rounds, corners and undercuts read from extruded bodies. Every expected
//! value is derived by hand from the fixture's geometry. (Thin walls need faces whose trims the
//! query can decide on; the engine's tests cover them on real bodies.)

#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, TAU};

use scx_brep::Brep;
use solidcraft_kernel::query::Query;
use solidcraft_kernel::{Body, extrude};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use super::{Report, analyse};
use crate::brep_view::View;

fn p(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// `outer` (counter-clockwise) less `holes` (clockwise) on `plane`, extruded from 0 to `depth`.
fn prism(plane: &Plane, outer: Loop2, holes: Vec<Loop2>, depth: f64) -> Body {
    let mut bodies = extrude(plane, &[Region2 { outer, holes }], 0.0, depth).unwrap();
    assert_eq!(bodies.len(), 1);
    bodies.remove(0)
}

fn run(body: &Body, setups: &[Vec3]) -> Report {
    analyse(&Query::of(body), setups, 1.5, 3.0).unwrap_or_else(|e| panic!("{e}"))
}

/// A 10 mm square block, 2 mm tall, with a quarter of a radius 3 hole at its corner at the
/// origin: a quarter cylinder wall from the +x side round to the +y side, the material outside
/// the cylinder.
fn quarter_hollow() -> Body {
    let outline = Loop2 {
        segs: vec![
            Seg2::Line { a: p(3.0, 0.0), b: p(10.0, 0.0) },
            Seg2::Line { a: p(10.0, 0.0), b: p(10.0, 10.0) },
            Seg2::Line { a: p(10.0, 10.0), b: p(0.0, 10.0) },
            Seg2::Line { a: p(0.0, 10.0), b: p(0.0, 3.0) },
            Seg2::Arc { center: Vec2::ZERO, radius: 3.0, start: FRAC_PI_2, sweep: -FRAC_PI_2 },
        ],
    };
    prism(&Plane::XY, outline, Vec::new(), 2.0)
}

/// A quarter of a radius 3 disc, 2 mm tall: its round wall has the material inside.
fn quarter_boss() -> Body {
    let outline = Loop2 {
        segs: vec![
            Seg2::Line { a: p(0.0, 0.0), b: p(3.0, 0.0) },
            Seg2::Arc { center: Vec2::ZERO, radius: 3.0, start: 0.0, sweep: FRAC_PI_2 },
            Seg2::Line { a: p(0.0, 3.0), b: p(0.0, 0.0) },
        ],
    };
    prism(&Plane::XY, outline, Vec::new(), 2.0)
}

/// A 20 mm square plate, 2 mm tall, with a radius 3 hole through it.
fn holed() -> Body {
    let square = Loop2::polygon(&[p(-10.0, -10.0), p(10.0, -10.0), p(10.0, 10.0), p(-10.0, 10.0)]);
    let hole = Loop2 { segs: vec![Seg2::Arc { center: Vec2::ZERO, radius: 3.0, start: 0.0, sweep: -TAU }] };
    prism(&Plane::XY, square, vec![hole], 2.0)
}

#[test]
fn a_concave_wall_along_a_setup_is_a_round() {
    let body = quarter_hollow();
    let r = run(&body, &[Vec3::Z]);
    assert_eq!(r.rounds.len(), 1, "{r:?}");
    let round = r.rounds[0];
    assert_eq!(round.setup, 0);
    assert!((round.radius - 3.0).abs() < 1e-12, "{round:?}");
    assert!((round.depth - 2.0).abs() < 1e-9, "{round:?}");
    // The setups come back as unit directions, whatever length they were given.
    let scaled = run(&body, &[Vec3::new(0.0, 0.0, -7.0)]);
    assert_eq!(scaled.setups, vec![Vec3::new(0.0, 0.0, -1.0)]);
    assert_eq!(scaled.rounds.len(), 1, "an axis along a setup either way round");
}

#[test]
fn a_convex_a_sideways_or_a_closed_wall_is_no_round() {
    // Material inside the cylinder: a boss's wall.
    assert!(run(&quarter_boss(), &[Vec3::Z]).rounds.is_empty());
    // A setup square to the axis: the cutter does not run along it.
    assert!(run(&quarter_hollow(), &[Vec3::X]).rounds.is_empty());
    // A wall that closes round its axis (a seam, an edge used twice) is a hole, drilled.
    assert!(run(&holed(), &[Vec3::Z]).rounds.is_empty());
}

/// A block 5 mm tall about the origin with a wedge `degrees` wide cut out of it at the origin,
/// from the +x axis counter-clockwise: the two walls of the wedge meet along the z axis in an
/// inside corner (none at 180°, where they are one plane).
fn wedge(degrees: f64) -> Body {
    let (s, c) = degrees.to_radians().sin_cos();
    let mut points = vec![p(0.0, 0.0), p(20.0 * c, 20.0 * s)];
    for (corner, angle) in [(p(-20.0, 20.0), 135.0), (p(-20.0, -20.0), 225.0), (p(20.0, -20.0), 315.0)] {
        if angle > degrees {
            points.push(corner);
        }
    }
    points.push(p(20.0, 0.0));
    prism(&Plane::XY, Loop2::polygon(&points), Vec::new(), 5.0)
}

#[test]
fn an_obtuse_inside_corner_is_sharp_too() {
    // A hexagonal pocket's corner, 120°: a round cutter leaves a radius there as well.
    assert_eq!(run(&wedge(120.0), &[Vec3::Z]).corners.len(), 1);
    assert_eq!(run(&wedge(60.0), &[Vec3::Z]).corners.len(), 1);
    // Flat faces are no corner.
    assert!(run(&wedge(180.0), &[Vec3::Z]).corners.is_empty());
}

#[test]
fn a_square_inside_corner_along_a_setup_is_sharp() {
    let r = run(&wedge(90.0), &[Vec3::Z]);
    assert_eq!(r.corners.len(), 1, "{r:?}");
    let c = r.corners[0];
    assert_eq!(c.setup, 0);
    assert_ne!(c.faces[0], c.faces[1]);
    assert!((c.length - 5.0).abs() < 1e-9, "{c:?}");
    assert!((c.at.z - 2.5).abs() < 1e-9 && c.at.x.abs() < 1e-9 && c.at.y.abs() < 1e-9, "{c:?}");
}

#[test]
fn an_outside_corner_or_one_across_the_setup_is_not() {
    // A plain block: every edge convex.
    let block = prism(&Plane::XY, Loop2::polygon(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)]), Vec::new(), 5.0);
    assert!(run(&block, &[Vec3::Z]).corners.is_empty());
    assert!(run(&wedge(90.0), &[Vec3::X]).corners.is_empty());
}

/// A step 10 deep along y: the stock from x = 0 to 10 and z = 0 to 10, and an overhang from
/// x = 10 to 20 whose underside, facing down, is at z = 5.
fn overhang() -> Body {
    // The profile in the xz plane (sketch y = +z), extruded along x × z = -y.
    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    prism(&xz, Loop2::polygon(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 5.0), p(20.0, 5.0), p(20.0, 10.0), p(0.0, 10.0)]), Vec::new(), 10.0)
}

/// The face of `b` whose every vertex is at height `z` and at x of at least `x0`.
fn flat_at(b: &Brep, z: f64, x0: f64) -> usize {
    let v = View::new(b);
    let found: Vec<usize> = (0..v.faces.len())
        .filter(|&f| {
            v.uses(v.faces[f]).iter().flat_map(|(e, _)| v.ends(*e).unwrap()).all(|x| {
                let q = v.point(x).unwrap();
                (q.z - z).abs() < 1e-9 && q.x >= x0 - 1e-9
            })
        })
        .collect();
    assert_eq!(found.len(), 1, "{found:?}");
    found[0]
}

#[test]
fn an_overhang_is_an_undercut_but_the_stocks_underside_is_not() {
    let body = overhang();
    let (roof, floor) = (flat_at(body.scx().unwrap(), 5.0, 10.0), flat_at(body.scx().unwrap(), 0.0, 0.0));
    let r = run(&body, &[Vec3::Z]);
    let faces: Vec<usize> = r.undercuts.iter().map(|u| u.face).collect();
    // From above the underside of the overhang is not reached; the stock's own underside, at
    // its lowest level, is.
    assert!(faces.contains(&roof), "{r:?}");
    assert!(!faces.contains(&floor), "{r:?}");
    // From above and below, each face faces one of the setups.
    assert!(run(&body, &[Vec3::Z, -Vec3::Z]).undercuts.is_empty());
}

#[test]
fn a_call_the_module_cannot_read_is_refused() {
    let body = overhang();
    let q = Query::of(&body);
    assert!(analyse(&q, &[], 1.5, 3.0).is_err());
    assert!(analyse(&q, &[Vec3::ZERO], 1.5, 3.0).is_err());
    assert!(analyse(&q, &[Vec3::Z], -1.0, 3.0).is_err());
    assert!(analyse(&q, &[Vec3::Z], f64::NAN, 3.0).is_err());
    assert!(analyse(&q, &[Vec3::Z], 1.5, -1.0).is_err());
    assert!(analyse(&q, &[Vec3::Z], 1.5, f64::NAN).is_err());
    assert!(analyse(&q, &[Vec3::Z; 65], 1.5, 3.0).is_err());
    assert!(analyse(&q, &[Vec3::Z; 64], 1.5, 3.0).is_ok());
}
