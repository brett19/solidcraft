//! A bar with a slanted wall and a slanted roof, one run of each moved outward in one call, past the
//! end of a short edge between them: a commit meant for scx 0.11.0 gave a slightly wrong volume, most
//! often without a warning.
//!
//! The bar is `0 < y < wall(x)`, `0 < z < roof(x)` for x from -15 to 10. Every face keeps its plane, so
//! it is still that after the move, the moved runs shifted along their normals and each run ending
//! where it meets the next. The volume by hand is the integral of `wall(x) * roof(x)`.

use scx_num::units::Length;
use scx_offset::{Join, offset_faces};
use solidcraft_values::{Loop2, Plane, Region2, Vec2, Vec3};

use crate::build::extrude;
use crate::ops::boolean;
use crate::{Body, BoolOp};

type Outline = [[f64; 2]];

const FALLS: [[f64; 2]; 4] = [[-15.0, 8.0], [-2.0, 8.0], [3.0, 6.5], [10.0, 6.5]];
const LEANS: [[f64; 2]; 3] = [[-15.0, 8.0], [0.0, 8.0], [10.0, 9.5]];
const GABLE: [[f64; 2]; 5] = [[-15.0, 10.0], [-3.0, 10.0], [2.0, 11.0], [6.0, 9.0], [10.0, 9.0]];
const DROP: [[f64; 2]; 4] = [[-15.0, 10.0], [-1.0, 10.0], [1.0, 5.0], [10.0, 5.0]];
const RISE: [[f64; 2]; 4] = [[-15.0, 8.0], [-1.0, 8.0], [1.0, 11.0], [10.0, 11.0]];

fn under(plane: &Plane, top: &Outline, from: f64, to: f64) -> Body {
    let corners: Vec<Vec2> = [[10.0, 0.0], [-15.0, 0.0]].iter().chain(top).map(|p| Vec2::new(p[0], p[1])).rev().collect();
    extrude(plane, &[Region2 { outer: Loop2::polygon(&corners), holes: vec![] }], from, to).unwrap().pop().unwrap()
}

fn bar(wall: &Outline, roof: &Outline) -> Body {
    let side = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    boolean(&under(&Plane::XY, wall, 0.0, 30.0), &under(&side, roof, -30.0, 0.0), BoolOp::Intersect).unwrap().unwrap()
}

/// The height of `run` over `x` once its run `moved` has gone out by `by`, and where its runs meet then.
fn after(run: &Outline, moved: usize, by: f64) -> (impl Fn(f64) -> f64, Vec<f64>) {
    let lines: Vec<(f64, f64)> = run
        .windows(2)
        .enumerate()
        .map(|(i, w)| {
            let m = (w[1][1] - w[0][1]) / (w[1][0] - w[0][0]);
            (m, w[0][1] - m * w[0][0] + if i == moved { by * (1.0 + m * m).sqrt() } else { 0.0 })
        })
        .collect();
    let meet: Vec<f64> = lines.windows(2).map(|w| (w[1].1 - w[0].1) / (w[0].0 - w[1].0)).collect();
    assert!(meet.is_sorted(), "a run is used up: {meet:?}");
    let breaks = meet.clone();
    let height = move |x: f64| {
        let (m, k) = lines[meet.iter().filter(|b| **b < x).count()];
        m * x + k
    };
    (height, breaks)
}

fn by_hand(wall: (impl Fn(f64) -> f64, Vec<f64>), roof: (impl Fn(f64) -> f64, Vec<f64>)) -> f64 {
    let mut at: Vec<f64> = [-15.0, 10.0].into_iter().chain(wall.1).chain(roof.1).collect();
    at.sort_by(f64::total_cmp);
    // On each piece the product is a quadratic: exact from its values at the middle and the quarters.
    let product = |x: f64| wall.0(x) * roof.0(x);
    at.windows(2)
        .map(|w| {
            let (l, m) = (w[1] - w[0], f64::midpoint(w[0], w[1]));
            let (a, c, b) = (product(m - 0.25 * l), product(m), product(m + 0.25 * l));
            l * (c + (a + b - 2.0 * c) * 2.0 / 3.0)
        })
        .sum()
}

fn middle(run: &Outline, i: usize) -> [f64; 2] {
    [f64::midpoint(run[i][0], run[i + 1][0]), f64::midpoint(run[i][1], run[i + 1][1])]
}

/// The volume with wall run `w.0` moved out by `w.1` and roof run `r.0` by `r.1` in one call, and by hand.
fn moved(wall: &Outline, w: (usize, f64), roof: &Outline, r: (usize, f64)) -> (f64, f64) {
    let body = bar(wall, roof);
    let ([x, y], [u, z]) = (middle(wall, w.0), middle(roof, r.0));
    let asks: Vec<_> = [(Vec3::new(x, y, 3.0), w.1), (Vec3::new(u, 2.0, z), r.1)]
        .into_iter()
        .map(|(p, by)| {
            let at = body.face_within(p, 1e-6).unwrap().unwrap();
            (body.scx().unwrap().faces().nth(at).unwrap().id(), Length::from_mm(by))
        })
        .collect();
    let done = crate::scx::with_cx(|cx| offset_faces(body.scx().unwrap(), &asks, Join::Extend, cx)).unwrap();
    let got = crate::scx::with_cx(|cx| {
        let to = scx_mass::RelAccuracy::new(1e-10).unwrap();
        scx_mass::volume(&done.body, to, cx.scratch, &mut scx_num::budget::Budget::unlimited(), cx.stop).unwrap().value
    });
    (got, by_hand(after(wall, w.0, w.1), after(roof, r.0, r.1)))
}

#[track_caller]
fn right(wall: &Outline, w: (usize, f64), roof: &Outline, r: (usize, f64)) {
    let (got, want) = moved(wall, w, roof, r);
    assert!((got - want).abs() < 1e-5, "{w:?} and {r:?}: {got} for {want}");
}

/// scx's own two cases. No feature sends two distances in one call today.
#[test]
fn a_wall_and_a_roof_move_by_their_own_distances() {
    right(&FALLS, (1, 2.001_435_198_964_417_2), &GABLE, (2, 0.01));
    right(&LEANS, (1, 0.01), &DROP, (2, 4.99));
}

/// As Offset Face sends them.
#[test]
fn a_wall_and_a_roof_move_by_one_distance() {
    right(&LEANS, (0, 0.3), &DROP, (1, 0.3));
    right(&LEANS, (1, 0.3), &RISE, (1, 0.3));
    right(&LEANS, (1, 1.0), &RISE, (1, 1.0));
    right(&FALLS, (2, 1.0), &DROP, (2, 1.0));
}

/// Wrong on scx 0.10.0 too: 1847.676 mm³, without a warning.
#[test]
fn a_wall_and_a_roof_move_by_a_distance_that_reaches_the_next_wall() {
    right(&LEANS, (0, 1.0), &DROP, (1, 1.0));
}
