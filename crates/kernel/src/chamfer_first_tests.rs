//! Which face has a two-sided chamfer's first distance where neither looks up most, against what SolidCraft
//! 0.77.0 on solidcore does with the same plain bodies (behaviour decision 288).

use solidcraft_values::Vec3;

use crate::{Body, BoolOp, ChamferSide, FirstSide, TieRule, boolean, box_solid, chamfer_sides, cylinder, first_sides_scope, tied_first_faces};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn with(op: BoolOp, tool: &Body) -> Body {
    boolean(&box_solid(Vec3::ZERO, v(60.0, 40.0, 30.0)).unwrap(), tool, op).unwrap().unwrap()
}

/// How far the chamfer 1 and 3 of the upright edge at (`x`, `y`) runs along the face whose normal is along
/// y: 1 where that face has the first distance.
fn along_the_y_face(body: &Body, x: f64, y: f64, z: f64) -> f64 {
    let out = chamfer_sides(body, &[v(x, y, z)], 1.0, ChamferSide::Distance(3.0), false).unwrap();
    let on = |d: f64| {
        let at = |e: usize, p: Vec3| crate::edge_distance(&out, e, p).ok().flatten().is_some_and(|away| away < 1e-6);
        [-d, d].iter().any(|d| (0..out.edge_count()).any(|e| at(e, v(x + d, y, z))))
    };
    match (on(1.0), on(3.0)) {
        (true, false) => 1.0,
        (false, true) => 3.0,
        told => panic!("({x}, {y}): {told:?}"),
    }
}

/// Where a cut, a join or a common part meets a block's side, the first distance goes along the block's
/// own face at both edges of a slot or a boss, and along the tool's where the two have a common part. The
/// corners a tool or the block has itself take the face to the right, seen from outside.
#[test]
fn the_edges_of_a_boolean_have_the_first_face_solidcore_gives_them() {
    let slot = |a: [f64; 3], b: [f64; 3]| with(BoolOp::Cut, &box_solid(a.into(), b.into()).unwrap());
    let front = slot([20.0, -5.0, 12.0], [40.0, 24.0, 42.0]);
    let back = slot([20.0, 16.0, 12.0], [40.0, 45.0, 42.0]);
    let left = slot([-5.0, 10.0, 12.0], [24.0, 30.0, 42.0]);
    let right = slot([36.0, 10.0, 12.0], [65.0, 30.0, 42.0]);
    let boss = with(BoolOp::Union, &box_solid(v(20.0, -8.0, 0.0), v(40.0, 12.0, 30.0)).unwrap());
    let common = with(BoolOp::Intersect, &box_solid(v(20.0, -5.0, -5.0), v(80.0, 25.0, 45.0)).unwrap());
    let cases: [(&str, &Body, [(f64, f64, f64); 4]); 6] = [
        // each edge, and 1 where the face across y has the first distance
        ("front", &front, [(20.0, 0.0, 1.0), (40.0, 0.0, 1.0), (20.0, 24.0, 1.0), (40.0, 24.0, 3.0)]),
        ("back", &back, [(20.0, 40.0, 1.0), (40.0, 40.0, 1.0), (20.0, 16.0, 3.0), (40.0, 16.0, 1.0)]),
        ("left", &left, [(0.0, 10.0, 3.0), (0.0, 30.0, 3.0), (24.0, 10.0, 1.0), (24.0, 30.0, 3.0)]),
        ("right", &right, [(60.0, 10.0, 3.0), (60.0, 30.0, 3.0), (36.0, 10.0, 3.0), (36.0, 30.0, 1.0)]),
        ("boss", &boss, [(20.0, 0.0, 1.0), (40.0, 0.0, 1.0), (20.0, -8.0, 1.0), (40.0, -8.0, 3.0)]),
        ("common", &common, [(20.0, 0.0, 3.0), (60.0, 0.0, 3.0), (20.0, 25.0, 3.0), (60.0, 25.0, 1.0)]),
    ];
    for (what, body, edges) in cases {
        for (x, y, want) in edges {
            assert_eq!(along_the_y_face(body, x, y, 20.0), want, "{what} at ({x}, {y})");
        }
    }
}

/// A flat on a shaft: the edges run along the shaft's axis at both ends of the flat, so the first distance
/// is on the shaft at one and on the flat at the other, and the other way round for a shaft whose axis
/// points down.
#[test]
fn a_flat_on_a_shaft_goes_by_the_shafts_axis() {
    let below = box_solid(v(-20.0, -20.0, -5.0), v(20.0, -6.0, 45.0)).unwrap();
    for (axis, from, at_right) in [(30.0, 0.0, 3.0), (-30.0, 30.0, 1.0)] {
        let shaft = cylinder(v(0.0, 0.0, from), v(0.0, 0.0, axis), 10.0, 30.0).unwrap();
        let body = boolean(&shaft, &below, BoolOp::Cut).unwrap().unwrap();
        assert_eq!(along_the_y_face(&body, 8.0, -6.0, 15.0), at_right, "axis {axis}");
        assert_eq!(along_the_y_face(&body, -8.0, -6.0, 15.0), 4.0 - at_right, "axis {axis}");
    }
}

/// The sides a scope holds stand, also on a body whose edge would have the other face first, and where
/// several edges are asked; without it the rule is back.
#[test]
fn held_sides_stand_until_the_scope_ends() {
    let slot = box_solid(v(20.0, -5.0, 12.0), v(40.0, 24.0, 42.0)).unwrap();
    let body = with(BoolOp::Cut, &slot);
    let edges = [v(20.0, 0.0, 20.0), v(40.0, 0.0, 20.0)];
    let removed = |out: &Body| crate::measure(&body).unwrap().volume - crate::measure(out).unwrap().volume;
    let build = |edges: &[Vec3]| chamfer_sides(&body, edges, 3.0, ChamferSide::Distance(5.0), false).unwrap();
    {
        let _held =
            first_sides_scope(vec![FirstSide { at: edges[0], normal: v(1.0, 0.0, 0.0) }, FirstSide { at: edges[1], normal: v(-1.0, 0.0, 0.0) }]);
        assert_eq!([20.0, 40.0].map(|x| along_the_y_face(&body, x, 0.0, 20.0)), [3.0, 3.0]);
        // As rounds 46 to 56 had them: the wall first at the left edge, and so at both.
        assert_eq!(tied_first_faces(&body, &edges, TieRule::AsItRuns), {
            let _free = first_sides_scope(Vec::new());
            tied_first_faces(&body, &edges, TieRule::Upward)
        });
        assert!((removed(&build(&edges)) - 2.0 * 0.5 * 3.0 * 5.0 * 18.0).abs() < 1e-6);
    }
    assert_eq!([20.0, 40.0].map(|x| along_the_y_face(&body, x, 0.0, 20.0)), [1.0, 1.0]);
}

/// An edge up tells apart is not a tie: nothing is said of it.
#[test]
fn only_edges_whose_faces_lean_alike_are_told() {
    let body = box_solid(Vec3::ZERO, v(60.0, 40.0, 30.0)).unwrap();
    let tied = tied_first_faces(&body, &[v(30.0, 0.0, 30.0), v(0.0, 0.0, 15.0)], TieRule::AsItRuns);
    assert_eq!(tied.len(), 1, "{tied:?}");
    assert!(body.edge_face_lists()[tied[0].edge].iter().all(|f| tied[0].faces.contains(&(*f as usize))));
}

/// Beside a wall extruded from a spline the edges run the way it was extruded, whichever way round the
/// spline was drawn: seen with the wall behind the flat, the wall has the first distance at the right
/// edge and the flat at the left one. SolidCraft 0.77.0 gives these for five splines drawn both ways.
#[test]
fn a_flat_beside_an_extruded_spline_goes_by_the_extrusion() {
    use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};
    // The flat is on y = 0 and the wall on the side of `out`.
    for (out, at_right) in [(1.0, 3.0), (-1.0, 1.0)] {
        let p = |x: f64, y: f64| Vec2::new(x, y * out);
        let mut segs = vec![
            Seg2::Line { a: p(-8.0, 0.0), b: p(8.0, 0.0) },
            Seg2::Cubic { p0: p(8.0, 0.0), p1: p(8.0, 12.0), p2: p(-8.0, 12.0), p3: p(-8.0, 0.0) },
        ];
        if out < 0.0 {
            segs = vec![
                Seg2::Line { a: p(8.0, 0.0), b: p(-8.0, 0.0) },
                Seg2::Cubic { p0: p(-8.0, 0.0), p1: p(-8.0, 12.0), p2: p(8.0, 12.0), p3: p(8.0, 0.0) },
            ];
        }
        let region = Region2 { outer: Loop2 { segs }, holes: vec![] };
        let body = crate::extrude(&Plane::XY, &[region], 0.0, 30.0).unwrap().remove(0);
        assert_eq!(along_the_y_face(&body, 8.0, 0.0, 15.0), at_right, "wall towards {out}");
        assert_eq!(along_the_y_face(&body, -8.0, 0.0, 15.0), 4.0 - at_right, "wall towards {out}");
    }
}
