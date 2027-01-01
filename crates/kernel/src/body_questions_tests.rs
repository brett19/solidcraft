use solidcraft_values::{Loop2, Plane, Region2, Vec2};

use super::*;
use crate::{box_solid, cylinder, sphere, transform_matrix};

fn shift(x: f64, y: f64, z: f64) -> [[f64; 4]; 4] {
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [x, y, z, 1.0]]
}

fn mesh() -> Body {
    crate::mesh_body(&[Vec3::ZERO, Vec3::X, Vec3::Y], &[[0, 1, 2]]).unwrap()
}

/// How far a corner may lie from its match, in mm.
const TOL: f64 = 1e-3;

fn block(x: f64) -> Body {
    box_solid(Vec3::new(x, 0., 0.), Vec3::new(x + 4., 3., 2.)).unwrap()
}

#[test]
fn a_face_has_the_corners_of_itself_and_of_the_same_face_moved_less_than_the_tolerance() {
    let (at, near) = (block(0.), block(0.5 * TOL));
    for face in 0..at.face_count() {
        assert_eq!(at.face_corners_match(face, &at, face, TOL), Some(4), "face {face} against itself");
        let found = (0..near.face_count()).filter(|other| at.face_corners_match(face, &near, *other, TOL) == Some(4)).count();
        assert_eq!(found, 1, "face {face} against the block half the tolerance away");
    }
}

#[test]
fn no_face_of_a_block_moved_by_twice_the_tolerance_has_the_corners() {
    let (at, off) = (block(0.), block(2. * TOL));
    for face in 0..at.face_count() {
        for other in 0..off.face_count() {
            assert_eq!(at.face_corners_match(face, &off, other, TOL), None, "faces {face} and {other}");
            assert_eq!(off.face_corners_match(other, &at, face, TOL), None, "faces {other} and {face}");
        }
    }
}

#[test]
fn a_face_past_the_bodys_faces_has_no_corners() {
    let at = block(0.);
    let past = at.face_count();
    assert_eq!(at.face_corners_match(past, &at, 0, TOL), None);
    assert_eq!(at.face_corners_match(0, &at, past, TOL), None);
    assert_eq!(at.face_corners_match(past, &at, past, TOL), None);
}

/// A ball of radius 5 is measured from any side, and a point 2 inside it lies in its material; its
/// centre is 5 from it all round. A point on the ball is on neither side.
#[test]
fn a_ball_is_as_far_as_its_radius_says() {
    let ball = sphere(Vec3::new(1.0, 2.0, 3.0), 5.0).unwrap();
    let way = Vec3::new(2.0, -3.0, 6.0) * (1.0 / 7.0);
    let points = [9.0, 3.0, 5.0].map(|r| Vec3::new(1.0, 2.0, 3.0) + way * r);
    let found: Vec<(f64, Option<bool>)> = ball.surface_distances(&points, 1e-6).unwrap().into_iter().map(Option::unwrap).collect();
    for ((d, side), (want, inside)) in found.iter().zip([(4.0, Some(false)), (2.0, Some(true)), (0.0, None)]) {
        assert!((d - want).abs() <= 2e-6 && *side == inside, "{d} {side:?}, not {want} {inside:?}");
    }
    let centre = ball.surface_distances(&[Vec3::new(1.0, 2.0, 3.0)], 1e-6).unwrap();
    assert!(centre[0].is_none_or(|(d, _)| (d - 5.0).abs() <= 2e-6), "{centre:?}");
}

/// A sheet has no material: the distance is told, a side is not.
#[test]
fn a_sheet_tells_no_side() {
    let square = Region2 { outer: Loop2::polygon(&[Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(10.0, 10.0), Vec2::new(0.0, 10.0)]), holes: vec![] };
    let sheet = crate::patch_region(&Plane::XY, &square).unwrap();
    let found = sheet.surface_distances(&[Vec3::new(5.0, 5.0, 2.0)], 1e-6).unwrap();
    assert!(found[0].is_some_and(|(d, side)| (d - 2.0).abs() < 1e-9 && side.is_none()), "{found:?}");
}

/// Blocks clear of each other's boxes are apart at once; a reach past the 3 between them is not.
#[test]
fn bodies_are_apart_where_their_boxes_or_a_short_proof_say_so() {
    let block = box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
    let moved = transform_matrix(&block, shift(13.0, 0.0, 0.0)).unwrap();
    assert!(block.apart_by(&moved, 2.0).unwrap());
    assert!(!block.apart_by(&moved, 3.5).unwrap());
    for reach in [0.0, -1.0, f64::NAN] {
        assert!(matches!(block.apart_by(&moved, reach), Err(KernelError::Invalid(_))), "{reach}");
    }
    assert!(block.apart_by(&mesh(), 1.0).is_err() && mesh().apart_by(&block, 1.0).is_err());
}

/// The point of a face nearest a point, with the face's outward normal: above a block's top, and off
/// its rim. A mesh, a face past the faces and a point that is not finite are refused.
#[test]
fn the_closest_points_come_with_their_normals() {
    let block = box_solid(Vec3::ZERO, Vec3::new(40.0, 30.0, 10.0)).unwrap();
    let top = block.faces_within(Vec3::new(5.0, 5.0, 10.0), 1e-6).unwrap()[0].0;
    let found = block.closest_on_faces_with_normals(&[(top, Vec3::new(5.0, 6.0, 17.0)), (top, Vec3::new(50.0, 6.0, 10.0))]).unwrap();
    let (at, normal) = found[0].unwrap();
    assert!(at.dist(Vec3::new(5.0, 6.0, 10.0)) < 1e-9 && normal.unwrap().dist(Vec3::Z) < 1e-9, "{found:?}");
    assert!(found[1].unwrap().0.dist(Vec3::new(40.0, 6.0, 10.0)) < 1e-9, "{found:?}");
    assert!(block.closest_on_faces_with_normals(&[(99, Vec3::ZERO)]).is_err());
    assert!(block.closest_on_faces_with_normals(&[(top, Vec3::new(f64::NAN, 0.0, 0.0))]).is_err());
    assert!(mesh().closest_on_faces_with_normals(&[(0, Vec3::ZERO)]).is_err());
}

/// A cylinder's wall reaches its own side, and nothing 3 past it.
#[test]
fn cylinder_walls_may_reach_their_side() {
    let round = cylinder(Vec3::ZERO, Vec3::Z, 5.0, 10.0).unwrap();
    assert!(round.cylinder_walls_may_reach(Vec3::new(5.0, 0.0, 5.0), 0.1));
    assert!(!round.cylinder_walls_may_reach(Vec3::new(8.0, 0.0, 5.0), 0.1));
}

/// Each use's curve runs over its own interval to the edge's ends: on a cylinder, whose wall uses its
/// seam twice, the two uses start at one point at two places in the wall's parameters. Outside the interval and past the uses
/// there is nothing.
#[test]
fn a_uses_curve_lies_on_its_own_side_of_the_seam() {
    let round = cylinder(Vec3::ZERO, Vec3::Z, 5.0, 10.0).unwrap();
    let wall = (0..round.face_count()).find(|f| round.with_face_exact(*f, |s, _| matches!(s, Surface::Cylinder(_))).unwrap()).unwrap();
    let loops = round.topology().face_edge_loops(wall).unwrap();
    let mut seam = Vec::new();
    for (l, uses) in loops.iter().enumerate() {
        for (u, (edge, _)) in uses.iter().enumerate() {
            let info = round.use_curve_info(wall, l, u).unwrap();
            let own = round.with_edge_exact(*edge as usize, |_, form, over| (form.is_none(), over)).unwrap();
            assert_eq!((true, info.edge_interval), own);
            let [a, b] = info.interval.unwrap();
            let start = round.use_curve_uv(wall, l, u, a).unwrap();
            assert!(round.use_curve_uv(wall, l, u, b + 1.0).is_none() && round.use_curve_uv(wall, l, u, f64::NAN).is_none());
            if uses.iter().filter(|(e, _)| e == edge).count() == 2 {
                seam.push(start);
            }
        }
        assert!(round.use_curve_info(wall, l, uses.len()).is_none());
    }
    assert!(round.use_curve_info(wall, loops.len(), 0).is_none() && round.use_curve_info(99, 0, 0).is_none());
    let [a, b] = seam[..] else { panic!("the wall's seam, used twice: {seam:?}") };
    let on = |[u, v]: [f64; 2]| round.with_face_exact(wall, |s, _| v3(s.point(scx_num::vector2d::Point2::new(u, v)))).unwrap();
    assert!((a[0] - b[0]).abs() > 1.0 && on(a).dist(on(b)) < 1e-9, "{a:?} {b:?}");
}

/// A query is asked of a body with exact faces alone.
#[test]
fn a_query_needs_exact_faces() {
    let block = box_solid(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)).unwrap();
    assert_eq!(block.brep_query("a count", || Ok(block.face_count())).unwrap(), 6);
    let refused = mesh().brep_query("a count", || Ok(0)).unwrap_err().to_string();
    assert!(refused.contains("a count needs a solid body"), "{refused}");
}
