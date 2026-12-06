//! An edge on an intersection curve (#1252): meshing it, and sampling where two bodies meet,
//! neither panics nor gives non-finite points.

use solidcraft_values::Vec3;

/// A cylinder through a sphere off its axis: the two meet along traced intersection curves.
/// Their union meshes to finite points, and the curves where they meet sample to finite points.
#[test]
fn intersection_edges_mesh_and_sample_finite() {
    let s = crate::sphere(Vec3::new(0.0, 0.0, 0.0), 5.0).unwrap();
    let c = crate::cylinder(Vec3::new(1.5, 0.0, -10.0), Vec3::Z, 2.0, 20.0).unwrap();
    let joined = crate::boolean(&s, &c, crate::BoolOp::Union).unwrap().unwrap();
    let mesh = joined.mesh(&crate::MeshTolerance::chord(0.01)).unwrap();
    assert!(mesh.positions.iter().all(|p| p.is_finite()));
    let edges = crate::meeting_edges(&s, None, &c, None, 0.01).unwrap();
    assert!(!edges.is_empty());
    assert!(edges.iter().all(|e| e.points.len() >= 2 && e.points.iter().all(|p| p.is_finite())));
}
