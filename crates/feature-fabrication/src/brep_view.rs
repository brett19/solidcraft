//! A body's faces, edges and vertices by SolidCraft's indices (their positions in id order, as
//! the kernel's `Body` and `Query` index them), and the side each face's material lies on.

use std::collections::HashMap;

use scx_brep::{Brep, Edge, EdgeId, EdgeShape, Face, FaceId, FaceSide, Vertex, VertexId};
use scx_curve::Curve;
use scx_num::frame::Sense;
use scx_surface::Surface;
use solidcraft_values::Vec3;

/// A body read by index.
pub(crate) struct View<'a> {
    pub faces: Vec<Face<'a>>,
    pub edges: Vec<Edge<'a>>,
    pub vertices: Vec<Vertex<'a>>,
    face_ix: HashMap<FaceId, usize>,
    edge_ix: HashMap<EdgeId, usize>,
    vertex_ix: HashMap<VertexId, usize>,
}

impl<'a> View<'a> {
    pub fn new(b: &'a Brep) -> View<'a> {
        let faces: Vec<Face<'a>> = b.faces().collect();
        let edges: Vec<Edge<'a>> = b.edges().collect();
        let vertices: Vec<Vertex<'a>> = b.vertices().collect();
        let face_ix = faces.iter().enumerate().map(|(i, f)| (f.id(), i)).collect();
        let edge_ix = edges.iter().enumerate().map(|(i, e)| (e.id(), i)).collect();
        let vertex_ix = vertices.iter().enumerate().map(|(i, v)| (v.id(), i)).collect();
        View { faces, edges, vertices, face_ix, edge_ix, vertex_ix }
    }

    pub fn face(&self, i: usize) -> Option<Face<'a>> {
        self.faces.get(i).copied()
    }

    pub fn edge(&self, i: usize) -> Option<Edge<'a>> {
        self.edges.get(i).copied()
    }

    pub fn face_index(&self, id: FaceId) -> Option<usize> {
        self.face_ix.get(&id).copied()
    }

    pub fn edge_index(&self, id: EdgeId) -> Option<usize> {
        self.edge_ix.get(&id).copied()
    }

    pub fn vertex_index(&self, id: VertexId) -> Option<usize> {
        self.vertex_ix.get(&id).copied()
    }

    /// Edge `i`'s two end vertices, by index.
    pub fn ends(&self, i: usize) -> Option<[usize; 2]> {
        let [a, b] = self.edge(i)?.ends();
        Some([self.vertex_index(a)?, self.vertex_index(b)?])
    }

    /// Vertex `i`'s point.
    pub fn point(&self, i: usize) -> Option<Vec3> {
        let p = self.vertices.get(i)?.point();
        Some(Vec3::new(p.x, p.y, p.z))
    }

    /// Each use of an edge by face `f`'s loops: the edge's index, and whether the loop runs with
    /// the edge's direction.
    pub fn uses(&self, f: Face<'a>) -> Vec<(usize, bool)> {
        f.uses().filter_map(|u| Some((self.edge_index(u.record().edge)?, u.sense() == Sense::Forward))).collect()
    }

    /// The faces edge `i` bounds, once per use.
    pub fn edge_faces(&self, i: usize) -> Vec<usize> {
        self.edge(i).map_or_else(Vec::new, |e| e.fins().filter_map(|fin| self.face_index(fin.face)).collect())
    }
}

/// Whether edge `e`'s curve is a straight line.
pub(crate) fn is_line(e: Edge<'_>) -> bool {
    matches!(e.shape(), EdgeShape::Curve { curve: Curve::Line(_), .. })
}

/// Whether the face's outward normal is its surface's natural normal (the material on its back
/// side alone); `false` for the material on its front alone; `None` with material on both sides
/// or neither (an inner face or a sheet).
pub(crate) fn shell_forward(f: Face<'_>) -> Option<bool> {
    let solid = |side: FaceSide| f.shell(side).region().is_solid();
    match (solid(FaceSide::Front), solid(FaceSide::Back)) {
        (false, true) => Some(true),
        (true, false) => Some(false),
        _ => None,
    }
}

/// [`shell_forward`] read against the face's label: a cylinder's or cone's natural normal taken
/// as pointing away from its axis whatever its sense (a reversed one's points towards it), a
/// plane's along its frame's z.
pub(crate) fn label_forward(f: Face<'_>) -> Option<bool> {
    let forward = shell_forward(f)?;
    let reversed = match f.surface() {
        Surface::Cylinder(c) => c.sense() == Sense::Reversed,
        Surface::Cone(c) => c.sense() == Sense::Reversed,
        _ => false,
    };
    Some(forward != reversed)
}
