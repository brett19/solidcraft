//! A body's topology in indices: faces, edges and vertices numbered by their position in scx's
//! live id order ([`crate::scx::Ids`]), the numbers every name, pick and history is built on.

use solidcraft_kernel_api::HeldHistory;
use solidcraft_kernel_api::history::{EdgeOrigin, EdgeProv, FaceProv, History};

use crate::{KernelError, Result};

/// A body's topology in scx's id order: each face's loops, each edge's vertices and the
/// places it is used. No geometry.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Topology {
    /// Per face, its loops in stored order.
    pub faces: Vec<Vec<TopoLoop>>,
    /// Per edge, its vertices and its uses.
    pub edges: Vec<TopoEdge>,
    /// How many vertices the body has.
    pub vertices: usize,
    /// How many bounded material regions (lumps) the body has: regions past the infinite one
    /// that are not voids.
    pub material_regions: usize,
    /// How many shells the body has, of every kind, in every region: each once, whichever regions it
    /// bounds.
    pub shells: usize,
    /// How many of them are shells of faces (not a wire or a lone vertex).
    pub face_shells: usize,
    /// Per bounded region that is empty space, the faces of the shell round it.
    pub voids: Vec<Vec<u32>>,
    /// What each shell holds, each shell once, in scx's id order ([`BodyTopology::shells`]).
    pub shell_members: Vec<TopoShell>,
    /// Each region, the infinite one first ([`BodyTopology::regions`]).
    pub regions: Vec<TopoRegion>,
}

/// A region of a body ([`Topology::regions`]).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TopoRegion {
    /// Its shells, positions in [`Topology::shell_members`]: of a region past the infinite one the
    /// shell round it first, then those of what lies inside it.
    pub shells: Vec<u32>,
    /// Whether it is a void (no material).
    pub void: bool,
}

/// What one shell holds ([`BodyTopology::shells`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TopoShell {
    /// Faces, each with whether its surface's natural normal points out of the material the shell
    /// bounds (of a sheet, out of its inner side), and the loose edges it holds.
    Faces { faces: Vec<(u32, bool)>, wires: Vec<u32> },
    /// Edges alone.
    Wire { edges: Vec<u32> },
    /// One vertex alone.
    Vertex { vertex: u32 },
}

/// A face's loop in scx's id order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TopoLoop {
    /// Edges in order round the loop, each with whether the loop runs along it.
    Edges(Vec<(u32, bool)>),
    /// One vertex.
    Vertex(u32),
}

/// An edge in scx's id order.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TopoEdge {
    /// Its start and end vertices.
    pub vertices: [u32; 2],
    /// Where loops use it: face, loop and position in the loop, in the order the canonical walk
    /// meets them.
    pub uses: Vec<TopoUse>,
}

/// One place a loop uses an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TopoUse {
    pub face: u32,
    pub r#loop: u32,
    pub position: u32,
}

/// Where a face of a body lies among its solids ([`face_places`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FacePlace {
    /// The solid it bounds, by its place among the body's solids; `None` for a face of no solid.
    pub solid: Option<usize>,
    /// Whether a closed hollow of the body lies on one side of it.
    pub sealed: bool,
}

/// Of each face of `b`, in face order, the solid it bounds and whether it lies in a closed hollow.
///
/// # Errors
/// A mesh body.
pub fn face_places(b: &crate::Body) -> crate::Result<Vec<FacePlace>> {
    let brep = b.scx()?;
    let mut places = vec![FacePlace::default(); b.face_count()];
    let mut solids = 0;
    for region in brep.regions().filter(|r| !r.is_outside()) {
        for (face, _) in region.shells().flat_map(scx_brep::Shell::faces) {
            let Some(place) = b.face_index(face.id()).and_then(|f| places.get_mut(f)) else { continue };
            if region.is_solid() {
                place.solid = Some(solids);
            } else {
                place.sealed = true;
            }
        }
        solids += usize::from(region.is_solid());
    }
    Ok(places)
}

fn bad(what: &str) -> KernelError {
    KernelError::Invalid(format!("a held body's topology: {what}"))
}

/// The topology of scx body `b`, numbered by `ids`: each face's loops, each edge's vertices and
/// its uses (face by face, loop by loop, in loop order), and the counts of vertices, lumps and
/// shells.
pub fn of_scx(b: &scx_brep::Brep, ids: &crate::scx::Ids) -> Topology {
    let at = |i: Option<usize>| u32::try_from(i.unwrap_or(usize::MAX)).unwrap_or(u32::MAX);
    let mut edges: Vec<TopoEdge> = crate::scx::edges_of(b)
        .map(|e| TopoEdge { vertices: [at(ids.vertex_index(e.start().id())), at(ids.vertex_index(e.end().id()))], uses: Vec::new() })
        .collect();
    let mut faces = Vec::with_capacity(b.faces().len());
    for (fi, face) in b.faces().enumerate() {
        let mut loops = Vec::new();
        for (li, lp) in face.loops().enumerate() {
            let mut run = Vec::with_capacity(lp.len());
            // The vertex of a use with no edge index: the pole a collapsed edge closes the loop at.
            let mut pole = None;
            for u in lp.uses() {
                let rec = u.record();
                let Some(e) = ids.edge_index(rec.edge) else {
                    pole = pole.or(Some(at(ids.vertex_index(u.edge().start().id()))));
                    continue;
                };
                let position = run.len();
                run.push((at(Some(e)), matches!(rec.sense, scx_num::frame::Sense::Forward)));
                if let Some(edge) = edges.get_mut(e) {
                    edge.uses.push(TopoUse { face: at(Some(fi)), r#loop: at(Some(li)), position: at(Some(position)) });
                }
            }
            loops.push(match pole {
                Some(v) if run.is_empty() => TopoLoop::Vertex(v),
                _ => TopoLoop::Edges(run),
            });
        }
        faces.push(loops);
    }
    let shells: Vec<_> = b.shells().collect();
    let (shell_members, regions, voids) = regions_of(b, ids, &shells);
    Topology {
        faces,
        edges,
        vertices: b.vertices().len(),
        material_regions: b.lumps().count(),
        shells: shell_members.len(),
        face_shells: shell_members.iter().filter(|s| matches!(s, TopoShell::Faces { .. })).count(),
        voids,
        shell_members,
        regions,
    }
}

/// Whether `s` is the one of a boundary's two scx shells that is listed. scx gives each side of a face
/// a shell of its own. A void shell whose every face has material behind it is the far side of a
/// solid's shell (the outside region's, or a cavity's): only the material side is listed. An open
/// sheet has one shell on both sides. A closed sheet (no material on either side) has a void shell on
/// each side of its one set of faces and is listed once, by its inner side, as main's record holds it
/// (#31037): the side not in the outside region or, inside another closed sheet, the later of the
/// two. A shell of no faces is always listed.
fn listed(s: &scx_brep::Shell<'_>) -> bool {
    s.faces().next().is_none()
        || s.region().is_solid()
        || s.faces().any(|(f, side)| {
            let far = f.shell(side.other());
            let inner = || !s.region().is_outside() && (far.region().is_outside() || far.id() < s.id());
            !far.region().is_solid() && (far.id() == s.id() || inner())
        })
}

/// What each of `shells` holds, a boundary's two sides once ([`listed`]), each region of `b`, the
/// infinite one first, and the faces round each bounded void region: those of its outer shell, not of
/// a piece inside the void. A region's outer shell comes first: the regions are walked from the
/// outside in, across faces, and every way in from outside crosses a region's outer shell, so the
/// shell a region is first reached by is it.
fn regions_of(b: &scx_brep::Brep, ids: &crate::scx::Ids, shells: &[scx_brep::Shell<'_>]) -> (Vec<TopoShell>, Vec<TopoRegion>, Vec<Vec<u32>>) {
    use std::collections::BTreeMap;
    let index = |i: Option<usize>| i.and_then(|i| u32::try_from(i).ok());
    let mut place: BTreeMap<scx_brep::ShellId, u32> = BTreeMap::new();
    let mut members = Vec::new();
    for s in shells.iter().filter(|s| listed(s)) {
        place.extend(index(Some(members.len())).map(|i| (s.id(), i)));
        // An open sheet's shell holds both sides of each face: listed once, as it is seen.
        let twice = |f: &scx_brep::Face<'_>, side: scx_brep::FaceSide| {
            side == scx_brep::FaceSide::Front && !s.region().is_solid() && f.shell(side.other()).id() == s.id()
        };
        let faces: Vec<(u32, bool)> = s
            .faces()
            .filter(|(f, side)| !twice(f, *side))
            .filter_map(|(f, side)| Some((index(ids.face_index(f.id()))?, side == scx_brep::FaceSide::Back)))
            .collect();
        let edges: Vec<u32> = s.record().wires.iter().filter_map(|e| index(ids.edge_index(*e))).collect();
        members.push(match s.record().lone_vertices.first() {
            Some(v) if faces.is_empty() && edges.is_empty() => TopoShell::Vertex { vertex: index(ids.vertex_index(*v)).unwrap_or(u32::MAX) },
            _ if faces.is_empty() => TopoShell::Wire { edges },
            _ => TopoShell::Faces { faces, wires: edges },
        });
    }
    let mut entered: BTreeMap<scx_brep::RegionId, Option<scx_brep::ShellId>> = BTreeMap::new();
    let mut next: Vec<_> = b.regions().filter(|r| r.is_outside()).collect();
    entered.extend(next.iter().map(|r| (r.id(), None)));
    while let Some(region) = next.pop() {
        for (face, side) in region.shells().flat_map(scx_brep::Shell::faces) {
            let far = face.shell(side.other());
            if let std::collections::btree_map::Entry::Vacant(slot) = entered.entry(far.region().id()) {
                slot.insert(Some(far.id()));
                next.push(far.region());
            }
        }
    }
    let outer = |r: scx_brep::Region<'_>| entered.get(&r.id()).copied().flatten();
    let region = |r: scx_brep::Region<'_>| {
        let mut own: Vec<scx_brep::Shell<'_>> = r.shells().collect();
        // (a stable sort: the others keep their order)
        own.sort_by_key(|s| Some(s.id()) != outer(r));
        let mut listed: Vec<u32> = Vec::with_capacity(own.len());
        for s in own {
            // One that isn't listed is the far side of those across its faces.
            let found: Vec<u32> = match place.get(&s.id()) {
                Some(i) => vec![*i],
                None => s.faces().filter_map(|(f, side)| place.get(&f.shell(side.other()).id()).copied()).collect(),
            };
            for i in found {
                if !listed.contains(&i) {
                    listed.push(i);
                }
            }
        }
        // The space round the body holds no material, yet is no void of it.
        TopoRegion { shells: listed, void: !r.is_outside() && !r.is_solid() }
    };
    let (outside, inside): (Vec<_>, Vec<_>) = b.regions().partition(|r| r.is_outside());
    let voids = inside
        .iter()
        .filter(|r| !r.is_solid())
        .filter_map(|r| {
            let round = r.shells().find(|s| Some(s.id()) == outer(*r))?;
            Some(round.faces().filter_map(|(f, _)| index(ids.face_index(f.id()))).collect())
        })
        .collect();
    (members, outside.into_iter().chain(inside).map(region).collect(), voids)
}

/// A body's topology in indices ([`Topology`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyTopology<'a> {
    Held(&'a Topology),
}

/// One edge's uses ([`BodyTopology::edge_uses`]), face by face.
#[derive(Clone, Debug)]
pub enum Uses<'a> {
    Held(std::slice::Iter<'a, TopoUse>),
}

impl Iterator for Uses<'_> {
    type Item = TopoUse;

    fn next(&mut self) -> Option<TopoUse> {
        match self {
            Uses::Held(it) => it.next().copied(),
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        match self {
            Uses::Held(it) => it.size_hint(),
        }
    }
}

impl ExactSizeIterator for Uses<'_> {}

impl<'a> BodyTopology<'a> {
    /// How many faces.
    pub fn face_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.faces.len(),
        }
    }

    /// How many edges.
    pub fn edge_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.edges.len(),
        }
    }

    /// How many vertices.
    pub fn vertex_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.vertices,
        }
    }

    /// All regions in the topology, including the infinite region and any bounded voids.
    pub fn region_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.regions.len(),
        }
    }

    /// How many bounded material regions (lumps): regions past the infinite one that are not
    /// voids.
    pub fn material_region_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.material_regions,
        }
    }

    /// How many shells, of every kind.
    pub fn shell_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.shells,
        }
    }

    /// How many shells of faces (not a wire or a lone vertex).
    pub fn face_shell_count(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.face_shells,
        }
    }

    /// The faces round each closed void of the body: those of the outer shell of each bounded
    /// region that is empty space.
    pub fn void_faces(self) -> Vec<Vec<u32>> {
        match self {
            BodyTopology::Held(t) => t.voids.clone(),
        }
    }

    /// What each shell holds, each shell once: its faces and its loose edges, or its edges, or its
    /// vertex. A solid's is one shell, of the solid and of the space round it: scx has one for each side.
    pub fn shells(self) -> Vec<TopoShell> {
        match self {
            BodyTopology::Held(t) => t.shell_members.clone(),
        }
    }

    /// Each region, the infinite one first: its shells (positions as in [`BodyTopology::shells`]), the
    /// shell round it first, and whether it is a void.
    pub fn regions(self) -> Vec<TopoRegion> {
        match self {
            BodyTopology::Held(t) => t.regions.clone(),
        }
    }

    /// Faces of each bounded material region: every shell of the region in its order, including those
    /// around its voids. A region with no faces still has a place in the result.
    pub fn material_region_faces(self) -> Vec<Vec<u32>> {
        let BodyTopology::Held(t) = self;
        let faces_of = |region: &TopoRegion| {
            let mut out = Vec::new();
            for shell in &region.shells {
                if let Some(TopoShell::Faces { faces, .. }) = t.shell_members.get(*shell as usize) {
                    out.extend(faces.iter().map(|&(face, _)| face));
                }
            }
            out
        };
        t.regions.iter().skip(1).filter(|region| !region.void).map(faces_of).collect()
    }

    /// How many places round the faces' loops there are, over every face: each edge of an edge
    /// loop, and one for a loop of one vertex.
    pub fn loop_places(self) -> usize {
        match self {
            BodyTopology::Held(t) => t.faces.iter().flatten().map(|l| if let TopoLoop::Edges(edges) = l { edges.len() } else { 1 }).sum(),
        }
    }

    /// Edge `e`'s uses: face, loop and position of each, the primary use first. `None` past the
    /// edges.
    pub fn edge_uses(self, e: usize) -> Option<Uses<'a>> {
        match self {
            BodyTopology::Held(t) => t.edges.get(e).map(|e| Uses::Held(e.uses.iter())),
        }
    }

    /// Edge `e`'s start and end vertices.
    pub fn edge_vertices(self, e: usize) -> Option<[u32; 2]> {
        match self {
            BodyTopology::Held(t) => t.edges.get(e).map(|e| e.vertices),
        }
    }

    /// The faces of edge `e`'s two uses, in use order, when it has exactly two; `None` for a
    /// wire, boundary or non-manifold edge, or past the edges.
    pub fn edge_face_pair(self, e: usize) -> Option<[u32; 2]> {
        let mut uses = self.edge_uses(e)?;
        if uses.len() != 2 {
            return None;
        }
        Some([uses.next()?.face, uses.next()?.face])
    }

    /// Face `f`'s edge loops in stored order, each its edges in order round it with whether the
    /// loop runs along each; a loop of one vertex is left out. `None` past the faces.
    pub fn face_edge_loops(self, f: usize) -> Option<Vec<Vec<(u32, bool)>>> {
        match self {
            BodyTopology::Held(t) => Some(
                t.faces
                    .get(f)?
                    .iter()
                    .filter_map(|l| match l {
                        TopoLoop::Edges(edges) => Some(edges.clone()),
                        TopoLoop::Vertex(_) => None,
                    })
                    .collect(),
            ),
        }
    }

    /// As [`Self::face_loops`], but check both limits before copying any part of the face.
    /// The use limit is shared by all edge loops. A vertex loop only counts towards the loop limit.
    pub fn face_loops_bounded(self, f: usize, max_loops: usize, max_uses: usize) -> Option<Vec<TopoLoop>> {
        let BodyTopology::Held(t) = self;
        let loops = t.faces.get(f)?;
        if loops.len() > max_loops {
            return None;
        }
        loops.iter().try_fold(max_uses, |left, wire| match wire {
            TopoLoop::Edges(edges) => left.checked_sub(edges.len()),
            TopoLoop::Vertex(_) => Some(left),
        })?;
        Some(loops.clone())
    }

    /// Face `f`'s loops in stored order, a loop of one vertex included. `None` past the faces.
    pub fn face_loops(self, f: usize) -> Option<Vec<TopoLoop>> {
        match self {
            BodyTopology::Held(t) => t.faces.get(f).cloned(),
        }
    }

    /// The faces edge `e` bounds: each once, in the order of its uses. Empty past the edges.
    pub fn edge_faces(self, e: usize) -> Vec<usize> {
        let mut faces: Vec<usize> = Vec::with_capacity(2);
        for u in self.edge_uses(e).into_iter().flatten() {
            if !faces.contains(&(u.face as usize)) {
                faces.push(u.face as usize);
            }
        }
        faces
    }
}

/// A held body's history ([`HeldHistory`], each face and edge by its index) as a [`History`]:
/// each face and edge put at its index, each edge's faces read from the body's topology. An error
/// names what does not hold: an operand count that is not the history's, a face or edge listed
/// twice, one the topology does not have or one it has that the history leaves out. What it
/// gives is checked as every history is ([`crate::history::BodyHistory::check`]) by whoever
/// keeps it.
pub fn history_of_held(h: &HeldHistory, topology: BodyTopology<'_>) -> Result<History> {
    let slot_of = |id: u64, what: &str| usize::try_from(id).map_err(|_| bad(&format!("{what} {id} past an index")));
    let mut faces: Vec<Option<FaceProv>> = vec![None; topology.face_count()];
    for (id, prov) in &h.faces {
        let slot =
            faces.get_mut(slot_of(*id, "face")?).ok_or_else(|| bad(&format!("the history names face {id}, which the topology does not have")))?;
        if slot.is_some() {
            return Err(bad(&format!("the history lists face {id} twice")));
        }
        *slot = Some(prov.clone());
    }
    let faces = faces.into_iter().collect::<Option<Vec<_>>>().ok_or_else(|| bad("the history leaves a face out"))?;

    let mut edges: Vec<Option<Vec<EdgeOrigin>>> = vec![None; topology.edge_count()];
    for (id, origins) in &h.edges {
        let slot =
            edges.get_mut(slot_of(*id, "edge")?).ok_or_else(|| bad(&format!("the history names edge {id}, which the topology does not have")))?;
        if slot.is_some() {
            return Err(bad(&format!("the history lists edge {id} twice")));
        }
        *slot = Some(origins.clone());
    }
    let edges = edges
        .into_iter()
        .enumerate()
        .map(|(e, origins)| origins.map(|origins| EdgeProv { faces: topology.edge_faces(e), origins }))
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| bad("the history leaves an edge out"))?;
    Ok(History { operands: h.operands, faces, edges })
}

#[cfg(test)]
mod tests {
    use solidcraft_values::Vec3;

    use super::{BodyTopology, TopoLoop, TopoRegion, TopoShell, Topology};

    /// A solid (outer shell of face 0) with a closed void (shell of faces 1 and 2) and a second
    /// solid inside that void (face 3): the first solid's faces are those of both its shells.
    #[test]
    fn a_solids_faces_are_those_of_all_its_shells() {
        let shell = |faces: &[u32]| TopoShell::Faces { faces: faces.iter().map(|&f| (f, true)).collect(), wires: Vec::new() };
        let region = |shells: &[u32], void| TopoRegion { shells: shells.to_vec(), void };
        let t = Topology {
            shell_members: vec![shell(&[0]), shell(&[1, 2]), shell(&[3])],
            regions: vec![region(&[0], false), region(&[0, 1], false), region(&[1, 2], true), region(&[2], false)],
            ..Topology::default()
        };
        assert_eq!(BodyTopology::Held(&t).material_region_faces(), vec![vec![0, 1, 2], vec![3]]);
    }

    #[test]
    fn a_region_without_faces_keeps_its_place_among_the_material_regions() {
        let t = Topology {
            shell_members: vec![
                TopoShell::Vertex { vertex: 0 },
                TopoShell::Wire { edges: vec![0] },
                TopoShell::Faces { faces: vec![(3, false), (1, true)], wires: vec![] },
            ],
            regions: vec![TopoRegion::default(), TopoRegion { shells: vec![0, 1], void: false }, TopoRegion { shells: vec![2], void: false }],
            ..Topology::default()
        };
        assert_eq!(BodyTopology::Held(&t).material_region_faces(), vec![vec![], vec![3, 1]]);
    }

    /// A 40 mm cube with a closed 20 mm void and a 5 mm ball loose in it: the space round it, the
    /// hollow solid with its outside first, the void with the cube's inside first, the ball. Each
    /// face's normal leaves the material.
    #[test]
    fn regions_list_the_shell_round_them_first() {
        let cube = |half: f64| crate::box_solid(Vec3::new(-half, -half, -half), Vec3::new(half, half, half)).unwrap();
        let hollow = crate::boolean(&cube(20.0), &cube(10.0), crate::BoolOp::Cut).unwrap().unwrap();
        let body = crate::boolean(&hollow, &crate::sphere(Vec3::ZERO, 5.0).unwrap(), crate::BoolOp::Union).unwrap().unwrap();
        let boxes = body.face_boxes().unwrap();
        let topology = body.topology();
        let (shells, regions) = (topology.shells(), topology.regions());
        let reach = |shell: u32| match &shells[shell as usize] {
            TopoShell::Faces { faces, .. } => faces.iter().map(|(f, _)| boxes[*f as usize].max.x).fold(0.0, f64::max).round(),
            other => panic!("{other:?}"),
        };
        let mut found: Vec<(bool, Vec<f64>)> = regions.iter().skip(1).map(|r| (r.void, r.shells.iter().map(|s| reach(*s)).collect())).collect();
        found.sort_by(|a, b| b.1[0].total_cmp(&a.1[0]).then(a.0.cmp(&b.0)));
        assert_eq!(found, [(false, vec![20.0, 10.0]), (true, vec![10.0, 5.0]), (false, vec![5.0])]);
        assert_eq!((topology.region_count(), topology.material_region_count(), shells.len()), (4, 2, topology.shell_count()));
        let mut solids: Vec<usize> = topology.material_region_faces().iter().map(Vec::len).collect();
        solids.sort_unstable();
        assert_eq!(solids, [1, 12]);
        for region in regions.iter().skip(1).filter(|r| !r.void) {
            for shell in &region.shells {
                let TopoShell::Faces { faces, .. } = &shells[*shell as usize] else { panic!("a shell of faces") };
                for &(f, outward) in faces {
                    assert_eq!(body.face_sense(f as usize), Some(outward), "face {f}");
                }
            }
        }
    }

    /// Each shell once, whichever regions it bounds: one of a block, two of a block with a closed void
    /// and of two blocks apart, and one of a sheet.
    #[test]
    fn a_shell_is_listed_once() {
        let block = |at: f64, half: f64| crate::box_solid(Vec3::new(at - half, -half, -half), Vec3::new(at + half, half, half)).unwrap();
        let one = block(0.0, 20.0);
        let hollow = crate::boolean(&one, &block(0.0, 10.0), crate::BoolOp::Cut).unwrap().unwrap();
        let apart = crate::join_apart(&[one.clone(), block(100.0, 20.0)]).unwrap().unwrap();
        let square =
            solidcraft_values::Loop2::polygon(&[[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]].map(|[x, y]| solidcraft_values::Vec2::new(x, y)));
        let sheet = crate::patch_region(&solidcraft_values::Plane::XY, &solidcraft_values::Region2 { outer: square, holes: vec![] }).unwrap();
        for (what, body, shells, regions) in [
            ("block", one, vec![6], vec![vec![0], vec![0]]),
            ("hollow block", hollow, vec![6, 6], vec![vec![0], vec![0, 1], vec![1]]),
            ("two blocks", apart, vec![6, 6], vec![vec![0, 1], vec![0], vec![1]]),
            ("sheet", sheet, vec![1], vec![vec![0]]),
        ] {
            let t = body.topology();
            let faces: Vec<usize> = t.shells().iter().map(|s| if let TopoShell::Faces { faces, .. } = s { faces.len() } else { 0 }).collect();
            assert_eq!((t.shell_count(), t.face_shell_count(), body.shell_count()), (shells.len(), shells.len(), shells.len()), "{what}");
            assert_eq!(faces, shells, "{what}");
            // By the faces they hold, whatever order scx numbers them in.
            let mut found: Vec<usize> = t.regions().iter().map(|r| r.shells.len()).collect();
            let mut want: Vec<usize> = regions.iter().map(Vec::len).collect();
            found[1..].sort_unstable();
            want[1..].sort_unstable();
            assert_eq!(found, want, "{what}");
        }
    }

    /// The limits count before anything is copied: a drilled plate's top has two loops, of four edges
    /// and of one.
    #[test]
    fn bounded_face_loops_preserve_order_and_count_uses_across_holes() {
        let plate = crate::box_solid(Vec3::ZERO, Vec3::new(40.0, 30.0, 10.0)).unwrap();
        let drill = crate::cylinder(Vec3::new(20.0, 15.0, -5.0), Vec3::Z, 5.0, 30.0).unwrap();
        let body = crate::boolean(&plate, &drill, crate::BoolOp::Cut).unwrap().unwrap();
        let topology = body.topology();
        let top = (0..topology.face_count()).find(|f| topology.face_loops(*f).unwrap().len() == 2).unwrap();
        let all = topology.face_loops(top).unwrap();
        assert_eq!(topology.region_count(), 2);
        let uses: usize = all.iter().map(|l| if let TopoLoop::Edges(e) = l { e.len() } else { 0 }).sum();
        assert_eq!(topology.face_loops_bounded(top, 2, uses), Some(all));
        assert!(topology.face_loops_bounded(top, 1, uses).is_none() && topology.face_loops_bounded(top, 2, uses - 1).is_none());
        assert!(topology.face_loops_bounded(topology.face_count(), 9, 99).is_none());
    }

    /// A 40 mm cube with a closed 20 mm void, and a 5 mm ball loose inside the void: the void's
    /// faces are the six round it, not the cube's outside or the ball's. A solid cube has none.
    #[test]
    fn a_void_has_the_faces_of_its_outer_shell() {
        let cube = |half: f64| crate::box_solid(Vec3::new(-half, -half, -half), Vec3::new(half, half, half)).unwrap();
        assert!(cube(20.0).topology().void_faces().is_empty());
        let hollow = crate::boolean(&cube(20.0), &cube(10.0), crate::BoolOp::Cut).unwrap().unwrap();
        let ball = crate::sphere(Vec3::ZERO, 5.0).unwrap();
        for body in [hollow.clone(), crate::boolean(&hollow, &ball, crate::BoolOp::Union).unwrap().unwrap()] {
            let voids = body.topology().void_faces();
            assert_eq!(voids.iter().map(Vec::len).collect::<Vec<_>>(), vec![6]);
            // Each wall of the void is 20 mm square; the cube's faces are 40 mm square.
            for &f in &voids[0] {
                let area = body.face_area(usize::try_from(f).unwrap()).unwrap().unwrap();
                assert!((area - 400.0).abs() < 1e-6, "face {f}: {area}");
            }
        }
    }
}
