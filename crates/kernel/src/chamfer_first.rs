//! Which face of an edge takes the first distance of a two-sided chamfer where neither looks up
//! most (behaviour decision 288): an upright edge's two faces lean alike, so the way the edge runs
//! says it, as on solidcore ([`runs_back`]). A cut can make an edge run another way, so a Chamfer
//! saves the face each such edge had ([`tied_first_faces`]) and holds it for the chamfers it makes
//! ([`first_sides_scope`]).

use std::cell::RefCell;
use std::sync::Arc;

use scx_blend::edge_faces_along;
use scx_brep::{Brep, EdgeId, EdgeShape, FaceId};
use solidcraft_values::Vec3;

use crate::blend::to_scx;
use crate::body::Body;

/// The face of the edge at `at` that has the first distance, by its outward normal there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirstSide {
    /// A point on the edge.
    pub at: Vec3,
    /// The outward unit normal of the face, at the middle of the edge.
    pub normal: Vec3,
}

/// Which face comes first where an edge's two lean alike.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TieRule {
    /// As the edge runs ([`runs_back`]).
    AsItRuns,
    /// As if every edge ran upward: behaviour decision 195, what rounds 46 to 56 did.
    Upward,
}

/// An edge whose faces lean alike, by index in the body's edge order, and its two faces, the one with
/// the first distance first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TiedEdge {
    pub edge: usize,
    pub faces: [usize; 2],
}

thread_local! {
    static HELD: RefCell<Option<Arc<Vec<FirstSide>>>> = const { RefCell::new(None) };
}

/// What [`first_sides_scope`] holds; the sides held before it are back when it is dropped.
#[must_use = "the sides hold only while the scope is kept"]
#[derive(Debug)]
pub struct FirstSidesScope {
    before: Option<Arc<Vec<FirstSide>>>,
    own_thread: std::marker::PhantomData<*const ()>,
}

impl Drop for FirstSidesScope {
    fn drop(&mut self) {
        HELD.with(|h| *h.borrow_mut() = self.before.take());
    }
}

/// This thread's two-sided chamfers give `sides` their first distance until the scope is dropped,
/// where the faces of such an edge lean alike.
pub fn first_sides_scope(sides: Vec<FirstSide>) -> FirstSidesScope {
    within(Some(Arc::new(sides)))
}

/// What this thread holds, for the worker threads of [`crate::par::map_on_threads`] to take.
pub(crate) fn held() -> Option<Arc<Vec<FirstSide>>> {
    HELD.with(|h| h.borrow().clone())
}

/// [`first_sides_scope`] of what another thread holds.
pub(crate) fn within(held: Option<Arc<Vec<FirstSide>>>) -> FirstSidesScope {
    FirstSidesScope { before: HELD.with(|h| h.replace(held)), own_thread: std::marker::PhantomData }
}

/// The first faces of some edges of a body, by up.
pub(crate) struct ByUp {
    /// Each edge's two faces with how far each looks up: alike for a tie, its first face first.
    pub leans: Vec<(EdgeId, [(FaceId, f64); 2])>,
    /// The face scx takes alone when it is asked by up.
    pub alone: Vec<FaceId>,
    /// The face that takes the first distance.
    pub first: Vec<FaceId>,
}

/// The first face of each of `once` (distinct edges of `body`): the one that looks up most, and for a
/// tie the one held for it ([`first_sides_scope`]), else the one `rule` says, kept on one side along a
/// tangent chain and across a face that tied edges share (`scx_blend::sides_kept_along_chains`,
/// #24995, #25844). `None` where the faces can't be told.
pub(crate) fn by_up(body: &Body, once: &[usize], rule: TieRule) -> Option<ByUp> {
    let brep = body.scx().ok()?;
    let along = |id: EdgeId, dir: Vec3| {
        crate::scx::with_cx(|cx| {
            let mut budget = cx.budget();
            edge_faces_along(brep, id, to_scx(dir), &mut budget, cx.stop)
        })
        .ok()
    };
    let apart = |a: f64, b: f64| (b - a).abs() > scx_blend::SIDES_LEAN_APART;
    // A held side goes with the edge its point is on, on this body.
    let sides: Vec<(usize, Vec3)> = held()
        .iter()
        .flat_map(|held| held.iter())
        .filter_map(|side| Some((*crate::scx::ops::blend::picked_edges(body, &[side.at]).ok()?.0.first()?, side.normal)))
        .collect();
    let mut leans = Vec::with_capacity(once.len());
    let mut alone = Vec::with_capacity(once.len());
    let mut said = Vec::with_capacity(once.len());
    for &e in once {
        let id = body.edge_id(e).ok()?;
        let [(f, l), (g, m)] = along(id, Vec3::new(0.0, 0.0, 1.0))?;
        // Alike but for rounding is a tie, as where the chamfer itself chooses.
        if apart(l, m) {
            alone.push(if m > l { g } else { f });
            leans.push((id, [(f, l), (g, m)]));
            said.push(false);
            continue;
        }
        alone.push(f);
        let kept = sides.iter().find(|(at, _)| *at == e).and_then(|(_, normal)| along(id, *normal)).filter(|[(_, a), (_, b)]| apart(*a, *b));
        let second = match (kept, rule) {
            (Some([(p, a), (q, b)]), _) => (if b > a { q } else { p }) == g,
            (None, TieRule::AsItRuns) => runs_back(brep, id),
            (None, TieRule::Upward) => runs_down(brep, id),
        };
        leans.push((id, if second { [(g, l), (f, l)] } else { [(f, l), (g, l)] }));
        said.push(kept.is_some());
    }
    // The edges up decides lead, then those held, which count as told; the other ties follow them.
    let mut order: Vec<usize> = (0..leans.len()).collect();
    let rank = |i: &usize| match (leans.get(*i), said.get(*i)) {
        (Some((_, [(_, l), (_, m)])), _) if apart(*l, *m) => 0,
        (_, Some(true)) => 1,
        _ => 2,
    };
    order.sort_by_key(rank);
    let asked: Vec<_> = order
        .iter()
        .filter_map(|&i| {
            let (id, [(f, l), other]) = *leans.get(i)?;
            Some((id, [(f, if said.get(i) == Some(&true) { l + 1.0 } else { l }), other]))
        })
        .collect();
    let kept = scx_blend::sides_kept_along_chains(brep, &asked).ok()?;
    let mut first = alone.clone();
    for (i, face) in order.into_iter().zip(kept) {
        *first.get_mut(i)? = face;
    }
    Some(ByUp { leans, alone, first })
}

/// Whether the second face of a tie comes first, for the edge `e` of `brep`. As solidcore has it: an
/// edge between two flat faces stands as it runs (a cut's edge runs along the product of the two
/// normals, an extruded one along the extrusion), and an edge along a wall swept from a curve (a
/// cylinder, an extruded spline) as if it ran the way the wall was swept, which is up its surface's
/// second parameter. Which way scx runs such an edge depends on the side of the wall it is at.
fn runs_back(brep: &Brep, e: EdgeId) -> bool {
    let Some(edge) = brep.edge(e) else { return false };
    let EdgeShape::Curve { interval, .. } = edge.shape() else { return false };
    let up_the_wall = |face: FaceId| -> Option<[f64; 2]> {
        let face = brep.face(face).filter(|f| !matches!(f.surface(), scx_surface::Surface::Plane(_)))?;
        let [a, b] = [interval.min(), interval.max()].map(|t| face.uv_on_edge(e, t));
        Some([a?.y, b?.y])
    };
    edge.fins().find_map(|fin| up_the_wall(fin.face)).is_some_and(|[from, to]| from > to)
}

/// Whether the edge `e` of `brep` ends lower than it starts ([`TieRule::Upward`]).
fn runs_down(brep: &Brep, e: EdgeId) -> bool {
    brep.edge(e).is_some_and(|e| e.start().point().z > e.end().point().z + solidcraft_geom::LINEAR_TOL)
}

/// The edges a two-sided chamfer of `edges` blends whose faces lean alike, each with the face that has
/// the first distance (before any flip) first; those the scope holds have the face it says. Empty where
/// the faces can't be told.
pub fn tied_first_faces(body: &Body, edges: &[Vec3], rule: TieRule) -> Vec<TiedEdge> {
    let found = || {
        let (picked, _) = crate::scx::ops::blend::picked_edges(body, edges).ok()?;
        let mut once: Vec<usize> = Vec::with_capacity(picked.len());
        for e in picked {
            if !once.contains(&e) {
                once.push(e);
            }
        }
        let ByUp { leans, first, .. } = by_up(body, &once, rule)?;
        let tied = once.iter().zip(&leans).zip(&first).filter(|((_, (_, [(_, l), (_, m)])), _)| l == m);
        tied.map(|((&edge, (_, [(f, _), (g, _)])), first)| {
            let other = if first == f { g } else { f };
            Some(TiedEdge { edge, faces: [body.face_index(*first)?, body.face_index(*other)?] })
        })
        .collect::<Option<Vec<_>>>()
    };
    found().unwrap_or_default()
}

/// Edge `edge` of `body` with `face`, one of its two, first; `None` where its normal doesn't tell it
/// from the other.
pub fn first_side(body: &Body, edge: usize, face: usize) -> Option<FirstSide> {
    let at = crate::curvature_comb::edge_middle(body, edge).ok()??;
    Some(FirstSide { at, normal: crate::blend::face_singled_out(body, edge, face)? })
}
