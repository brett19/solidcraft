//! Fillets and chamfers through scx's blend (`scx_blend::blend_with`).
//!
//! Each kernel entry point ([`crate::fillet`], [`crate::chamfer`], …) hands its arguments here
//! unchanged: each point picks the body's nearest edge (`scx_bodyq::pick_by_points`: the nearest,
//! the first of two as near, and a smooth edge passed over for a sharp one as near), scx blends
//! exactly those edges and the corners where they meet (a pick's tangent chain is the caller's to
//! ask for, [`crate::tangent_chain`]), and the result is held as scx made it, with its history
//! from scx's changes (`crate::scx::history`). What scx does not build is its typed refusal,
//! worded here.

use scx_blend::{BlendAsk, BlendOptions, Chamfer, EdgeLaw, InsertError, SetBack, Size, TurnChoice};
use scx_brep::{EdgeId, FaceId, VertexId};
use scx_num::error::ErrorKind;
use scx_num::units::Length;
use scx_surface::blend::{Fullness, LawRound, Measure, Section, SmoothOrder};
use solidcraft_values::Vec3;

use crate::blend_variable::RadiusSpline;
use crate::body::Body;
use crate::scx::ScxBody;
use crate::scx::gaps::{Gap, unported};
use crate::{FilletTurn, KernelError, Result};

/// A constant-radius round of the edges nearest `edges` ([`crate::fillet`]).
/// The rounds turn at side edges as `turn` says.
pub(crate) fn fillet(body: &Body, edges: &[Vec3], radius: f64, turn: FilletTurn) -> Result<Body> {
    imp::blend(body, "fillet", Kind::Round(turn), edges, &vec![radius; edges.len()])
}

/// [`fillet`], with the picks whose edges a larger, overflowing round removed whole.
pub(crate) fn fillet_removing(body: &Body, edges: &[Vec3], radius: f64, turn: FilletTurn) -> Result<(Body, Vec<Vec3>)> {
    let (b, dropped) = imp::blend_dropping(body, "fillet", Kind::Round(turn), edges, &vec![radius; edges.len()])?;
    Ok((b, edges.iter().zip(dropped).filter(|(_, d)| *d).map(|(p, _)| *p).collect()))
}

/// Each edge rounded at its own radius ([`crate::fillet_each`]), turning at side edges as `turn`
/// says.
pub(crate) fn fillet_each(body: &Body, edges: &[Vec3], radii: &[f64], turn: FilletTurn) -> Result<Body> {
    if radii.len() != edges.len() {
        return Err(KernelError::Invalid("one radius per edge".into()));
    }
    imp::blend(body, "fillet", Kind::Round(turn), edges, radii)
}

/// A constant-radius round whose corners at `setbacks` (a point at each corner's vertex, and the
/// distance its patch starts along each edge there) are set back ([`crate::fillet_setback`]).
pub(crate) fn fillet_setback(body: &Body, edges: &[Vec3], radius: f64, setbacks: &[(Vec3, f64)]) -> Result<Body> {
    imp::blend_setback(body, edges, &vec![radius; edges.len()], setbacks)
}

/// A set-back blend whose corners are left open ([`fillet_setback_open`]): the sheet, its
/// history over the body it was made from, and per corner the edges round its hole in order,
/// each its index in the sheet's edge order with whether the face beside it runs it forwards.
pub(crate) struct OpenCorners {
    pub(crate) sheet: Body,
    pub(crate) holes: Vec<Vec<(usize, bool)>>,
}

/// [`fillet_setback`] with each set-back corner left open (`scx_blend::blend_open`): the rounds
/// up to the corners' setback sections, without the patch that would fill each corner, for the
/// caller to fill. `curvature`: the rounds' sections are curvature-continuous ([`fillet_g2`]),
/// else circular.
pub(crate) fn fillet_setback_open(body: &Body, edges: &[Vec3], radius: f64, setbacks: &[(Vec3, f64)], curvature: bool) -> Result<OpenCorners> {
    let kind = if curvature { Kind::Curvature } else { Kind::Round(FilletTurn::Mitre) };
    imp::blend_setback_open(body, kind, edges, &vec![radius; edges.len()], setbacks)
}

/// Curvature-continuous rounds with the setback of a round of `radius` ([`crate::fillet_g2`]).
pub(crate) fn fillet_g2(body: &Body, edges: &[Vec3], radius: f64) -> Result<Body> {
    imp::blend(body, "G2 fillet", Kind::Curvature, edges, &vec![radius; edges.len()])
}

/// Rounds `chord` wide from contact to contact ([`crate::fillet_chord`]).
pub(crate) fn fillet_chord(body: &Body, edges: &[Vec3], chord: f64) -> Result<Body> {
    imp::blend(body, "chord fillet", Kind::Chord, edges, &vec![chord; edges.len()])
}

/// An equal-distance chamfer ([`crate::chamfer`]).
pub(crate) fn chamfer(body: &Body, edges: &[Vec3], distance: f64) -> Result<Body> {
    imp::blend(body, "chamfer", Kind::Chamfer, edges, &vec![distance; edges.len()])
}

/// A chamfer `d1` back along the face facing up most (down most with `flip`), the other side by
/// `side` ([`crate::chamfer_sides`]).
pub(crate) fn chamfer_sides(body: &Body, edges: &[Vec3], d1: f64, side: crate::ChamferSide, flip: bool) -> Result<Body> {
    imp::sides(body, edges, d1, side, flip)
}

/// [`chamfer_sides`] with `d1` back along the face whose outward normal at the middle of its edge
/// leans most along `first` (the first of the edge's two faces where they lean alike).
pub(crate) fn chamfer_sides_along(body: &Body, edges: &[Vec3], d1: f64, side: crate::ChamferSide, first: Vec3) -> Result<Body> {
    imp::sides_along(body, edges, d1, side, first)
}

pub(crate) fn fillet_two_distances(body: &Body, edges: &[Vec3], distances: [f64; 2], flip: bool) -> Result<Body> {
    imp::two_distances(body, edges, distances, flip)
}

/// One edge rounded with the radius `spline` (checked by the caller) along it from the end
/// nearest `start` ([`crate::fillet_variable_spline`]).
pub(crate) fn fillet_variable(body: &Body, edge_at: Vec3, start: Vec3, spline: &RadiusSpline) -> Result<Body> {
    imp::variable(body, edge_at, start, spline)
}

/// The edges at `edges`, one tangent chain, rounded with the radius `spline` along the whole
/// chain from its end nearest `start` ([`crate::fillet_variable_spline_chain`]).
pub(crate) fn fillet_variable_chain(body: &Body, edges: &[Vec3], start: Vec3, spline: &RadiusSpline) -> Result<Body> {
    imp::variable_chain(body, edges, start, spline)
}

/// The edges `picks` select, in the body's edge order, as a blend resolves them, and per edge
/// whether a pick passes it over (none: scx's pick passes over smooth edges itself).
pub(crate) fn picked_edges(body: &Body, picks: &[Vec3]) -> Result<(Vec<usize>, Vec<bool>)> {
    let picked = imp::resolve(body, picks)?;
    Ok((picked.edges, Vec::new()))
}

/// `brep` (made from `body` with `changes`) held, with its history over `body` from scx's
/// changes.
pub(crate) fn held_result(body: &Body, brep: scx_brep::Brep, changes: &scx_brep::Changes) -> Result<Body> {
    imp::held_result(body, brep, changes)
}

#[derive(Clone, Copy)]
enum Kind {
    /// Constant-radius rounds, turning at side edges as the [`FilletTurn`] says.
    Round(FilletTurn),
    Curvature,
    Chord,
    Chamfer,
}

mod imp {
    use super::*;

    /// The most edges or corners one blend takes.
    const MAX_POINTS: usize = 1000;

    /// How far a pick may lie from its edge.
    fn pick_tolerance(body: &Body) -> f64 {
        body.size() * 0.05 + 1e-3
    }

    fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
        Vec3::new(p.x, p.y, p.z)
    }

    fn dist(a: Vec3, b: Vec3) -> f64 {
        let d = a - b;
        (d.x * d.x + d.y * d.y + d.z * d.z).sqrt()
    }

    pub(super) struct Picked {
        /// Each pick's edge in the body's edge order.
        pub(super) edges: Vec<usize>,
        /// Each pick's scx edge.
        pub(super) ids: Vec<EdgeId>,
        /// A point halfway along each, on its curve.
        #[cfg_attr(not(test), allow(dead_code))]
        pub(super) points: Vec<[f64; 3]>,
    }

    /// The edges `picks` select (`scx_bodyq::pick_by_points`): the nearest within the pick
    /// tolerance, the first of two as near, and a pick as near to a smooth join (a seam, or faces
    /// meeting tangentially) as to a sharp edge takes the sharp edge.
    pub(super) fn resolve(body: &Body, picks: &[Vec3]) -> Result<Picked> {
        if picks.iter().any(|p| !p.is_finite()) {
            return Err(KernelError::Invalid("edge picks must be finite points".into()));
        }
        let held = body.scx_held()?;
        let brep = held.brep();
        let points: Vec<scx_num::vector3d::Point3> = picks.iter().map(|p| scx_num::vector3d::Point3::new(p.x, p.y, p.z)).collect();
        let rule = scx_bodyq::PickRule { tie: scx_bodyq::Tie::First, smooth: Some(crate::smooth_edges::ANGLE) };
        let tol = Length::from_mm(pick_tolerance(body).min(scx_bodyq::MAX_PICK_TOLERANCE * 0.5));
        let found = crate::scx::with_cx(|cx| {
            let mut budget = cx.budget();
            scx_bodyq::pick_by_points(brep, &points, scx_brep::EntityKind::Edge, tol, rule, &mut budget, cx.stop)
        })
        .map_err(|e| match e {
            scx_bodyq::BodyqError::Refused(scx_bodyq::BodyqRefusal::PickNone { point, .. }) => match picks.get(point) {
                Some(p) => KernelError::Invalid(format!("no edge near the pick at ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)),
                None => KernelError::Invalid("no edge near a pick".into()),
            },
            e => KernelError::Failed(format!("picking the edges to blend: {e}")),
        })?;
        let mut out = Picked { edges: Vec::with_capacity(picks.len()), ids: Vec::with_capacity(picks.len()), points: Vec::with_capacity(picks.len()) };
        for i in 0..picks.len() {
            let Some(scx_brep::Entity::Edge(e)) = found.entity_of(i) else {
                return Err(KernelError::Failed("picking the edges to blend: a pick took no edge".into()));
            };
            let index = held.ids().edge_index(e).ok_or_else(|| KernelError::Failed("picking the edges to blend: an edge not in the body".into()))?;
            let mid = scx_bodyq::edge_middle(brep, e).map(v3).or_else(|| picks.get(i).copied()).unwrap_or(Vec3::new(0.0, 0.0, 0.0));
            out.edges.push(index);
            out.ids.push(e);
            out.points.push([mid.x, mid.y, mid.z]);
        }
        Ok(out)
    }

    fn sizes_ok(what: &str, sizes: &[f64]) -> Result<()> {
        if sizes.is_empty() || sizes.len() > MAX_POINTS {
            return Err(KernelError::Invalid(format!("{what}: select 1…{MAX_POINTS} edges")));
        }
        if sizes.iter().any(|s| !(s.is_finite() && *s > 1e-6 && *s < 1e6)) {
            return Err(KernelError::Invalid(format!("{what}: the size must be positive and finite")));
        }
        Ok(())
    }

    fn turn_choice(turn: FilletTurn) -> TurnChoice {
        match turn {
            FilletTurn::Mitre => TurnChoice::Mitre,
            FilletTurn::Swept => TurnChoice::Swept,
            FilletTurn::Auto => TurnChoice::Auto,
        }
    }

    fn section(kind: Kind) -> Section {
        match kind {
            Kind::Round(_) | Kind::Chord => Section::Circle,
            Kind::Curvature => Section::Smooth { order: SmoothOrder::G2, fullness: Fullness::EqualArea },
            Kind::Chamfer => Section::Chord,
        }
    }

    fn size(kind: Kind, x: f64) -> Size {
        match kind {
            Kind::Round(_) | Kind::Curvature => Size::Radius(Length::from_mm(x)),
            Kind::Chord => Size::ChordWidth(Length::from_mm(x)),
            Kind::Chamfer => Size::Chamfer(Chamfer::Equal(Length::from_mm(x))),
        }
    }

    /// One ask per size, the edges of each size together, each edge once (its first size).
    fn asks(kind: Kind, edges: &[EdgeId], sizes: &[f64]) -> Vec<BlendAsk> {
        let mut seen: Vec<EdgeId> = Vec::new();
        let mut out: Vec<(u64, Vec<EdgeId>)> = Vec::new();
        for (e, x) in edges.iter().zip(sizes) {
            if seen.contains(e) {
                continue;
            }
            seen.push(*e);
            match out.iter_mut().find(|g| g.0 == x.to_bits()) {
                Some(g) => g.1.push(*e),
                None => out.push((x.to_bits(), vec![*e])),
            }
        }
        out.into_iter().map(|(x, edges)| BlendAsk { edges, size: size(kind, f64::from_bits(x)), section: section(kind) }).collect()
    }

    /// scx's refusal of a blend as the kernel's error.
    pub(super) fn refusal(what: &str, chamfer_scale: bool, e: &InsertError) -> KernelError {
        let word = if what.contains("chamfer") {
            "distance"
        } else if what.contains("chord") {
            "chord width"
        } else {
            "radius"
        };
        match e {
            InsertError::TooLarge { fits, .. } => {
                let note = if chamfer_scale {
                    format!("the largest that fits is {} mm on the larger side", crate::blend::trimmed_mm(*fits))
                } else {
                    crate::blend::largest_fit_note(word, *fits)
                };
                KernelError::TooLarge(format!("the {what} is larger than the faces beside its edges allow; {note}"))
            }
            InsertError::BandsCross { .. } => KernelError::TooLarge(format!(
                "the {what} is larger than the faces beside its edges allow: the blends of two edges overlap on a face they share ({e})"
            )),
            InsertError::BreaksThrough(b) => {
                let note = b.fit().map(|f| format!("; {}", crate::blend::largest_fit_note(word, f.mm()))).unwrap_or_default();
                let at = b.at();
                let at = format!("({:.3}, {:.3}, {:.3})", at.x, at.y, at.z);
                KernelError::TooLarge(format!(
                    "the {what} is larger than the faces beside its edges allow: it would cut through into the hollow at {at} and open the part ({e}){note}"
                ))
            }
            InsertError::TooSmall { .. } => KernelError::Invalid(format!("the {what} is too small to change the part ({e})")),
            // A blend wider than a face curving tighter than it, or than a face as wide as it,
            // or past the part beside its run-on: too large, scx naming the size that fits.
            InsertError::Plan(scx_blend::PlanError::Trace {
                cause:
                    scx_blend::TraceError::TooTight { fits, .. }
                    | scx_blend::TraceError::OffsetCollapses { fits, .. }
                    | scx_blend::TraceError::RollsPastEnd { fits: Some(fits), .. },
                ..
            }
            | scx_blend::PlanError::IntoThePart { fits, .. })
                if *fits > 0.0 =>
            {
                let note = if chamfer_scale { String::new() } else { format!("; {}", crate::blend::largest_fit_note(word, *fits)) };
                KernelError::TooLarge(format!("the {what} is larger than the faces beside its edges allow ({e}){note}"))
            }
            // A varying round whose balls fold over one another: its radius is too large there.
            InsertError::Plan(scx_blend::PlanError::Trace {
                cause: scx_blend::TraceError::Blend { cause: scx_surface::blend::BlendError::BallsFold { .. } },
                ..
            }) => KernelError::TooLarge(format!("the {what} is larger than the faces beside its edges allow ({e})")),
            // A blend that runs on past the face it ends on, or past that face's side edge, is
            // too large, and scx names the size below which it ends there.
            InsertError::Geom { cause: scx_blend::GeomError::PassesOverEndFace { fits, .. }, .. } if *fits > 0.0 => KernelError::TooLarge(format!(
                "the {what} is larger than the faces beside its edges allow: the round passes over the face it ends on ({e}); {}",
                crate::blend::largest_fit_note(word, *fits)
            )),
            InsertError::Geom { cause: scx_blend::GeomError::PastSideEdge { fits, .. } | scx_blend::GeomError::OverflowsSideEdge { fits, .. }, .. }
                if *fits > 0.0 =>
            {
                KernelError::TooLarge(format!(
                    "the {what} is larger than the faces beside its edges allow: it runs past the side edge of the face it ends on ({e}); {}",
                    crate::blend::largest_fit_note(word, *fits)
                ))
            }
            _ => {
                let row = e.row().map(|r| format!(", row {r}")).unwrap_or_default();
                let text = format!("scx refuses the {what} ({}{row}): {e}", e.name());
                match e.kind() {
                    ErrorKind::Unsupported => KernelError::from(unported(Gap::ScxRefuses, text)),
                    ErrorKind::Cancelled => crate::watch::cancelled_error(what),
                    _ => KernelError::Failed(text),
                }
            }
        }
    }

    pub(super) fn held_result(body: &Body, brep: scx_brep::Brep, changes: &scx_brep::Changes) -> Result<Body> {
        let before = body.scx_held()?;
        let mut out = ScxBody::hold_with(brep, None);
        out.history = Some(crate::scx::history::of(&out, changes, &[before]));
        Ok(Body::of_scx(out))
    }

    /// `asks` blended on `body` under `opts`: the result and the asked edges a larger round
    /// took away whole.
    fn run(body: &Body, what: &str, chamfer_scale: bool, asks: &[BlendAsk], opts: &BlendOptions) -> Result<(Body, Vec<EdgeId>)> {
        let brep = body.scx()?;
        let done = crate::scx::with_cx(|cx| scx_blend::blend_with(brep, asks, opts, cx)).map_err(|e| refusal(what, chamfer_scale, &e))?;
        if done.made.is_empty() {
            return Err(KernelError::Failed(format!("scx made no change: the {what} built no face")));
        }
        let removed = done.removed.clone();
        let out = held_result(body, done.done.body, &done.done.changes)?;
        Ok((out, removed))
    }

    pub(super) fn blend(body: &Body, what: &str, kind: Kind, edges: &[Vec3], sizes: &[f64]) -> Result<Body> {
        blend_dropping(body, what, kind, edges, sizes).map(|(b, _)| b)
    }

    /// [`blend`], with whether each of `edges` picked an edge a larger round removed whole.
    pub(super) fn blend_dropping(body: &Body, what: &str, kind: Kind, edges: &[Vec3], sizes: &[f64]) -> Result<(Body, Vec<bool>)> {
        body.require_brep(what)?;
        sizes_ok(what, sizes)?;
        let picked = resolve(body, edges)?;
        let next = crate::blend::unfinished_chain(body, edges, &picked.edges, &[])?;
        let Kind::Round(turn) = kind else {
            return run(body, what, false, &asks(kind, &picked.ids, sizes), &BlendOptions::default())
                .map(|(out, removed)| (out, picked.ids.iter().map(|e| removed.contains(e)).collect()))
                .map_err(|e| crate::blend::with_continuation(e, next));
        };
        // Constant-radius rounds: the body keeps what they were made on, and a later round at a
        // corner where they meet blends them again with it (crate::blend_corner).
        let out = match crate::blend_corner::later_corners(body, &picked.edges, sizes, turn)? {
            Some((later, new)) => reblend(body, what, &later, turn).map(|(b, dropped_new)| {
                let dropped = picked
                    .edges
                    .iter()
                    .map(|e| new.iter().position(|(n, _)| n == e).is_some_and(|j| dropped_new.get(j).copied().unwrap_or(false)))
                    .collect();
                (b.with_rounds(body, new, turn), dropped)
            }),
            None => {
                let opts = BlendOptions { turn: turn_choice(turn), ..BlendOptions::default() };
                run(body, what, false, &asks(kind, &picked.ids, sizes), &opts).map(|(out, removed)| {
                    let dropped = picked.ids.iter().map(|e| removed.contains(e)).collect();
                    (out.with_rounds(body, picked.edges.iter().copied().zip(sizes.iter().copied()).collect(), turn), dropped)
                })
            }
        };
        out.map_err(|e| crate::blend::with_continuation(e, next))
    }

    /// The blend `later` makes of its base, every round from the earliest meeting the new edges'
    /// corners on and the new edges in one, with its history over `body`
    /// ([`crate::blend_corner::rebase`]), and whether each new edge (in `later`'s order) was
    /// removed whole by a larger round. Each edge keeps the turn choice and group of the feature
    /// that made it.
    fn reblend(body: &Body, what: &str, later: &crate::blend_corner::Later, turn: FilletTurn) -> Result<(Body, Vec<bool>)> {
        let base = &later.base;
        let mut ids = Vec::with_capacity(later.edges.len());
        let mut radii = Vec::with_capacity(later.edges.len());
        let mut edge_turns = Vec::with_capacity(later.edges.len());
        for (e, r, edge_turn, group) in &later.edges {
            let id = base.edge_id(*e).map_err(|_| KernelError::Failed(format!("{what}: an earlier round's edge is not in the body it was made on")))?;
            ids.push(id);
            radii.push(*r);
            edge_turns.push(scx_blend::EdgeTurn { edge: id, turn: turn_choice(*edge_turn), group: *group });
        }
        sizes_ok(what, &radii)?;
        let opts = BlendOptions { turn: turn_choice(turn), edge_turns, ..BlendOptions::default() };
        let (out, removed) = run(base, what, false, &asks(Kind::Round(turn), &ids, &radii), &opts)?;
        // The new edges are the last of `later.edges`.
        let new = ids.get(ids.len().saturating_sub(later.new_count())..).unwrap_or_default();
        let dropped_new = new.iter().map(|e| removed.contains(e)).collect();
        let history = out.history().and_then(|h| crate::blend_corner::rebase(h, later, body));
        Ok((out.with_checked_history(history, &[(body.face_count(), body.edge_count())]).inherit_regularization_protection(body), dropped_new))
    }

    /// The vertex of `body` nearest each point, within the pick tolerance.
    fn corner_vertices(body: &Body, picks: impl Iterator<Item = Vec3>) -> Result<Vec<VertexId>> {
        let brep = body.scx()?;
        let reach = pick_tolerance(body);
        picks
            .map(|p| {
                brep.vertices()
                    .map(|v| (dist(v3(v.point()), p), v.id()))
                    .filter(|(d, _)| *d <= reach)
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map(|(_, v)| v)
                    .ok_or_else(|| KernelError::Invalid(format!("no corner near the setback point ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)))
            })
            .collect()
    }

    /// The setbacks asked: each picked edge ending at a corner, set back there by its distance.
    fn setbacks_of(body: &Body, edges: &[EdgeId], corners: &[VertexId], distances: &[f64]) -> Result<Vec<SetBack>> {
        let brep = body.scx()?;
        let mut out: Vec<SetBack> = Vec::new();
        for (&v, &d) in corners.iter().zip(distances) {
            let mut rounded = false;
            for &e in edges {
                let at = brep.edge(e).is_some_and(|x| x.ends().contains(&v));
                rounded |= at;
                if at && !out.iter().any(|s| s.edge == e && s.vertex == Some(v)) {
                    out.push(SetBack { edge: e, vertex: Some(v), distance: Length::from_mm(d) });
                }
            }
            // A setback at a corner where no rounded edge ends sets nothing back: refused, not
            // dropped.
            if !rounded {
                let at = brep.vertex(v).map(|x| v3(x.point())).map(|p| format!(" at ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)).unwrap_or_default();
                return Err(KernelError::Invalid(format!("the setback{at} is at a corner where no rounded edge ends")));
            }
        }
        Ok(out)
    }

    fn setbacks_ok(what: &str, setbacks: &[(Vec3, f64)]) -> Result<()> {
        if setbacks.is_empty() || setbacks.len() > MAX_POINTS {
            return Err(KernelError::Invalid(format!("{what}: give 1…{MAX_POINTS} corners")));
        }
        if setbacks.iter().any(|(p, d)| !p.is_finite() || !(d.is_finite() && *d > 1e-6 && *d < 1e6)) {
            return Err(KernelError::Invalid(format!("{what}: each corner is a finite point with a positive, finite setback")));
        }
        Ok(())
    }

    /// The asks and options of rounds with corner setbacks: each corner point picks the body's
    /// nearest vertex (within the pick tolerance).
    fn setback_plan(body: &Body, what: &str, kind: Kind, edges: &[Vec3], sizes: &[f64], setbacks: &[(Vec3, f64)]) -> Result<(Vec<BlendAsk>, BlendOptions, Option<Vec3>)> {
        body.require_brep(what)?;
        sizes_ok(what, sizes)?;
        setbacks_ok(what, setbacks)?;
        let picked = resolve(body, edges)?;
        let next = crate::blend::unfinished_chain(body, edges, &picked.edges, &[])?;
        let corners = corner_vertices(body, setbacks.iter().map(|(p, _)| *p))?;
        let distances: Vec<f64> = setbacks.iter().map(|(_, d)| *d).collect();
        let opts = BlendOptions { setbacks: setbacks_of(body, &picked.ids, &corners, &distances)?, turn: TurnChoice::Mitre, ..BlendOptions::default() };
        Ok((asks(kind, &picked.ids, sizes), opts, next))
    }

    pub(super) fn blend_setback(body: &Body, edges: &[Vec3], sizes: &[f64], setbacks: &[(Vec3, f64)]) -> Result<Body> {
        let what = "fillet with corner setbacks";
        let (asks, opts, next) = setback_plan(body, what, Kind::Round(FilletTurn::Mitre), edges, sizes, setbacks)?;
        let brep = body.scx()?;
        let done = crate::scx::with_cx(|cx| scx_blend::blend_with(brep, &asks, &opts, cx))
            .map_err(|e| setback_too_short(brep, what, &opts, &e).or_else(|| setback_too_long(brep, what, &e)).unwrap_or_else(|| refusal(what, false, &e)))
            .map_err(|e| crate::blend::with_continuation(e, next))?;
        if done.made.is_empty() {
            return Err(KernelError::Failed(format!("scx made no change: the {what} built no face")));
        }
        held_result(body, done.done.body, &done.done.changes)
    }

    /// A setback too short for its corner's fill, naming the least that builds: scx's scale of
    /// the asked setbacks at which the fill certifies, times the setback asked there.
    fn setback_too_short(brep: &scx_brep::Brep, what: &str, opts: &BlendOptions, e: &InsertError) -> Option<KernelError> {
        let InsertError::Fill { vertex, cause: scx_blend::FillError::SetbackTooShort { builds: Some(k), .. }, .. } = e else {
            return None;
        };
        let asked = opts.setbacks.iter().filter(|s| s.vertex == Some(*vertex)).map(|s| s.distance.mm()).fold(0.0, f64::max);
        let least = k * asked;
        if !(least.is_finite() && least > 0.0) {
            return None;
        }
        let at = brep.vertex(*vertex).map(|v| v3(v.point())).map(|p| format!(" at ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)).unwrap_or_default();
        Some(KernelError::Invalid(format!(
            "the setback{at} of the {what} is too short for its corner's fill; {}{} mm",
            crate::blend::SETBACK_AT_LEAST,
            crate::blend::trimmed_mm(least)
        )))
    }

    /// A setback longer than the room along its edge (scx's `SetbackError::TooLong`): too large,
    /// naming the most that fits.
    fn setback_too_long(brep: &scx_brep::Brep, what: &str, e: &InsertError) -> Option<KernelError> {
        let InsertError::Fill {
            vertex,
            cause: scx_blend::FillError::Hole(scx_blend::HoleError::Setback(scx_blend::SetbackError::TooLong { largest, .. })),
            ..
        } = e
        else {
            return None;
        };
        let at = brep.vertex(*vertex).map(|v| v3(v.point())).map(|p| format!(" at ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)).unwrap_or_default();
        Some(KernelError::TooLarge(format!(
            "the setback{at} of the {what} reaches past the room along its edge: at most {} mm fits",
            crate::blend::trimmed_mm(largest.mm())
        )))
    }

    /// [`blend_setback`] with the set-back corners left open (`super::OpenCorners`).
    pub(super) fn blend_setback_open(body: &Body, kind: Kind, edges: &[Vec3], sizes: &[f64], setbacks: &[(Vec3, f64)]) -> Result<super::OpenCorners> {
        let what = "fillet with open setback corners";
        let (asks, opts, next) = setback_plan(body, what, kind, edges, sizes, setbacks)?;
        let brep = body.scx()?;
        let open = crate::scx::with_cx(|cx| scx_blend::blend_open(brep, &asks, &opts, cx))
            .map_err(|e| match e {
                scx_blend::OpenError::Blend(e) => refusal(what, false, &e),
                e => KernelError::Failed(format!("scx refuses the {what}: {e:?}")),
            })
            .map_err(|e| crate::blend::with_continuation(e, next))?;
        let sheet = held_result(body, open.done.body, &open.done.changes)?;
        let holes = {
            let ids = sheet.scx_held()?.ids();
            open.holes
                .iter()
                .map(|hole| {
                    hole.edges
                        .iter()
                        .map(|h| {
                            ids.edge_index(h.edge).map(|e| (e, h.forward)).ok_or_else(|| KernelError::Failed(format!("{what}: an edge round a hole is not in the sheet")))
                        })
                        .collect::<Result<Vec<_>>>()
                })
                .collect::<Result<Vec<_>>>()?
        };
        Ok(super::OpenCorners { sheet, holes })
    }

    pub(super) fn sides(body: &Body, edges: &[Vec3], d1: f64, side: crate::ChamferSide, flip: bool) -> Result<Body> {
        sides_along(body, edges, d1, side, Vec3::new(0.0, 0.0, if flip { -1.0 } else { 1.0 }))
    }

    pub(super) fn face_along(body: &Body, edge: EdgeId, dir: Vec3) -> Result<FaceId> {
        let brep = body.scx()?;
        let pair = crate::scx::with_cx(|cx| {
            let mut budget = cx.budget();
            scx_blend::edge_faces_along(brep, edge, scx_num::vector3d::Vec3::new(dir.x, dir.y, dir.z), &mut budget, cx.stop)
        })
        .map_err(|e| KernelError::Failed(format!("the faces of a chamfer's edge: {e}")))?;
        Ok(if pair[1].1 > pair[0].1 + scx_blend::SIDES_LEAN_APART { pair[1].0 } else { pair[0].0 })
    }

    pub(super) fn sides_along(body: &Body, edges: &[Vec3], d1: f64, side: crate::ChamferSide, first: Vec3) -> Result<Body> {
        body.require_brep("chamfer")?;
        sizes_ok("chamfer", &vec![d1; edges.len()])?;
        let picked = resolve(body, edges)?;
        let next = crate::blend::unfinished_chain(body, edges, &picked.edges, &[])?;
        let mut asks: Vec<BlendAsk> = Vec::new();
        let mut seen: Vec<EdgeId> = Vec::new();
        for &e in &picked.ids {
            if seen.contains(&e) {
                continue;
            }
            seen.push(e);
            let along = face_along(body, e, first)?;
            let chamfer = match side {
                crate::ChamferSide::Distance(d2) => Chamfer::Distances { first: Length::from_mm(d1), second: Length::from_mm(d2), along },
                crate::ChamferSide::Angle(angle) => Chamfer::DistanceAngle { distance: Length::from_mm(d1), angle, along },
            };
            asks.push(BlendAsk { edges: vec![e], size: Size::Chamfer(chamfer), section: Section::Chord });
        }
        run(body, "chamfer", true, &asks, &BlendOptions::default()).map(|(out, _)| out).map_err(|e| crate::blend::with_continuation(e, next))
    }

    pub(super) fn two_distances(body: &Body, edges: &[Vec3], distances: [f64; 2], flip: bool) -> Result<Body> {
        let what = "two-distance fillet";
        body.require_brep(what)?;
        sizes_ok(what, &distances)?;
        let picked = resolve(body, edges)?;
        let brep = body.scx()?;
        let asks = crate::scx::with_cx(|cx| {
            let mut budget = cx.budget();
            scx_blend::two_distance_conic(brep, &picked.ids, distances.map(Length::from_mm), flip, &mut budget, cx.stop)
        })
        .map_err(|e| KernelError::Invalid(format!("the {what}: {e}")))?;
        let opts = BlendOptions { turn: TurnChoice::Mitre, ..BlendOptions::default() };
        run(body, what, false, &asks, &opts).map(|(out, _)| out)
    }

    /// The radius law of `spline` on `edge`, running from its end nearest `start`.
    fn law(body: &Body, edge: EdgeId, start: Vec3, spline: &RadiusSpline) -> Result<EdgeLaw> {
        let brep = body.scx()?;
        let ends = brep.edge(edge).ok_or_else(|| KernelError::Failed("variable fillet: the edge is not in the body".into()))?.ends();
        let far = |v: VertexId| brep.vertex(v).map_or(f64::INFINITY, |x| dist(v3(x.point()), start));
        let from = if far(ends[0]) <= far(ends[1]) { ends[0] } else { ends[1] };
        let values: Vec<Length> = spline.radii.iter().map(|&r| Length::from_mm(r)).collect();
        EdgeLaw::bspline(Measure::Radius, LawRound::RollingBall, spline.degree, &spline.knots, &values, from)
            .map_err(|e| KernelError::Invalid(format!("variable fillet: the radius law: {e}")))
    }

    fn one_law(body: &Body, e: EdgeId, start: Vec3, spline: &RadiusSpline) -> Result<Body> {
        let law = law(body, e, start, spline)?;
        let asks = [BlendAsk { edges: vec![e], size: Size::law(law), section: Section::Circle }];
        run(body, "variable fillet", false, &asks, &BlendOptions::default()).map(|(out, _)| out)
    }

    pub(super) fn variable(body: &Body, edge_at: Vec3, start: Vec3, spline: &RadiusSpline) -> Result<Body> {
        body.require_brep("fillet")?;
        if !start.is_finite() {
            return Err(KernelError::Invalid("the start point must be finite".into()));
        }
        let picked = resolve(body, &[edge_at])?;
        let next = crate::blend::unfinished_chain(body, &[edge_at], &picked.edges, &[])?;
        let [e] = picked.ids[..] else { return Err(KernelError::Invalid("one edge".into())) };
        one_law(body, e, start, spline).map_err(|err| crate::blend::with_continuation(err, next))
    }

    pub(super) fn variable_chain(body: &Body, edges: &[Vec3], start: Vec3, spline: &RadiusSpline) -> Result<Body> {
        body.require_brep("fillet")?;
        if !start.is_finite() {
            return Err(KernelError::Invalid("the start point must be finite".into()));
        }
        let picked = resolve(body, edges)?;
        let mut once = picked.ids.clone();
        once.sort();
        once.dedup();
        match once[..] {
            [e] => one_law(body, e, start, spline),
            _ => chain_law(body, &once, start, spline),
        }
    }

    /// One radius law along the tangent chain `edges`, from its end nearest `start` to the
    /// other (`scx_blend::blend` with the whole chain in one ask): each edge takes its share.
    fn chain_law(body: &Body, edges: &[EdgeId], start: Vec3, spline: &RadiusSpline) -> Result<Body> {
        let brep = body.scx()?;
        // The chain's ends: the vertices only one of its edges has.
        let mut uses: Vec<(VertexId, usize)> = Vec::new();
        for &e in edges {
            let ends = brep.edge(e).ok_or_else(|| KernelError::Failed("variable fillet: an edge is not in the body".into()))?.ends();
            for v in ends {
                match uses.iter_mut().find(|(w, _)| *w == v) {
                    Some((_, n)) => *n += 1,
                    None => uses.push((v, 1)),
                }
            }
        }
        let far = |v: VertexId| brep.vertex(v).map_or(f64::INFINITY, |x| dist(v3(x.point()), start));
        let from = uses
            .iter()
            .filter(|(_, n)| *n == 1)
            .map(|(v, _)| *v)
            .min_by(|a, b| far(*a).total_cmp(&far(*b)))
            .ok_or_else(|| KernelError::Invalid("variable fillet: a radius law runs along an open chain of edges, from one end to the other".into()))?;
        let values: Vec<Length> = spline.radii.iter().map(|&r| Length::from_mm(r)).collect();
        let law = EdgeLaw::bspline(Measure::Radius, LawRound::RollingBall, spline.degree, &spline.knots, &values, from)
            .map_err(|e| KernelError::Invalid(format!("variable fillet: the radius law: {e}")))?;
        // The edges in order along the chain from `from`; any left over are scx's to refuse.
        let mut chain: Vec<EdgeId> = Vec::with_capacity(edges.len());
        let mut at = from;
        while let Some(&(e, [a, b])) = edges
            .iter()
            .filter(|e| !chain.contains(e))
            .filter_map(|&e| brep.edge(e).map(|x| (e, x.ends())))
            .collect::<Vec<_>>()
            .iter()
            .find(|(_, [a, b])| *a == at || *b == at)
        {
            chain.push(e);
            at = if a == at { b } else { a };
        }
        chain.extend(edges.iter().filter(|e| !chain.contains(e)).copied().collect::<Vec<_>>());
        let asks = [BlendAsk { edges: chain, size: Size::law(law), section: Section::Circle }];
        run(body, "variable fillet", false, &asks, &BlendOptions::default()).map(|(out, _)| out)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use solidcraft_values::Vec3;

    use super::*;
    use crate::history::{Change, FaceOrigin};
    use crate::{box_solid, measure};

    const QUARTER: f64 = 1.0 - std::f64::consts::FRAC_PI_4;

    fn cube() -> Body {
        box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 20.0)).unwrap()
    }

    fn volume(b: &Body) -> f64 {
        measure(b).unwrap().volume
    }

    fn near(got: f64, want: f64) -> bool {
        (got - want).abs() <= 5e-6 * want.abs()
    }

    fn edge_at(b: &Body, p: Vec3) -> usize {
        b.nearest_edge(p, 1e-3).unwrap().unwrap().0
    }

    #[test]
    fn a_round_loses_its_corner_and_its_face_comes_from_the_edge() {
        let b = cube();
        let at = Vec3::new(10.0, 20.0, 20.0);
        let r = imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[at], &[2.0]).unwrap();
        assert!(near(volume(&r), 8000.0 - QUARTER * 4.0 * 20.0), "{}", volume(&r));
        assert_eq!(r.face_count(), 7);
        let h = r.history().expect("a history");
        let blends: Vec<_> = h.faces.iter().filter(|f| f.change == Change::Generated).collect();
        assert_eq!(blends.len(), 1);
        assert_eq!(blends[0].origins, vec![FaceOrigin::Edge { operand: 0, edge: edge_at(&b, at) }]);
    }

    #[test]
    fn a_pick_at_a_vertex_takes_an_edge_and_a_far_pick_none() {
        let b = cube();
        assert!(imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(20.0, 20.0, 20.0)], &[1.0]).is_ok());
        assert!(imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(60.0, 60.0, 60.0)], &[1.0]).is_err());
    }

    #[test]
    fn a_pick_where_a_seam_meets_a_rim_takes_the_rim() {
        let c = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        for k in 0..8 {
            let a = k as f64 * std::f64::consts::FRAC_PI_4;
            let picked = imp::resolve(&c, &[Vec3::new(8.0 * a.cos(), 8.0 * a.sin(), 10.0)]).unwrap();
            let [_, _, z] = picked.points[0];
            assert!((z - 10.0).abs() < 1e-9, "the pick at {a} took an edge through z = {z}");
        }
    }

    #[test]
    fn each_edge_takes_its_own_size() {
        let b = cube();
        let picks = [Vec3::new(10.0, 20.0, 20.0), Vec3::new(10.0, 0.0, 20.0)];
        let r = imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &picks, &[2.0, 3.0]).unwrap();
        assert!(near(volume(&r), 8000.0 - QUARTER * 13.0 * 20.0), "{}", volume(&r));
        let c = imp::blend(&b, "chamfer", Kind::Chamfer, &picks, &[2.0, 3.0]).unwrap();
        assert!(near(volume(&c), 8000.0 - 0.5 * 13.0 * 20.0), "{}", volume(&c));
        assert_eq!(c.history().map(|h| h.faces.iter().filter(|f| matches!(f.origins[..], [FaceOrigin::Edge { .. }])).count()), Some(2));
    }

    /// A chamfer 5 back along the top and 2 down the side of the cube's edge y = 20, z = 20 (or
    /// 2 along the top and 5 down with `flip`): a 5 x 2 / 2 triangle along the 20 mm edge, its
    /// face coming from the edge.
    #[test]
    fn a_chamfer_takes_its_two_setbacks() {
        let b = cube();
        let at = Vec3::new(10.0, 20.0, 20.0);
        for flip in [false, true] {
            let r = imp::sides(&b, &[at], 5.0, crate::ChamferSide::Distance(2.0), flip).unwrap();
            assert!(near(volume(&r), 8000.0 - 100.0), "{}", volume(&r));
            let top = if flip { 18.0 } else { 15.0 };
            assert!(
                r.edges(0.01).unwrap().iter().any(|e| e.points.iter().all(|p| (p.y - top).abs() < 1e-6 && (p.z - 20.0).abs() < 1e-6)),
                "flip {flip}"
            );
            let h = r.history().unwrap();
            assert!(h.faces.iter().any(|f| f.origins == [FaceOrigin::Edge { operand: 0, edge: edge_at(&b, at) }]));
        }
        let r = imp::sides(&b, &[at], 5.0, crate::ChamferSide::Angle(45f64.to_radians()), false).unwrap();
        assert!(near(volume(&r), 8000.0 - 12.5 * 20.0), "{}", volume(&r));
    }

    #[test]
    fn bad_sizes_and_picks_are_refused() {
        let b = cube();
        assert!(imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(10.0, 20.0, 20.0)], &[f64::NAN]).is_err());
        assert!(imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(f64::NAN, 20.0, 20.0)], &[1.0]).is_err());
        assert!(imp::blend(&b, "fillet", Kind::Round(FilletTurn::Mitre), &[], &[]).is_err());
    }

    /// The distance from `p` to edge `e` of `b`, on its exact curve.
    fn exact_distance(b: &Body, e: usize, p: Vec3) -> f64 {
        let brep = b.scx().unwrap();
        let id = b.edge_id(e).unwrap();
        crate::scx::with_cx(|cx| {
            let mut budget = cx.budget();
            scx_bodyq::edge_distance(brep, id, crate::blend::to_point(p), &mut budget, cx.stop).unwrap().mm()
        })
    }

    /// A ball's rim on a block's back face, tangent to the back face's bottom edge at (2.5, 22.5, 0).
    /// Near there the two are closer than a mesh's chord, which can't tell them apart.
    #[test]
    fn a_pick_on_a_rim_tangent_to_a_straight_edge_takes_the_rim() {
        let block = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 22.5, 17.5)).unwrap();
        let ball = crate::sphere(Vec3::new(2.5, 22.5, 5.0), 5.0).unwrap();
        let b = crate::boolean(&block, &ball, crate::BoolOp::Cut).unwrap().unwrap();
        let on_rim = |[x, y, z]: [f64; 3]| (y - 22.5).abs() < 1e-6 && ((x - 2.5).hypot(z - 5.0) - 5.0).abs() < 1e-3;
        for degrees in [2.0f64, 5.0, 10.0, 20.0, 45.0] {
            let a = degrees.to_radians();
            let pick = Vec3::new(2.5 + 5.0 * a.sin(), 22.5, 5.0 - 5.0 * a.cos());
            let picked = imp::resolve(&b, &[pick]).unwrap();
            assert!(on_rim(picked.points[0]), "{degrees} degrees from the tangent point: took the edge through {:?}", picked.points[0]);
            let beside = imp::resolve(&b, &[Vec3::new(pick.x, 22.5, 0.0)]).unwrap();
            assert!(beside.points[0][2].abs() < 1e-9, "the straight edge under it: took the edge through {:?}", beside.points[0]);
        }
    }

    #[test]
    fn a_pick_where_a_bosss_seam_meets_its_base_takes_the_base_circle() {
        // A boss joined onto a block, as the ladder's running part has (07-fillets/017 picks
        // its base circle where the seam starts): its side lies on both sides of its seam.
        let block = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 30.0, 20.0)).unwrap();
        let boss = crate::cylinder(Vec3::new(15.0, 15.0, 20.0), Vec3::new(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let b = crate::boolean(&block, &boss, crate::BoolOp::Union).unwrap().unwrap();
        let rec = crate::blend::Faces::of(&b).unwrap();
        let seams: Vec<usize> = (0..rec.edge_count())
            .filter(|&e| rec.faces_of(e).len() == 1 && rec.brep().edge(rec.edge_id(e).unwrap()).unwrap().fins().count() == 2)
            .collect();
        assert_eq!(seams.len(), 1, "the boss's side meets itself along its seam");
        for &i in &seams {
            // Its end on the base circle, where a pick takes the circle.
            let (a, z) = rec.ends(i).unwrap();
            let foot = if (a.z - 20.0).abs() < 1e-6 { a } else { z };
            assert!((foot.z - 20.0).abs() < 1e-6, "{a:?} {z:?}");
            let picked = imp::resolve(&b, &[foot]).unwrap();
            let [_, _, z] = picked.points[0];
            assert!((z - 20.0).abs() < 1e-9, "the pick at {foot:?} took an edge through z = {z}");
        }
    }

    /// The reporter's case of #12128: a chamfer wider than the rounds at the corners of a block's
    /// top edge is refused, naming the largest distance that fits (the rounds' radius), in a
    /// chamfer's words: no rolling ball, which a chamfer has not.
    #[test]
    fn a_chamfer_too_wide_for_the_rounded_corners_is_refused_in_its_own_words() {
        let block = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(60.0, 30.0, 10.0)).unwrap();
        let uprights = [Vec3::new(0.0, 0.0, 5.0), Vec3::new(60.0, 0.0, 5.0), Vec3::new(60.0, 30.0, 5.0), Vec3::new(0.0, 30.0, 5.0)];
        let rounded = crate::fillet(&block, &uprights, 2.5).unwrap();
        let c = 2.5 - 2.5 * std::f64::consts::FRAC_1_SQRT_2;
        let top = [
            Vec3::new(30.0, 0.0, 10.0),
            Vec3::new(60.0, 15.0, 10.0),
            Vec3::new(30.0, 30.0, 10.0),
            Vec3::new(0.0, 15.0, 10.0),
            Vec3::new(c, c, 10.0),
            Vec3::new(60.0 - c, c, 10.0),
            Vec3::new(60.0 - c, 30.0 - c, 10.0),
            Vec3::new(c, 30.0 - c, 10.0),
        ];
        assert!(imp::blend(&rounded, "chamfer", Kind::Chamfer, &top, &[2.0; 8]).is_ok(), "a 2 mm chamfer fits the 2.5 mm rounds");
        let e = imp::blend(&rounded, "chamfer", Kind::Chamfer, &top, &[3.0; 8]).unwrap_err();
        let KernelError::TooLarge(text) = &e else { panic!("{e:?}") };
        assert!(text.contains("the largest distance that fits is "), "{text}");
        let fit = crate::named_fit(text).unwrap();
        assert!(fit > 2.0 && fit <= 2.5 + 1e-6, "{text}");
        assert!(!text.contains("ball") && !text.contains("roll"), "{text}");
    }

    /// #16404: a 35 mm boss on a 50 mm base, 7.5 mm off its centre, so the boss's base circle
    /// touches the base's rim at (0, -25, 15) and the top face between them narrows to a point
    /// there. A round of the boss's base circle is refused at any radius; with the boss 1 mm
    /// clear of the rim it is too large, with the largest radius that fits.
    #[test]
    #[ignore = "scx gap: ScxRefuses — scx_blend does not build the concave chain's overflow (blend_unrolled, row BL16) for the boss 1 mm clear of the rim, so it names no largest radius"]
    fn a_round_beside_a_face_that_narrows_to_a_point_is_refused() {
        let on_base = |offset: f64| {
            let base = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), 25.0, 15.0).unwrap();
            let boss = crate::cylinder(Vec3::new(0.0, -offset, 15.0), Vec3::new(0.0, 0.0, 1.0), 17.5, 25.0).unwrap();
            crate::boolean(&base, &boss, crate::BoolOp::Union).unwrap().unwrap()
        };
        let touching = on_base(7.5);
        let joint = Vec3::new(17.5, -7.5, 15.0);
        for radius in [2.0, 0.5] {
            assert!(imp::blend(&touching, "fillet", Kind::Round(FilletTurn::Mitre), &[joint], &[radius]).is_err(), "r{radius}");
        }
        let clear = on_base(6.5);
        let e = imp::blend(&clear, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(17.5, -6.5, 15.0)], &[2.0]).unwrap_err();
        let KernelError::TooLarge(text) = &e else { panic!("{e:?}") };
        let fit = crate::named_fit(text).unwrap();
        assert!(fit > 0.9 && fit < 1.0, "{text}");
    }

    /// A fixed-angle chamfer too wide for the strip's top face is refused as too large; given
    /// by angle it names the largest first distance that fits.
    #[test]
    fn a_distance_angle_refusal_names_the_largest_first_distance() {
        let body = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 0.6, 10.0)).unwrap();
        let picks = [Vec3::new(15.0, 0.0, 10.0), Vec3::new(15.0, 0.6, 10.0)];
        let angle = 80.0_f64.to_radians();
        for second in [crate::ChamferSide::Angle(angle), crate::ChamferSide::Distance(angle.tan())] {
            let e = imp::sides(&body, &picks, 1.0, second, false).unwrap_err();
            let KernelError::TooLarge(text) = e else { panic!("{e:?}") };
            if let crate::ChamferSide::Angle(_) = second {
                let named = crate::named_fit(&text).unwrap();
                assert!(named > 0.29 && named <= 0.3, "{text}");
            }
        }
    }

    #[test]
    fn a_linear_radius_runs_from_the_start_end() {
        // 3 at x = 0 to 1 at x = 20: the balls' union, a cone, takes 18.5377834, from either end
        // given as the start with the law reversed.
        let b = cube();
        let at = Vec3::new(10.0, 20.0, 20.0);
        let law = RadiusSpline { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], radii: vec![3.0, 1.0] };
        let r = imp::variable(&b, at, Vec3::new(0.0, 20.0, 20.0), &law).unwrap();
        let want = 8000.0 - 18.5377834;
        assert!((volume(&r) - want).abs() < 0.01, "{}", volume(&r));
        let back = imp::variable(&b, at, Vec3::new(20.0, 20.0, 20.0), &law.reversed()).unwrap();
        assert!((volume(&back) - volume(&r)).abs() < 1e-6 * 8000.0);
    }

    /// #18204: a round beside a 0.8 mm chamfer on the neighbouring top edge, with a radius a hair
    /// over the chamfer's size, is built and valid, like the radii just under and over that band.
    #[test]
    fn a_round_a_hair_larger_than_the_chamfer_beside_it_is_built() {
        let b = box_solid(Vec3::new(0.0, -4.15, 0.0), Vec3::new(33.0, 4.15, 9.7)).unwrap();
        let c = imp::blend(&b, "chamfer", Kind::Chamfer, &[Vec3::new(33.0, 0.0, 9.7)], &[0.8]).unwrap();
        for g in [1.3e-5, 1.5e-5, 1.8e-5, 2.0e-5, 2.5e-5, 3.0e-5] {
            let r = match imp::blend(&c, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(16.5, 4.15, 9.7)], &[0.8 + g]) {
                Ok(r) => r,
                Err(e) => panic!("g {g}: {e}"),
            };
            assert_eq!(r.face_count(), 8, "g {g}");
            assert!(r.validity().is_empty(), "g {g}: {:?}", r.validity());
        }
    }

    /// A chamfer of a cylinder's top rim is valid, saved and reopened, and moved.
    #[test]
    fn a_rim_chamfer_is_valid_saved_and_moved() {
        let c = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), 10.0, 20.0).unwrap();
        let r = imp::blend(&c, "chamfer", Kind::Chamfer, &[Vec3::new(10.0, 0.0, 20.0)], &[2.0]).unwrap();
        assert!(r.validity().is_empty(), "{:?}", r.validity());
        let saved = crate::decode_native_body(&crate::encode_native_body(&r).unwrap()).unwrap();
        assert!(saved.validity().is_empty(), "{:?}", saved.validity());
        let moved =
            crate::transform_matrix(&saved, [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [5.0, 0.0, 0.0, 1.0]]).unwrap();
        assert!(moved.validity().is_empty(), "{:?}", moved.validity());
    }

    #[test]
    fn a_radius_law_down_to_zero_is_refused() {
        let b = cube();
        // A radius law down to zero inside the edge would pinch the round to a point.
        let pinch = RadiusSpline { degree: 1, knots: vec![0.0, 0.0, 0.5, 1.0, 1.0], radii: vec![4.0, 0.0, 4.0] };
        assert!(imp::variable(&b, Vec3::new(10.0, 20.0, 20.0), Vec3::new(0.0, 20.0, 20.0), &pinch).is_err());
    }

    /// A convex and a concave round that meet at a vertex of four edges: the slab [0, 10] x
    /// [-10, 10] x [-10, 0] with the riser [-5, 10] x [0, 10] x [0, 10] on it. Each round alone
    /// builds; together scx builds them or refuses them (SMLib could not build them at all).
    #[test]
    fn a_convex_and_a_concave_round_at_a_vertex_of_four_edges_build_alone() {
        let slab = box_solid(Vec3::new(0.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 0.0)).unwrap();
        let riser = box_solid(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0)).unwrap();
        let b = crate::boolean(&slab, &riser, crate::BoolOp::Union).unwrap().unwrap();
        let picks = [Vec3::new(0.0, -5.0, 0.0), Vec3::new(5.0, 0.0, 0.0)];
        for p in picks {
            let alone = fillet(&b, &[p], 1.0, FilletTurn::Mitre).unwrap();
            assert!(volume(&alone) != volume(&b), "{p:?}");
        }
        match fillet(&b, &picks, 1.0, FilletTurn::Mitre) {
            Ok(both) => assert!(both.validity().is_empty(), "{:?}", both.validity()),
            Err(e) => assert!(!e.to_string().is_empty()),
        }
    }

    /// A smooth edge (a round's seam with the face it runs into) has nothing to round: refused,
    /// saying so. An edge that runs on tangentially into one left out builds, and with its
    /// tangent chain too; a vertical edge run on up a top round's end arc builds.
    #[test]
    fn smooth_edges_are_refused_and_tangent_runs_build() {
        let b = cube();
        let rounded = fillet(&b, &[Vec3::new(10.0, 20.0, 20.0)], 3.0, FilletTurn::Mitre).unwrap();
        let seam = imp::blend(&rounded, "fillet", Kind::Round(FilletTurn::Mitre), &[Vec3::new(10.0, 17.0, 20.0)], &[1.0]).unwrap_err().to_string();
        assert!(seam.contains("is smooth: its faces meet tangentially, so there is nothing to round"), "{seam}");
        // The end face's top edge runs on into the round's end arc: its r1 round goes on along
        // y through the r3 round until that drops below it (the rig case's closed form).
        let top = Vec3::new(0.0, 8.0, 20.0);
        let alone = fillet(&rounded, &[top], 1.0, FilletTurn::Mitre).unwrap();
        assert!((volume(&alone) - 7957.505202).abs() < 1e-3, "{}", volume(&alone));
        let chain = crate::tangent_chain(&rounded, &[top]).unwrap();
        assert!(chain.len() > 1, "{chain:?}");
        let whole = fillet(&rounded, &chain, 1.0, FilletTurn::Mitre).unwrap();
        assert!(volume(&whole) < volume(&rounded));

        let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(60.0, 40.0, 20.0)).unwrap();
        let b = fillet(&b, &[Vec3::new(30.0, 40.0, 20.0)], 5.0, FilletTurn::Mitre).unwrap();
        let b = fillet(&b, &[Vec3::new(60.0, 20.0, 20.0)], 3.0, FilletTurn::Mitre).unwrap();
        let vertical = Vec3::new(60.0, 40.0, 8.0);
        let chain = crate::tangent_chain(&b, &[vertical]).unwrap();
        assert!(chain.len() > 1, "{chain:?}");
        let run_on = fillet(&b, &[vertical], 2.0, FilletTurn::Mitre).unwrap();
        assert!(volume(&run_on) < volume(&b));
    }

    /// Issue #22190: a 3x45 deg profile chamfer meeting an obliquely sloped outer wall joined
    /// with a rectangular boss flush under the bottom flat, then R1 filleted on the chamfer's end
    /// edges. At the sloped corner the top-face rail end projects cot(theta) = 61/13 past the
    /// chamfer vertex, farther than the chamfer's 4.24 mm span.
    #[test]
    fn oblique_chamfer_end_fillet_after_joined_boss_succeeds() {
        use crate::BoolOp;
        use solidcraft_values::{Loop2, Plane, Region2, Vec2};

        let make_bar = |len: f64| -> Body {
            let pts = [Vec2::new(-24.0, 40.0), Vec2::new(0.0, 3.0), Vec2::new(3.0, 0.0), Vec2::new(45.0, 0.0), Vec2::new(45.0, 40.0)];
            crate::extrude(&Plane::XY, &[Region2 { outer: Loop2::polygon(&pts), holes: vec![] }], 0.0, len).unwrap().remove(0)
        };
        let make_boss = |y_top: f64, bevel45: bool, len: f64| -> Body {
            let h = 1.5;
            let pts = if bevel45 {
                [Vec2::new(3.0, y_top), Vec2::new(3.0 + h, y_top - h), Vec2::new(11.6, y_top - h), Vec2::new(11.6, y_top)]
            } else {
                [Vec2::new(3.0, y_top), Vec2::new(3.0, y_top - h), Vec2::new(11.6, y_top - h), Vec2::new(11.6, y_top)]
            };
            crate::extrude(&Plane::XY, &[Region2 { outer: Loop2::polygon(&pts), holes: vec![] }], 0.0, len).unwrap().remove(0)
        };
        // Cross-section area of bar + boss: 2239.5 + 12.9 = 2252.4. One R1 end fillet along the
        // 3 sqrt(2) chamfer removes 3 sqrt(2) (1 - pi/4) + (61/13 - 1) (5/6 - pi/4).
        let one_end_removal = 3.0 * 2.0_f64.sqrt() * QUARTER + (48.0 / 13.0) * (5.0 / 6.0 - std::f64::consts::FRAC_PI_4);

        let joined_50 = crate::boolean(&make_bar(50.0), &make_boss(0.0, false, 50.0), BoolOp::Union).unwrap().unwrap();
        let r50 = fillet(&joined_50, &[Vec3::new(1.5, 1.5, 50.0)], 1.0, FilletTurn::Mitre).unwrap();
        assert!(r50.validity().is_empty(), "{:?}", r50.validity());
        let want_50 = 2252.4 * 50.0 - one_end_removal;
        assert!((volume(&r50) - want_50).abs() < 1e-3, "got {}, want {want_50}", volume(&r50));

        let joined_300 = crate::boolean(&make_bar(300.0), &make_boss(0.0, false, 300.0), BoolOp::Union).unwrap().unwrap();
        let r300 = fillet(&joined_300, &[Vec3::new(1.5, 1.5, 300.0), Vec3::new(1.5, 1.5, 0.0)], 1.0, FilletTurn::Mitre).unwrap();
        assert!(r300.validity().is_empty(), "{:?}", r300.validity());
        let want_300 = 2252.4 * 300.0 - 2.0 * one_end_removal;
        assert!((volume(&r300) - want_300).abs() < 1e-2, "got {}, want {want_300}", volume(&r300));

        let joined_bevel = crate::boolean(&make_bar(50.0), &make_boss(-5e-7, true, 50.0), BoolOp::Union).unwrap().unwrap();
        let seed = Vec3::new(1.5, 1.5, 50.0);
        let single = fillet(&joined_bevel, &[seed], 1.0, FilletTurn::Mitre).unwrap();
        assert!(single.validity().is_empty(), "{:?}", single.validity());
        assert!(volume(&single) < volume(&joined_bevel));
        // scx merges the chamfer and the boss's bevel (coplanar, 5e-7 apart, inside the 1e-5
        // resolution) into one face, so the end edge is one edge and its chain is the seed alone.
        assert_eq!(joined_bevel.face_count(), 9);
        let chain = crate::tangent_chain(&joined_bevel, &[seed]).unwrap();
        assert_eq!(chain.len(), 1, "{chain:?}");
        let chained = fillet(&joined_bevel, &chain, 1.0, FilletTurn::Mitre).unwrap();
        assert!(chained.validity().is_empty(), "{:?}", chained.validity());
        assert!(volume(&chained) < volume(&joined_bevel));
    }

    /// A plate with a shallow bottom pocket whose straight side edges are clipped symmetrically
    /// by through-bores: a 0.5 mm chamfer on the clipped pocket edge runs over the bore's wall
    /// and is the same on both sides.
    #[test]
    #[ignore = "scx gap: ScxRefuses — scx_blend does not build the chamfer's overflow over the bore's wall (blend_unrolled, row BL16: the face is not a plane)"]
    fn a_pocket_edge_clipped_by_symmetric_through_bores_chamfers_both_sides() {
        let plate = box_solid(Vec3::new(-100.0, -40.0, 0.0), Vec3::new(100.0, 40.0, 12.0)).unwrap();
        let pocket = box_solid(Vec3::new(-60.0, -20.0, -1.0), Vec3::new(60.0, 20.0, 4.0)).unwrap();
        let body = crate::boolean(&plate, &pocket, crate::BoolOp::Cut).unwrap().unwrap();
        let bore_neg = crate::cylinder(Vec3::new(-68.0, -18.0, -1.0), Vec3::new(0.0, 0.0, 1.0), 10.0, 14.0).unwrap();
        let body = crate::boolean(&body, &bore_neg, crate::BoolOp::Cut).unwrap().unwrap();
        let bore_pos = crate::cylinder(Vec3::new(68.0, -18.0, -1.0), Vec3::new(0.0, 0.0, 1.0), 10.0, 14.0).unwrap();
        let body = crate::boolean(&body, &bore_pos, crate::BoolOp::Cut).unwrap().unwrap();
        let before = volume(&body);
        let (neg_pick, pos_pick) = (Vec3::new(-60.0, 4.0, 0.0), Vec3::new(60.0, 4.0, 0.0));
        let neg = chamfer(&body, &[neg_pick], 0.5).unwrap();
        let pos = chamfer(&body, &[pos_pick], 0.5).unwrap();
        let both = chamfer(&body, &[neg_pick, pos_pick], 0.5).unwrap();
        for (label, out) in [("neg", &neg), ("pos", &pos), ("both", &both)] {
            assert!(out.validity().is_empty(), "{label}: {:?}", out.validity());
        }
        let (removed_neg, removed_pos, removed_both) = (before - volume(&neg), before - volume(&pos), before - volume(&both));
        assert!(removed_neg > 3.5 && removed_neg < 4.5, "removed_neg={removed_neg}");
        assert!((removed_neg - removed_pos).abs() < 1e-4, "neg={removed_neg}, pos={removed_pos}");
        assert!((removed_both - 2.0 * removed_neg).abs() < 1e-3, "both={removed_both}, 2*neg={}", 2.0 * removed_neg);
    }

    /// The plate of #24999 in z 0..1, 1000 x 200: its outline the closed fit spline through 8
    /// points, hollowed to a closed cavity 0.24 inside; and the outline's area and length (Green's
    /// theorem and the speed, by 5-point Gauss-Legendre on 200 steps of each piece).
    fn hollowed_fit_point_plate() -> (Body, f64, f64) {
        use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};
        let fit =
            [[500.0, 0.0], [379.0, 75.7], [0.0, 90.0], [-379.0, 75.7], [-500.0, 0.0], [-329.0, -65.7], [0.0, -110.0], [329.0, -65.7], [500.0, 0.0]];
        let fit: Vec<Vec2> = fit.iter().map(|&[x, y]| Vec2::new(x, y)).collect();
        let pieces = crate::route::curves::fit_beziers(&fit, true).unwrap();
        const X: [f64; 5] = [0.0, -0.538_469_310_105_683_1, 0.538_469_310_105_683_1, -0.906_179_845_938_664, 0.906_179_845_938_664];
        const W: [f64; 5] =
            [0.568_888_888_888_888_9, 0.478_628_670_499_366_5, 0.478_628_670_499_366_5, 0.236_926_885_056_189_1, 0.236_926_885_056_189_1];
        let (mut area, mut length) = (0.0, 0.0);
        for [p0, p1, p2, p3] in &pieces {
            for i in 0..200 {
                let (a, b) = (f64::from(i) / 200.0, f64::from(i + 1) / 200.0);
                for (x, w) in X.iter().zip(W) {
                    let t = 0.5 * (a + b) + 0.5 * (b - a) * x;
                    let u = 1.0 - t;
                    let at = |c: fn(&Vec2) -> f64| c(p0) * u * u * u + c(p1) * 3.0 * u * u * t + c(p2) * 3.0 * u * t * t + c(p3) * t * t * t;
                    let rate = |c: fn(&Vec2) -> f64| 3.0 * (u * u * (c(p1) - c(p0)) + 2.0 * u * t * (c(p2) - c(p1)) + t * t * (c(p3) - c(p2)));
                    let (dx, dy) = (rate(|v| v.x), rate(|v| v.y));
                    let weight = 0.5 * (b - a) * w;
                    length += weight * (dx * dx + dy * dy).sqrt();
                    area += weight * 0.5 * (at(|v| v.x) * dy - at(|v| v.y) * dx);
                }
            }
        }
        let segs = pieces.iter().map(|&[p0, p1, p2, p3]| Seg2::Cubic { p0, p1, p2, p3 }).collect();
        let region = Region2 { outer: Loop2 { segs }, holes: vec![] };
        let plate = crate::extrude_whole_sides(&Plane::XY, &[region], 0.0, 1.0, &|_, _| true).unwrap().remove(0);
        (crate::shell(&plate, &[], 0.24).unwrap(), area, length)
    }

    /// #24999: the top outer rim of a 1000 x 200 x 1 plate hollowed to a 0.24 wall, chamfered
    /// 0.2. The pick takes the rim itself, not the cavity's rim 0.24 in and 0.24 down; the
    /// volume is expected by hand from the outline's area A and length L: the cavity is the
    /// outline offset 0.24 inward, A - 0.24 L + pi 0.24^2, over 1 - 2 (0.24); the chamfer takes a
    /// triangle of legs 0.2 whose centroid runs 0.2/3 in, so by Pappus 0.02 (L - 2 pi 0.2/3).
    #[test]
    fn a_chamfer_picks_the_rim_it_is_given_not_a_cavity_rim() {
        use std::f64::consts::PI;
        let (body, area, length) = hollowed_fit_point_plate();
        assert!((area - 160_562.243_8).abs() < 5e-5 && (length - 2_104.550_1).abs() < 5e-5, "A {area}, L {length}");
        let rim = Vec3::new(0.0, -110.0, 1.0);
        let picked = imp::resolve(&body, &[rim]).unwrap();
        let ([e], [[x, y, z]]) = (picked.edges.as_slice(), picked.points.as_slice()) else { panic!("one edge picked") };
        let point = Vec3::new(*x, *y, *z);
        let own = exact_distance(&body, *e, point);
        assert!(own < 1e-9, "the picked edge's middle is {own} off its edge");
        for other in (0..body.edge_count()).filter(|i| i != e) {
            let d = exact_distance(&body, other, point);
            assert!(d > 0.3, "edge {other} is {d} from the middle of edge {e}");
        }
        let wall = 0.24;
        let hollowed = area - (area - wall * length + PI * wall * wall) * (1.0 - 2.0 * wall);
        let want = hollowed - 0.02 * (length - 2.0 * PI * 0.2 / 3.0);
        let out = chamfer(&body, &[rim], 0.2).unwrap();
        assert!(out.validity().is_empty(), "{:?}", out.validity());
        assert!((volume(&out) - want).abs() < 1e-7 * want, "{} against {want}", volume(&out));
    }
}
