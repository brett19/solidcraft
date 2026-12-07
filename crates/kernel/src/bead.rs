//! Beads along a body's edges, one weld's as one body of its own ([`weld`]), and the reads a
//! weld feature places and sizes them by: the edges at picked points ([`edges_at`]), the inside
//! corners at an edge ([`corners`]) and the angle of one ([`angle`]). The part is only read.
//! Edges and faces are named by their indices in the body's order, as every other pick is.
//! Built by `scx_weld`.

use scx_brep::{EdgeId, FaceId};
use scx_num::error::ErrorKind;
use scx_num::units::Length;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::scx::gaps::{Gap, unported};
use crate::{KernelError, Result, guard};

const WHAT: &str = "a weld bead";

/// The largest leg or throat a bead takes (mm).
const MAX_SIZE: f64 = 1e6;

/// The size of a bead on one edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Size {
    /// The legs from the edge to the toes, the first along the first face.
    Legs([f64; 2]),
    /// The throat, from the root to the bead's face along the bisector, with equal legs:
    /// `throat / cos(angle / 2)` at the angle between the two faces at the middle of the edge
    /// ([`angle`]), plus the dip of a concave face.
    Throat(f64),
}

/// The shape of a span's end ([`weld`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum End {
    /// Cut off square to the edge.
    #[default]
    Square,
    /// A ramp down to the edge, as long as the bead is high.
    Taper,
    /// Rounded down to the edge within one bead reach.
    Round,
}

/// One edge of a [`weld`] call, by index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// The edge's index in the body.
    pub edge: usize,
    /// The two faces the bead lies between (indices, the first leg's first), else the edge's
    /// two faces; an edge with more than two faces needs them ([`corners`]).
    pub faces: Option<[usize; 2]>,
    /// The bead's size on this edge.
    pub size: Size,
}

fn mesh_refused() -> KernelError {
    KernelError::Invalid(format!("{WHAT}: the part is a mesh body, not a solid or a sheet"))
}

fn brep_of(b: &Body) -> Result<&scx_brep::Brep> {
    if b.is_mesh() {
        return Err(mesh_refused());
    }
    b.scx()
}

fn edge_of(b: &Body, edge: usize) -> Result<EdgeId> {
    b.edge_id(edge).map_err(|_| KernelError::Invalid(format!("{WHAT}: the body has no edge {edge}")))
}

fn face_of(b: &Body, face: usize) -> Result<FaceId> {
    b.face_id(face).map_err(|_| KernelError::Invalid(format!("{WHAT}: the body has no face {face}")))
}

fn joint_error(e: &scx_weld::JointError) -> KernelError {
    KernelError::Invalid(format!("{WHAT}: {e}"))
}

/// The edges of `body` through `points` (indices, one per point), picked as blends pick them.
///
/// # Errors
/// A point on no edge, or a mesh body.
pub fn edges_at(body: &Body, points: &[[f64; 3]]) -> Result<Vec<usize>> {
    let picks: Vec<Vec3> = points.iter().map(|&p| Vec3::from(p)).collect();
    guard(WHAT, || crate::scx::ops::blend::picked_edges(body, &picks).map(|(edges, _)| edges))
}

/// The inside corners a bead can lie in at edge `edge` of `body`, as pairs of face indices
/// (`scx_weld::inside_corners`): one on an edge between two faces in an inside corner, none on
/// an outside or tangent edge, one each side of the stem on a T of sheets.
///
/// # Errors
/// An edge past the body's, a mesh body, scx's errors.
pub fn corners(body: &Body, edge: usize) -> Result<Vec<[usize; 2]>> {
    let brep = brep_of(body)?;
    let e = edge_of(body, edge)?;
    let ids = body.scx_held()?.ids();
    let found = crate::scx::with_cx(|cx| scx_weld::inside_corners(brep, e, cx)).map_err(|e| joint_error(&e))?;
    found
        .into_iter()
        .map(|[f, g]| match (ids.face_index(f), ids.face_index(g)) {
            (Some(f), Some(g)) => Ok([f, g]),
            _ => Err(KernelError::Failed(format!("{WHAT}: a corner's face is not the body's"))),
        })
        .collect()
}

/// The angle (radians) between the two faces a bead on edge `edge` of `body` lies between
/// (`faces` when given, else the edge's two), at the middle of the edge (`scx_weld::pair_angle`).
///
/// # Errors
/// Faces that bound no inside corner of the edge, an index past the body's, a mesh body.
pub fn angle(body: &Body, edge: usize, faces: Option<[usize; 2]>) -> Result<f64> {
    let brep = brep_of(body)?;
    let e = edge_of(body, edge)?;
    let pair = match faces {
        Some([f, g]) => Some([face_of(body, f)?, face_of(body, g)?]),
        None => None,
    };
    crate::scx::with_cx(|cx| scx_weld::pair_angle(brep, e, pair, cx)).map_err(|e| joint_error(&e))
}

fn beads_error(e: &scx_weld::BeadsError) -> KernelError {
    use scx_weld::{BeadError, BeadsError};
    match e {
        BeadsError::Stopped => crate::watch::cancelled_error(WHAT),
        BeadsError::NoJoints | BeadsError::NoPart { .. } | BeadsError::TwiceListed { .. } => KernelError::Invalid(format!("{WHAT}: {e}")),
        BeadsError::Joints(all) => {
            let fit = all.iter().find_map(|f| match &f.error {
                BeadError::Refused(r) => r.largest_leg(Length::ZERO),
                _ => None,
            });
            if let Some(leg) = fit {
                return KernelError::TooLarge(format!("{WHAT}: {e}; {}", crate::blend::largest_fit_note("leg", leg.mm())));
            }
            if let Some(s) = e.largest_sagitta(Length::ZERO) {
                return KernelError::TooLarge(format!("{WHAT}: {e}; the largest sagitta that fits is {} mm", crate::blend::trimmed_mm(s.mm())));
            }
            match all.first().map(|f| f.error.kind()) {
                Some(ErrorKind::Refused) => KernelError::Invalid(format!("{WHAT}: {e}")),
                Some(ErrorKind::Unsupported) => KernelError::from(unported(Gap::ScxRefuses, format!("{WHAT}: {e}"))),
                Some(ErrorKind::Cancelled) => crate::watch::cancelled_error(WHAT),
                _ => KernelError::Failed(format!("{WHAT}: {e}")),
            }
        }
        _ => KernelError::Failed(format!("{WHAT}: {e}")),
    }
}

/// One weld's beads along `runs` of `body`, as one body (`scx_weld::beads`): profile `sagitta`
/// (`> 0` convex, `< 0` concave, `0` flat), along `spans` of each edge (fractions of its length;
/// none: the whole edge) with `ends` at each span's ends. `body` is left as it was.
///
/// # Errors
/// [`KernelError::Invalid`] for runs, sizes or spans the bead cannot take;
/// [`KernelError::TooLarge`] for a size past its faces (naming the size that fits); scx's other
/// refusals.
pub fn weld(body: &Body, runs: &[Run], sagitta: f64, spans: &[[f64; 2]], ends: [End; 2]) -> Result<Body> {
    let brep = brep_of(body)?;
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |r: &Run| match r.size {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    if runs.is_empty() || !sagitta.is_finite() || !runs.iter().all(sized) || !spans.iter().flatten().all(|v| v.is_finite()) {
        return Err(KernelError::Invalid(format!("{WHAT}: runs, sizes and spans must be finite and positive")));
    }
    let mut joints = Vec::with_capacity(runs.len());
    for r in runs {
        let edge = edge_of(body, r.edge)?;
        let pair = match r.faces {
            Some([f, g]) => Some([face_of(body, f)?, face_of(body, g)?]),
            None => None,
        };
        let legs = match r.size {
            Size::Legs([a, b]) => [a, b],
            Size::Throat(a) => {
                let wedge = crate::scx::with_cx(|cx| scx_weld::pair_angle(brep, edge, pair, cx)).map_err(|e| joint_error(&e))?;
                let dip = if sagitta < 0.0 { sagitta.abs() } else { 0.0 };
                let leg = (a + dip) / (wedge / 2.0).cos();
                if !ok(leg) {
                    return Err(KernelError::Invalid(format!("{WHAT}: the throat gives no leg at that angle")));
                }
                [leg; 2]
            }
        };
        let joint = scx_weld::Joint {
            edge,
            legs: scx_weld::Legs::Distances(legs.map(Length::from_mm)),
            along: pair.map(|[f, _]| f),
            across: pair.map(|[_, g]| g),
        };
        joints.push(scx_weld::BeadJoint::Edge { part: 0, joint });
    }
    let crown = if sagitta > 0.0 {
        scx_weld::Crown::Convex(Length::from_mm(sagitta))
    } else if sagitta < 0.0 {
        scx_weld::Crown::Concave(Length::from_mm(-sagitta))
    } else {
        scx_weld::Crown::Flat
    };
    let end = |e: End| match e {
        End::Square => scx_weld::BeadEnd::Square,
        End::Taper => scx_weld::BeadEnd::Taper,
        End::Round => scx_weld::BeadEnd::Round,
    };
    let run = if spans.is_empty() && ends == [End::Square; 2] {
        scx_weld::BeadRun::whole()
    } else {
        let spans: Vec<(f64, f64)> = if spans.is_empty() { vec![(0.0, 1.0)] } else { spans.iter().map(|&[a, b]| (a, b)).collect() };
        scx_weld::BeadRun::new(&spans, ends.map(end)).map_err(|e| KernelError::Invalid(format!("{WHAT}: {e}")))?
    };
    let welds = guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads(&[brep], &joints, crown, &run, cx)).map_err(|e| beads_error(&e)))?;
    let mut out: Option<Body> = None;
    for w in welds {
        let made = match w {
            scx_weld::Weld::Alone { bead, .. } => bead.done.body,
            scx_weld::Weld::Corners { done, .. } => done.body,
        };
        let made = Body::of_scx(crate::scx::ScxBody::hold(made));
        out = Some(match out {
            None => made,
            Some(joined) => crate::boolean(&joined, &made, crate::BoolOp::Union)?
                .ok_or_else(|| KernelError::Failed(format!("{WHAT}: joining the weld's beads gave no body")))?,
        });
    }
    out.ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
}
