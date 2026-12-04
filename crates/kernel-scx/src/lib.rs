//! The scx kernel behind SolidCraft's kernel interface ([`HeldKernel`], [`HeldBody`]), branch
//! `scx-prototype`: scx replaces solidcore. It is registered at the composition root
//! (`compiled_kernels`), holds the bodies it makes in scx's own form, and adopts every body it
//! does not hold ([`HeldKernel::adopt`]), so each operation it takes runs on scx whoever made
//! the operands. What it does not take falls back to solidcore and is counted
//! (`held_kernel::fallbacks`): that count is the list of what is left to port.
//!
//! Bodies cross in memory, never through a file:
//!
//! - **into scx** ([`ScxKernel::adopt`]): the record, saved as solidcore saves it, opened by
//!   `scx_import_sc` with the id of each record entity kept, so history on an adopted operand
//!   names its record indices;
//! - **out of scx** ([`ScxBody::hold`]): an exact body ([`exact`]), assembled into the record by
//!   the router's assembler. The record is made when the body is made (not when first read),
//!   so the body's topology and history can be given in record indices.
//!
//! History: scx's [`scx_brep::Changes`] mapped onto SolidCraft's ([`history`]).

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]

mod exact;
mod history;

use std::collections::HashMap;
use std::sync::Arc;

use scx_brep::op::PlainCx;
use scx_brep::{Document, EdgeId, FaceId};
use scx_num::frame::Frame;
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::record::brep::Brep as Record;
use solidcraft_kernel_api::{BackendError, BackendId, BoolOp, Exported, HeldBody, HeldHistory, HeldKernel, HeldTopology, Primitive};

/// Where solidcore starts a primitive's circles, radians from its frame's x axis
/// (`solidcraft_kernel::build::SEAM_ANGLE`, crate-private there).
const SEAM_ANGLE: f64 = 0.6131;

/// The kernel's name, as `SOLIDCRAFT_KERNEL` names it.
pub const NAME: &str = "scx";

/// The scx kernel.
#[derive(Debug, Default)]
pub struct ScxKernel;

/// A body scx holds: the scx body, its record, and which record index each scx id has.
#[derive(Debug)]
pub struct ScxBody {
    body: Arc<scx_brep::Brep>,
    record: Record,
    /// Each scx face's record faces (several where the record split it at a seam).
    faces: HashMap<FaceId, Vec<usize>>,
    /// Each scx edge's record edge.
    edges: HashMap<EdgeId, usize>,
    /// Each record face's scx face.
    face_of_record: Vec<Option<FaceId>>,
    /// Each record edge's scx edge (`None`: a seam the record made).
    edge_of_record: Vec<Option<EdgeId>>,
    history: Option<HeldHistory>,
}

fn failed(stage: &str, e: impl std::fmt::Display) -> BackendError {
    BackendError::Failed(format!("scx {stage}: {e}"))
}

impl ScxBody {
    /// The scx body as one SolidCraft holds: its record assembled from its exact body.
    fn hold(body: scx_brep::Brep) -> Result<ScxBody, BackendError> {
        let ex = exact::exact(&body)?;
        let (record, from) = solidcraft_kernel::exact::assemble(&ex.body).map_err(|e| failed("record assembly", e))?;
        let face_of_record: Vec<Option<FaceId>> = from.faces.iter().map(|&i| ex.faces.get(i).copied()).collect();
        let edge_of_record: Vec<Option<EdgeId>> = if from.edges.len() == record.edges.len() {
            from.edges.iter().map(|i| i.and_then(|i| ex.edges.get(i).copied())).collect()
        } else {
            vec![None; record.edges.len()]
        };
        Ok(ScxBody::indexed(Arc::new(body), record, face_of_record, edge_of_record))
    }

    fn indexed(body: Arc<scx_brep::Brep>, record: Record, face_of_record: Vec<Option<FaceId>>, edge_of_record: Vec<Option<EdgeId>>) -> ScxBody {
        let mut faces: HashMap<FaceId, Vec<usize>> = HashMap::new();
        for (i, f) in face_of_record.iter().enumerate() {
            if let Some(f) = f {
                faces.entry(*f).or_default().push(i);
            }
        }
        let edges = edge_of_record.iter().enumerate().filter_map(|(i, e)| e.map(|e| (e, i))).collect();
        ScxBody { body, record, faces, edges, face_of_record, edge_of_record, history: None }
    }

    /// The scx body.
    pub fn scx(&self) -> &scx_brep::Brep {
        &self.body
    }

    /// The record index of scx face `f`'s first piece.
    pub(crate) fn face_index(&self, f: FaceId) -> Option<usize> {
        self.faces.get(&f).and_then(|v| v.first().copied())
    }

    /// The record index of scx edge `e`.
    pub(crate) fn edge_index(&self, e: EdgeId) -> Option<usize> {
        self.edges.get(&e).copied()
    }
}

/// `body` as scx holds it: an [`ScxBody`], or `None` for one another kernel holds.
fn ours(body: &dyn HeldBody) -> Result<&ScxBody, BackendError> {
    body.as_any().downcast_ref::<ScxBody>().ok_or_else(|| BackendError::Invalid("an operand scx does not hold".into()))
}

impl HeldBody for ScxBody {
    fn backend(&self) -> BackendId {
        BackendId(NAME)
    }

    fn export(&self) -> Result<Exported, BackendError> {
        Ok(Exported { record: self.record.clone(), history: None })
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn tolerance(&self) -> Option<f64> {
        Some(self.record.tolerance)
    }

    fn counts(&self) -> Option<(usize, usize)> {
        Some((self.record.faces.len(), self.record.edges.len()))
    }

    fn topology(&self) -> Option<Result<HeldTopology, BackendError>> {
        Some(Ok(solidcraft_kernel::topology::of_record(&self.record)))
    }

    fn history(&self) -> Option<Result<HeldHistory, BackendError>> {
        self.history.clone().map(Ok)
    }
}

/// A context for one scx call.
fn with_cx<T>(f: impl FnOnce(&mut scx_brep::op::Cx<'_>) -> T) -> T {
    let doc = Document::default();
    let mut plain = PlainCx::new();
    f(&mut plain.cx(&doc))
}

fn point(v: [f64; 3]) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

fn vector(v: [f64; 3]) -> XVec3 {
    XVec3::new(v[0], v[1], v[2])
}

/// A frame at `origin` with z along `z` and any x.
fn frame_along(origin: [f64; 3], z: [f64; 3]) -> Result<Frame, BackendError> {
    let hint = if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    Frame::new(point(origin), vector(z), vector(hint)).ok_or_else(|| BackendError::Invalid("a zero or non-finite axis".into()))
}

fn held(body: ScxBody) -> Arc<dyn HeldBody> {
    Arc::new(body)
}

impl HeldKernel for ScxKernel {
    fn backend(&self) -> BackendId {
        BackendId(NAME)
    }

    fn adopts(&self) -> bool {
        true
    }

    fn adopt(&self, record: &Record) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        Some(adopt(record).map(held))
    }

    fn primitive(&self, p: &Primitive) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        let made = with_cx(|cx| -> Result<scx_brep::Brep, BackendError> {
            let v = |v: solidcraft_kernel_api::Vec3| [v.x, v.y, v.z];
            match *p {
                Primitive::Box { a, b } => {
                    let (a, b) = (v(a), v(b));
                    let lo = [a[0].min(b[0]), a[1].min(b[1]), a[2].min(b[2])];
                    let size = [(b[0] - a[0]).abs(), (b[1] - a[1]).abs(), (b[2] - a[2]).abs()];
                    let f = frame_along(lo, [0.0, 0.0, 1.0])?;
                    let size = size.map(Length::from_mm);
                    scx_make::block(&f, size, cx).map(|m| m.body).map_err(|e| failed("block", e))
                }
                Primitive::Cylinder { base, axis, radius, height } => {
                    // Solidcore's frame for the axis, its x turned to where solidcore starts its
                    // circles (`SEAM_ANGLE`): the seam lies where solidcore's does, off the axes,
                    // so a pick at a rim on an axis finds the rim, not the seam.
                    let plane = <solidcraft_kernel_api::record::Plane as solidcraft_math::PlaneGeom>::from_normal(base, axis)
                        .ok_or_else(|| BackendError::Invalid("cylinder axis".into()))?;
                    let (c, s) = (SEAM_ANGLE.cos(), SEAM_ANGLE.sin());
                    let x = plane.x * c + plane.y * s;
                    let z = solidcraft_math::Vec3Geom::cross(plane.x, plane.y);
                    // A negative height runs down the axis from the base.
                    let start = if height < 0.0 { base + z * height } else { base };
                    let f = Frame::new(point(v(start)), vector(v(z)), vector(v(x)))
                        .ok_or_else(|| BackendError::Invalid("a zero or non-finite axis".into()))?;
                    scx_make::cylinder(&f, Length::from_mm(radius), Length::from_mm(height.abs()), cx)
                        .map(|m| m.body)
                        .map_err(|e| failed("cylinder", e))
                }
                Primitive::Sphere { center, radius } => {
                    let f = frame_along(v(center), [0.0, 0.0, 1.0])?;
                    scx_make::sphere(&f, Length::from_mm(radius), cx).map(|m| m.body).map_err(|e| failed("sphere", e))
                }
                Primitive::Torus { center, major, minor } => {
                    let f = frame_along(v(center), [0.0, 0.0, 1.0])?;
                    scx_make::torus(&f, Length::from_mm(major), Length::from_mm(minor), cx).map(|m| m.body).map_err(|e| failed("torus", e))
                }
            }
        });
        Some(made.and_then(ScxBody::hold).map(held))
    }

    fn boolean(&self, a: &dyn HeldBody, b: &dyn HeldBody, op: BoolOp) -> Option<Result<Option<Arc<dyn HeldBody>>, BackendError>> {
        Some((|| {
            let (a, b) = (ours(a)?, ours(b)?);
            let op = match op {
                BoolOp::Union => scx_boolean::BooleanOp::Union,
                BoolOp::Cut => scx_boolean::BooleanOp::Subtract,
                BoolOp::Intersect => scx_boolean::BooleanOp::Intersect,
            };
            let done = with_cx(|cx| scx_boolean::boolean(&a.body, &b.body, op, cx)).map_err(|e| failed("boolean", e))?;
            if done.body.faces().len() == 0 {
                return Ok(None);
            }
            let mut made = ScxBody::hold(done.body)?;
            made.history = Some(history::of(&made, &done.changes, &[a, b]));
            Ok(Some(held(made)))
        })())
    }
}

/// A record as scx holds it: saved as solidcore saves it and opened by `scx_import_sc`, each
/// record entity keeping its index.
fn adopt(record: &Record) -> Result<ScxBody, BackendError> {
    use solidcraft_kernel_api::record::brep::envelope::{Metadata, VERSION};
    use solidcraft_kernel_api::record::native;
    let saved = native::Saved {
        solid: record.clone(),
        metadata: Metadata {
            version: VERSION,
            color: None,
            paint: None,
            boundaries: None,
            face_sources: None,
            history: None,
            preserve_boundaries: false,
        },
        runtime: native::Runtime { size: 0.0, coarse_missing: None },
    };
    let bytes = native::encode(&saved).map_err(|e| failed("adopt: encode", e))?;
    let read = scx_import_sc::read(&bytes, &scx_import_sc::Limits::FORMAT).map_err(|e| {
        // The kind of the face the reader refused, for the gap list.
        let text = e.to_string();
        let kind = text
            .split("faces[")
            .nth(1)
            .and_then(|r| r.split(']').next())
            .and_then(|n| n.parse::<usize>().ok())
            .and_then(|n| record.faces.get(n))
            .map(|f| format!("{:?}", f.surface).split([' ', '{', '(']).next().unwrap_or_default().to_owned());
        failed("adopt: scx_import_sc::read", format!("{text} [record surface: {}]", kind.unwrap_or_default()))
    })?;
    let opened =
        with_cx(|cx| scx_import_sc::open(&read.solid, scx_import_sc::Trust::Heal, cx)).map_err(|e| failed("adopt: scx_import_sc::open", e))?;
    // The ids the record's entities were built with; a stitched body's are carried through the
    // stitch's changes where they survived it.
    let stitched = !opened.changes.faces.is_empty() || !opened.changes.edges.is_empty();
    let face_of_record = opened
        .index
        .faces
        .iter()
        .map(|&f| if stitched { opened.body.face(f).map(|_| f) } else { Some(f) })
        .chain(std::iter::repeat(None))
        .take(record.faces.len())
        .collect();
    let edge_of_record = opened
        .index
        .edges
        .iter()
        .map(|&e| if stitched { opened.body.edge(e).map(|_| e) } else { Some(e) })
        .chain(std::iter::repeat(None))
        .take(record.edges.len())
        .collect();
    Ok(ScxBody::indexed(Arc::new(opened.body), record.clone(), face_of_record, edge_of_record))
}

/// For measurement: the scx body a held body is, if scx holds it.
#[doc(hidden)]
pub fn scx_of(body: &dyn HeldBody) -> Option<&scx_brep::Brep> {
    body.as_any().downcast_ref::<ScxBody>().map(ScxBody::scx)
}

/// For measurement: `a` minus `b` on scx alone.
#[doc(hidden)]
pub fn boolean_scx(a: &scx_brep::Brep, b: &scx_brep::Brep) -> Result<scx_brep::Brep, BackendError> {
    with_cx(|cx| scx_boolean::boolean(a, b, scx_boolean::BooleanOp::Subtract, cx)).map(|d| d.body).map_err(|e| failed("boolean", e))
}

/// For measurement: `body` held, its exact body and record made; prints the split.
#[doc(hidden)]
pub fn hold_timed(body: scx_brep::Brep) -> Result<(), BackendError> {
    let t = std::time::Instant::now();
    let ex = exact::exact(&body)?;
    let t_exact = t.elapsed();
    let t = std::time::Instant::now();
    let _ = solidcraft_kernel::exact::assemble(&ex.body).map_err(|e| failed("record assembly", e))?;
    println!("  exact body {t_exact:?} · record assembly {:?}", t.elapsed());
    Ok(())
}

/// For measurement: the kind of each face's surface of the scx body a held body is.
#[doc(hidden)]
pub fn surface_kinds(body: &dyn HeldBody) -> Vec<String> {
    scx_of(body).map_or_else(Vec::new, |b| b.faces().map(|f| format!("{:?}", f.surface()).split([' ', '{', '(']).next().unwrap_or_default().to_owned()).collect())
}
