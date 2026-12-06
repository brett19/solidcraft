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
mod gaps;
mod history;
mod ops;
mod picks;
mod queries;

use std::collections::HashMap;
use std::sync::Arc;

use scx_brep::op::PlainCx;
use scx_brep::{Document, EdgeId, FaceId};
use scx_num::frame::Frame;
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::record::brep::Brep as Record;
use solidcraft_kernel_api::{
    BackendError, BackendId, BoolOp, Certainty, ClassifiedPoint, Exported, FaceExact, FaceHit, HeldBody, HeldCurve, HeldHistory, HeldKernel,
    HeldMass, HeldMesh, HeldPlane, HeldSplitTool, HeldSurface, HeldTopology, Primitive, Rigor, StoredBody, Validity,
};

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
    pub(crate) body: Arc<scx_brep::Brep>,
    pub(crate) record: Record,
    /// Each scx face's record faces (several where the record split it at a seam).
    pub(crate) faces: HashMap<FaceId, Vec<usize>>,
    /// Each scx edge's record edge.
    pub(crate) edges: HashMap<EdgeId, usize>,
    /// Each record face's scx face.
    pub(crate) face_of_record: Vec<Option<FaceId>>,
    /// Each record edge's scx edge (`None`: a seam the record made).
    pub(crate) edge_of_record: Vec<Option<EdgeId>>,
    pub(crate) history: Option<HeldHistory>,
    /// SolidCraft's body of the record, made the first time a pick is resolved ([`picks`]).
    pub(crate) solidcraft: std::sync::OnceLock<Option<solidcraft_kernel::Body>>,
}

pub(crate) fn failed(stage: &str, e: impl std::fmt::Display) -> BackendError {
    BackendError::Failed(format!("scx {stage}: {e}"))
}

impl ScxBody {
    /// The scx body as one SolidCraft holds: its record assembled from its exact body.
    pub(crate) fn hold(body: scx_brep::Brep) -> Result<ScxBody, BackendError> {
        Self::hold_exact(body, exact::exact)
    }

    /// [`ScxBody::hold`], each procedural face's surface written as its NURBS net where scx's
    /// own STEP writer would write it ([`exact::exact`] always does).
    pub(crate) fn hold_with_nets(body: scx_brep::Brep) -> Result<ScxBody, BackendError> {
        Self::hold_exact(body, exact::exact)
    }

    fn hold_exact(body: scx_brep::Brep, exact: fn(&scx_brep::Brep) -> Result<exact::Exact, BackendError>) -> Result<ScxBody, BackendError> {
        let ex = exact(&body)?;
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
        ScxBody { body, record, faces, edges, face_of_record, edge_of_record, history: None, solidcraft: std::sync::OnceLock::new() }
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
pub(crate) fn ours(body: &dyn HeldBody) -> Result<&ScxBody, BackendError> {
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

    fn bounds(&self) -> Option<[[f64; 3]; 2]> {
        queries::bounds(self)
    }
    fn is_sheet(&self) -> Option<bool> {
        queries::is_sheet(self)
    }
    fn tessellate(&self, chord: f64, angle: Option<f64>) -> Option<Result<HeldMesh, BackendError>> {
        queries::tessellate(self, chord, angle)
    }
    fn ray(&self, origin: [f64; 3], direction: [f64; 3]) -> Option<Result<Vec<FaceHit>, BackendError>> {
        queries::ray(self, origin, direction)
    }
    fn classify(&self, point: [f64; 3]) -> Option<Result<ClassifiedPoint, BackendError>> {
        queries::classify(self, point)
    }
    fn face_surface(&self, face: u64) -> Option<Result<HeldSurface, BackendError>> {
        queries::face_surface(self, face)
    }
    fn vertex_point(&self, vertex: u64) -> Option<Result<[f64; 3], BackendError>> {
        queries::vertex_point(self, vertex)
    }
    fn face_plane(&self, face: u64) -> Option<Result<Option<HeldPlane>, BackendError>> {
        queries::face_plane(self, face)
    }
    fn edge_curve(&self, edge: u64) -> Option<Result<Box<dyn HeldCurve>, BackendError>> {
        queries::edge_curve(self, edge)
    }
    fn store(&self) -> Option<Result<StoredBody, BackendError>> {
        queries::store(self)
    }
    fn face_exact(&self, face: u64) -> Option<Result<FaceExact, BackendError>> {
        queries::face_exact(self, face)
    }
    fn face_sense(&self, face: u64) -> Option<Result<bool, BackendError>> {
        queries::face_sense(self, face)
    }
    fn edge_tolerance(&self, edge: u64) -> Option<Result<f64, BackendError>> {
        queries::edge_tolerance(self, edge)
    }
    fn vertex_tolerance(&self, vertex: u64) -> Option<Result<f64, BackendError>> {
        queries::vertex_tolerance(self, vertex)
    }
    fn moved(&self, matrix: [[f64; 4]; 4]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        queries::moved(self, matrix)
    }
    fn mass(&self) -> Option<Result<HeldMass, BackendError>> {
        queries::mass(self)
    }
    fn check(&self, faces: Option<&[u64]>, rigor: Rigor) -> Option<Result<Validity, BackendError>> {
        queries::check(self, faces, rigor)
    }
    fn prove(&self, faces: Option<&[u64]>) -> Option<Result<Vec<(u64, Certainty)>, BackendError>> {
        queries::prove(self, faces)
    }
}

/// A context for one scx call.
/// The work one scx call may do, in scx's deterministic units. scx's own default is unlimited, so
/// a call that does not converge would never return; past this it fails, and the router runs
/// solidcore.
pub(crate) const WORK_BUDGET: u64 = 1 << 30;

pub(crate) fn with_cx<T>(f: impl FnOnce(&mut scx_brep::op::Cx<'_>) -> T) -> T {
    let doc = Document::default();
    let mut plain = PlainCx::with_budget(WORK_BUDGET);
    f(&mut plain.cx(&doc))
}

pub(crate) fn point(v: [f64; 3]) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

pub(crate) fn vector(v: [f64; 3]) -> XVec3 {
    XVec3::new(v[0], v[1], v[2])
}

/// A frame at `origin` with z along `z` and any x.
pub(crate) fn frame_along(origin: [f64; 3], z: [f64; 3]) -> Result<Frame, BackendError> {
    let hint = if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    Frame::new(point(origin), vector(z), vector(hint)).ok_or_else(|| BackendError::Invalid("a zero or non-finite axis".into()))
}

pub(crate) fn held(body: ScxBody) -> Arc<dyn HeldBody> {
    Arc::new(body)
}

/// An scx result as SolidCraft holds it, with its history over `operands` (operand 0 the body
/// the operation edited) from scx's `changes`: what every operation returns.
pub(crate) fn made(body: scx_brep::Brep, changes: &scx_brep::Changes, operands: &[&ScxBody]) -> Result<Arc<dyn HeldBody>, BackendError> {
    let mut b = ScxBody::hold(body)?;
    b.history = Some(history::of(&b, changes, operands));
    Ok(held(b))
}

/// A SolidCraft vector as an array.
pub(crate) fn arr(v: solidcraft_kernel_api::Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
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

    fn fillet(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        radius: f64,
        turn: solidcraft_kernel_api::FilletTurn,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::fillet(self, body, edges, radius, turn)
    }
    fn fillet_removing(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        radius: f64,
        turn: solidcraft_kernel_api::FilletTurn,
    ) -> Option<Result<(Arc<dyn HeldBody>, Vec<solidcraft_kernel_api::Vec3>), BackendError>> {
        ops::blend::fillet_removing(self, body, edges, radius, turn)
    }
    fn fillet_each(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        radii: &[f64],
        turn: solidcraft_kernel_api::FilletTurn,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::fillet_each(self, body, edges, radii, turn)
    }
    fn chamfer_sides(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        d1: f64,
        side: solidcraft_kernel_api::ChamferSide,
        flip: bool,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::chamfer_sides(self, body, edges, d1, side, flip)
    }
    fn fillet_setback(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        radius: f64,
        setbacks: &[(solidcraft_kernel_api::Vec3, f64)],
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::fillet_setback(self, body, edges, radius, setbacks)
    }
    fn chamfer_carrying_face(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        distance: f64,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::chamfer_carrying_face(self, body, edges, distance)
    }
    fn chamfer_sides_carrying_face(
        &self,
        body: &dyn HeldBody,
        edges: &[solidcraft_kernel_api::Vec3],
        d1: f64,
        side: solidcraft_kernel_api::ChamferSide,
        flip: bool,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::chamfer_sides_carrying_face(self, body, edges, d1, side, flip)
    }
    fn chamfer(&self, body: &dyn HeldBody, edges: &[solidcraft_kernel_api::Vec3], distance: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::blend::chamfer(self, body, edges, distance)
    }
    fn shell(&self, body: &dyn HeldBody, open: &[solidcraft_kernel_api::Vec3], thickness: f64) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::offset::shell(self, body, open, thickness)
    }
    fn thicken(&self, body: &dyn HeldBody, thickness: f64, symmetric: bool) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::offset::thicken(self, body, thickness, symmetric)
    }
    fn offset_faces(
        &self,
        body: &dyn HeldBody,
        at: &[solidcraft_kernel_api::Vec3],
        distance: f64,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::offset::offset_faces(self, body, at, distance)
    }
    fn transform_face(
        &self,
        body: &dyn HeldBody,
        at: solidcraft_kernel_api::Vec3,
        translate: solidcraft_kernel_api::Vec3,
        origin: solidcraft_kernel_api::Vec3,
        axis: solidcraft_kernel_api::Vec3,
        angle: f64,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::offset::transform_face(self, body, at, translate, origin, axis, angle)
    }
    fn draft(
        &self,
        body: &dyn HeldBody,
        faces: &[solidcraft_kernel_api::Vec3],
        neutral: &solidcraft_kernel_api::Plane,
        pull: solidcraft_kernel_api::Vec3,
        angle: f64,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::offset::draft(self, body, faces, neutral, pull, angle)
    }
    fn sweep(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        region: &solidcraft_kernel_api::Region2,
        path: &[solidcraft_kernel_api::PathSpan],
        options: &solidcraft_kernel_api::SweepOptions,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::sweep(self, plane, region, path, options)
    }
    fn sweep_helix(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        region: &solidcraft_kernel_api::Region2,
        helix: &solidcraft_kernel_api::Helix<'_>,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::sweep_helix(self, plane, region, helix)
    }
    fn loft_regions(
        &self,
        sections: &[(solidcraft_kernel_api::Plane, solidcraft_kernel_api::Region2)],
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::loft_regions(self, sections)
    }
    fn loft_to_point(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        section: &solidcraft_kernel_api::Loop2,
        apex: solidcraft_kernel_api::Vec3,
        rails: &[Vec<solidcraft_kernel_api::Vec3>],
        fit: solidcraft_kernel_api::RailFit,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::loft_to_point(self, plane, section, apex, rails, fit)
    }
    fn loft_to_point_tangent(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        section: &solidcraft_kernel_api::Loop2,
        apex: solidcraft_kernel_api::Vec3,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::loft_to_point_tangent(self, plane, section, apex)
    }
    fn loft(
        &self,
        sections: &[(solidcraft_kernel_api::Plane, solidcraft_kernel_api::Loop2)],
        rails: &[Vec<solidcraft_kernel_api::Vec3>],
        fit: solidcraft_kernel_api::RailFit,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::sweep::loft(self, sections, rails, fit)
    }
    fn extrude(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        regions: &[solidcraft_kernel_api::Region2],
        start: f64,
        end: f64,
        sides: solidcraft_kernel_api::ExtrudeSides<'_>,
    ) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
        ops::profile::extrude(self, plane, regions, start, end, sides)
    }
    fn extrude_material(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        regions: &[solidcraft_kernel_api::Region2],
        start: f64,
        end: f64,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::profile::extrude_material(self, plane, regions, start, end)
    }
    fn extrude_tapered(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        region: &solidcraft_kernel_api::Region2,
        taper: &solidcraft_kernel_api::Taper,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::profile::extrude_tapered(self, plane, region, taper)
    }
    fn revolve(
        &self,
        plane: &solidcraft_kernel_api::Plane,
        regions: &[solidcraft_kernel_api::Region2],
        axis: solidcraft_kernel_api::Axis2,
        angle: f64,
        whole: bool,
        sides: solidcraft_kernel_api::RevolveSides<'_>,
    ) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
        ops::profile::revolve(self, plane, regions, axis, angle, whole, sides)
    }
    fn split_faces(&self, body: &dyn HeldBody, faces: &[u64], tool: &HeldSplitTool<'_>) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::split::split_faces(self, body, faces, tool)
    }
    fn split_body(&self, body: &dyn HeldBody, tool: &HeldSplitTool<'_>) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
        ops::split::split_body(self, body, tool)
    }
    fn split_body_by_faces(
        &self,
        body: &dyn HeldBody,
        sheet: &dyn HeldBody,
        face: u64,
        faces: &[u64],
    ) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
        ops::split::split_body_by_faces(self, body, sheet, face, faces)
    }
    fn split_body_by_sheet_where_it_cuts(
        &self,
        body: &dyn HeldBody,
        sheet: &dyn HeldBody,
        face: u64,
    ) -> Option<Result<Option<Vec<Arc<dyn HeldBody>>>, BackendError>> {
        ops::split::split_body_by_sheet_where_it_cuts(self, body, sheet, face)
    }
    fn trim_keep(
        &self,
        body: &dyn HeldBody,
        tool: &HeldSplitTool<'_>,
        keep: solidcraft_kernel_api::TrimKeep<'_>,
    ) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        ops::split::trim_keep(self, body, tool, keep)
    }
    fn restore(&self, stored: &StoredBody) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
        queries::restore(self, stored)
    }
}

/// A record as scx holds it: saved as solidcore saves it and opened by `scx_import_sc`, each
/// record entity keeping its index.
pub(crate) fn adopt(record: &Record) -> Result<ScxBody, BackendError> {
    // A solidcore screw sweep (a modelled thread or coil): scx reads it but builds the face on
    // its NURBS net, keeping the definition only as a label, so the result cannot carry the
    // sweep back to the record. In the rig, cases with such bodies on scx ran past 15 minutes:
    // the boolean took 2-8 s, then `scx_check` `Scope::Full` of the result did not finish
    // (threads/2152); in threads/4726 the boolean itself took 343 s. Such bodies stay on
    // solidcore; `SC_ADOPT_SWEEPS=1` adopts them anyway, to reproduce that.
    if std::env::var_os("SC_ADOPT_SWEEPS").is_none()
        && record.faces.iter().any(|f| matches!(f.surface, solidcraft_kernel_api::record::brep::Surface::Sweep { .. }))
    {
        return Err(gaps::unported(
            gaps::Gap::ScrewSweep,
            "scx_import_sc builds solidcore's screw sweep on its net, not as a procedural screw from its definition",
        ));
    }
    use solidcraft_kernel_api::record::brep::envelope::{Metadata, VERSION};
    use solidcraft_kernel_api::record::native;
    let saved = |solid: Record| native::Saved {
        solid,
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
    // Sheets turned forward (scx's reader builds only a sheet face used forward). Turning a face
    // can take the record's edges out of canonical order, which the encoder refuses: then the
    // record goes as it is, and scx's reader says whether it takes it.
    let bytes = match native::encode(&saved(sheets_forward(record))) {
        Ok(bytes) => bytes,
        Err(_) => native::encode(&saved(record.clone())).map_err(|e| failed("adopt: encode", e))?,
    };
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

/// `record` with each open shell's faces used forward. A sheet face has the same region on both
/// sides, so the side an open shell uses it on says nothing scx keeps (scx's sheet face has its
/// one shell on both sides), and `scx_import_sc` builds only a forward one (it refuses one used
/// backward, `BuildCause::BackwardSheetFace`). The held body keeps the record as it was.
fn sheets_forward(record: &Record) -> Record {
    use solidcraft_kernel_api::record::brep::{Loop, Shell};
    let mut out = record.clone();
    for shell in &mut out.shells {
        let Shell::Faces { faces, .. } = shell else { continue };
        if faces.iter().all(|f| f.forward) {
            continue;
        }
        // Closed: every edge its faces use is used at least twice among them.
        let mut count: HashMap<u32, usize> = HashMap::new();
        for f in faces.iter() {
            for l in record.faces.get(f.face as usize).map(|f| f.loops.as_slice()).unwrap_or_default() {
                if let Loop::Edges { edges } = l {
                    for e in edges {
                        *count.entry(e.edge).or_default() += 1;
                    }
                }
            }
        }
        if count.values().all(|n| *n >= 2) {
            continue;
        }
        for f in faces.iter_mut() {
            f.forward = true;
        }
    }
    out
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
    scx_of(body).map_or_else(Vec::new, |b| {
        b.faces().map(|f| format!("{:?}", f.surface()).split([' ', '{', '(']).next().unwrap_or_default().to_owned()).collect()
    })
}
