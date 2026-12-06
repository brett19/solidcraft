//! Splits and trims: split faces, split a body by a plane/face/curves/sheet, trim and keep.
//!
//! Each function answers the `HeldKernel`/`HeldBody` method of its name; `None` falls back to
//! solidcore (counted).
//!
//! - **Split faces** is `scx_boolean::split_faces` with one unbounded surface per tool: a plane,
//!   the surface of a face of a body scx holds (plane, cylinder, cone, sphere), a sketch line
//!   swept (its plane) or a whole sketch circle swept square to its sketch (its cylinder).
//!   Bounded sheets (several segments to a curve, open arcs, 3D curves) wait: see
//!   [`face_tools`].
//! - **Split body** is `scx_boolean::split`: one body holding both sides as solid regions,
//!   walls between them. Each solid region (a lump of one side) is taken out as a body of its
//!   own ([`part`]), back regions first as solidcore orders them.
//! - **By a sheet** (split by faces of a surface body, where it cuts) is `split` with
//!   `Tool::Sheet`. scx holds no sheet yet (the exporter writes solids only), so the router
//!   never hands one over; the code is here for when it does.
//! - **Trim and keep** makes a sheet, which the exporter cannot write yet: refused.

use crate::scx::gaps::{Gap, unported};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use scx_boolean::{BooleanError, SplitRefusal, Tool};
use scx_brep::{Brep, Document, EdgeId, FaceId, FaceSide, RegionId, ShellId, ShellRecord, VertexId};
use scx_num::frame::{Frame, Sense};
use scx_num::units::Length;
use scx_surface::{Cylinder, Plane as XPlane, Surface};
use solidcraft_kernel_api::{BackendError, HeldBody, HeldSplitTool, Seg2};
use solidcraft_geom::{PlaneGeom as _, Vec3Geom as _};

use crate::scx::{ScxBody, ScxKernel, arr, failed, made, ours, point, vector, with_cx};

/// An scx error of a split as the router reads it: what scx does not answer yet as
/// `Unsupported` (its text a gap), the rest as failures.
fn scx_error(stage: &str, e: &BooleanError) -> BackendError {
    match e {
        BooleanError::Unsupported(_) => unported(Gap::ScxRefuses, format!("{stage}: {e}")),
        _ => failed(stage, e),
    }
}

/// The scx face of face index `face` of `b`.
fn scx_face(b: &ScxBody, face: u64) -> Result<FaceId, BackendError> {
    usize::try_from(face)
        .ok()
        .and_then(|i| b.ids().faces.get(i).copied())
        .ok_or_else(|| BackendError::Invalid(format!("no face {face}")))
}

/// Whether every face of `b` has material on one side only and some region is solid.
fn is_solid(b: &Brep) -> bool {
    b.regions().any(|r| r.is_solid())
        && b.faces().all(|f| f.shell(FaceSide::Front).region().is_solid() != f.shell(FaceSide::Back).region().is_solid())
}

/// A SolidCraft plane as scx's, its normal the plane's.
fn plane_of(p: &solidcraft_kernel_api::Plane) -> Result<XPlane, BackendError> {
    let n = p.normal();
    Frame::new(point(arr(p.origin)), vector(arr(n)), vector(arr(p.x)))
        .map(XPlane::new)
        .ok_or_else(|| BackendError::Invalid("a split plane with no normal".into()))
}

/// The direction a sketch tool is swept along: `along`, turned to the sketch normal's side, or
/// the normal (solidcore's `sweep_of`).
fn sweep_of(plane: &solidcraft_kernel_api::Plane, along: Option<solidcraft_kernel_api::Vec3>) -> Result<solidcraft_kernel_api::Vec3, BackendError> {
    let n = plane.normal().normalized().ok_or_else(|| BackendError::Invalid("a sketch plane with no normal".into()))?;
    let Some(d) = along else { return Ok(n) };
    let d =
        d.normalized().filter(|d| d.is_finite()).ok_or_else(|| BackendError::Invalid("the projection direction must be a nonzero vector".into()))?;
    if d.dot(n).abs() < 1e-6 {
        return Err(BackendError::Invalid("the projection direction runs along the sketch plane".into()));
    }
    Ok(if d.dot(n) < 0.0 { d * -1.0 } else { d })
}

/// One sketch curve swept along `sweep` as one unbounded surface, its front the curve's left
/// (the sweep crossed with the curve's direction), as solidcore's `curve_patches` makes it: a
/// lone line is its plane (an open curve runs on past its ends), a whole circle swept square to
/// its sketch is its cylinder. `None` for any other curve: it is a bounded sheet.
fn curve_surface(plane: &solidcraft_kernel_api::Plane, chain: &[Seg2], sweep: solidcraft_kernel_api::Vec3) -> Result<Option<Surface>, BackendError> {
    match chain {
        [Seg2::Line { a, b }] => {
            let (wa, wb) = (plane.to_world(*a), plane.to_world(*b));
            let d = (wb - wa).normalized().ok_or_else(|| BackendError::Invalid("a zero-length split line".into()))?;
            let n = sweep.cross(d);
            Ok(Frame::new(point(arr(wa)), vector(arr(n)), vector(arr(sweep))).map(|f| Surface::Plane(XPlane::new(f))))
        }
        [Seg2::Arc { center, radius, sweep: turn, .. }] if (turn.abs() - std::f64::consts::TAU).abs() < 1e-9 => {
            let n = plane.normal().normalized().ok_or_else(|| BackendError::Invalid("a sketch plane with no normal".into()))?;
            if sweep.dot(n) < 1.0 - 1e-12 {
                return Ok(None);
            }
            // The left of a counter-clockwise circle (seen along the sweep) is its inside: the
            // cylinder's front faces in, so it is reversed; a clockwise one faces out.
            let sense = if *turn > 0.0 { Sense::Reversed } else { Sense::Forward };
            let f = Frame::new(point(arr(plane.to_world(*center))), vector(arr(n)), vector(arr(plane.x)))
                .ok_or_else(|| BackendError::Invalid("a sketch plane with no normal".into()))?;
            Cylinder::new(f, Length::from_mm(*radius), sense)
                .map(|c| Some(Surface::Cylinder(c)))
                .map_err(|e| BackendError::Invalid(format!("a split circle: {e}")))
        }
        _ => Ok(None),
    }
}

/// The surfaces `tool` cuts faces with, each unbounded, for `scx_boolean::split_faces`.
fn face_tools(tool: &HeldSplitTool<'_>) -> Result<Vec<Surface>, BackendError> {
    match tool {
        HeldSplitTool::Plane(p) => Ok(vec![Surface::Plane(plane_of(p)?)]),
        HeldSplitTool::Face { body, face } => {
            let t = ours(*body)?;
            let f = scx_face(t, *face)?;
            let s = t.body.face(f).map(|f| f.surface().clone()).ok_or_else(|| BackendError::Invalid(format!("no face {face}")))?;
            Ok(vec![s])
        }
        HeldSplitTool::Curves { plane, curves, along } => {
            let sweep = sweep_of(plane, *along)?;
            curves
                .iter()
                .map(|c| {
                    curve_surface(plane, c, sweep)?.ok_or_else(|| {
                        unported(
                            Gap::CurveSheetTools,
                            "split faces by a sketch curve that is not one line or one whole circle swept square: its sweep is a bounded sheet, and \
                             the adapter builds no sheet from curves yet (scx_boolean::curve_sweep gives the surfaces; a sheet Brep of them is needed for \
                             Tool::Sheet)",
                        )
                    })
                })
                .collect()
        }
        HeldSplitTool::Curves3d { .. } => Err(unported(
            Gap::CurveSheetTools,
            "split faces by 3D curves: scx_boolean::curve_sweep gives each piece's surface, but nothing assembles them into the sheet Tool::Sheet takes",
        )),
    }
}

pub(crate) fn split_faces(
    k: &ScxKernel,
    body: &dyn HeldBody,
    faces: &[u64],
    tool: &HeldSplitTool<'_>,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = k;
    Some((|| {
        let b = ours(body)?;
        let asked: Vec<FaceId> = faces.iter().map(|&f| scx_face(b, f)).collect::<Result<_, _>>()?;
        let surfaces = face_tools(tool)?;
        let tools: Vec<Tool<'_>> = surfaces.iter().map(Tool::Surface).collect();
        let done = with_cx(|cx| scx_boolean::split_faces(&b.body, &asked, &tools, cx)).map_err(|e| scx_error("split_faces", &e))?;
        // Solidcore refuses a listed face the tool misses; so does this (the router then asks
        // solidcore, which leaves it whole where the caller allows that).
        for (&f, &id) in asked.iter().zip(faces) {
            let pieces = done
                .body
                .faces()
                .filter(|g| g.id() == f || done.changes.faces.origins(g.id()).is_some_and(|o| o.contains(scx_brep::Origin::Face(f))))
                .count();
            if pieces < 2 {
                return Err(BackendError::Invalid(format!("the tool does not cross face {id}")));
            }
        }
        made(done.body, &done.changes, &[b])
    })())
}

/// The scx tool of a body split by `tool`, or why scx cannot take it.
fn body_tool(tool: &HeldSplitTool<'_>) -> Result<Surface, BackendError> {
    match tool {
        HeldSplitTool::Plane(p) => Ok(Surface::Plane(plane_of(p)?)),
        HeldSplitTool::Face { body, face } => {
            let t = ours(*body)?;
            if !is_solid(&t.body) {
                return Err(unported(
                    Gap::Splits,
                    "split body by a face of a surface body: solidcore's smooth-sheet and whole-sheet rules (splitface::split_body) are not ported to the adapter",
                ));
            }
            let f = scx_face(t, *face)?;
            let f = t.body.face(f).ok_or_else(|| BackendError::Invalid(format!("no face {face}")))?;
            let Surface::Plane(p) = f.surface() else {
                return Err(unported(
                    Gap::SplitBySurface,
                    format!(
                        "split body by a face's {:?} surface extended: scx_boolean::split takes a plane only (SplitUnsupported::Surface)",
                        scx_surface::SurfaceKind::of(f.surface())
                    ),
                ));
            };
            // The tool's front is the face's outside: the plane's normal where the front of the
            // face is void.
            if f.shell(FaceSide::Front).region().is_solid() {
                let fr = p.frame();
                let flipped = Frame::new(fr.origin(), -fr.z().as_vec(), fr.x().as_vec()).ok_or_else(|| failed("split body", "a face's frame"))?;
                Ok(Surface::Plane(XPlane::new(flipped)))
            } else {
                Ok(Surface::Plane(*p))
            }
        }
        HeldSplitTool::Curves { plane, curves, along } => {
            let sweep = sweep_of(plane, *along)?;
            match curves {
                [c] => match curve_surface(plane, c, sweep)? {
                    Some(s @ Surface::Plane(_)) => Ok(s),
                    _ => Err(BackendError::Invalid("a body is split by a plane, a face or one sketch line".into())),
                },
                _ => Err(BackendError::Invalid("a body is split by a plane, a face or one sketch line".into())),
            }
        }
        HeldSplitTool::Curves3d { .. } => Err(BackendError::Invalid("a body is split by a plane, a face or one sketch line".into())),
    }
}

pub(crate) fn split_body(k: &ScxKernel, body: &dyn HeldBody, tool: &HeldSplitTool<'_>) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = k;
    Some((|| {
        let b = ours(body)?;
        let surface = body_tool(tool)?;
        let sides = with_cx(|cx| scx_boolean::split(&b.body, &Tool::Surface(&surface), cx)).map_err(|e| scx_error("split", &e))?;
        parts(b, sides, true)
    })())
}

/// The sheet tool `sheet`'s face `face` names, both checked.
fn sheet_tool(sheet: &dyn HeldBody, face: u64) -> Result<(&ScxBody, FaceId), BackendError> {
    let s = ours(sheet)?;
    let f = scx_face(s, face)?;
    Ok((s, f))
}

pub(crate) fn split_body_by_faces(
    k: &ScxKernel,
    body: &dyn HeldBody,
    sheet: &dyn HeldBody,
    face: u64,
    faces: &[u64],
) -> Option<Result<Vec<Arc<dyn HeldBody>>, BackendError>> {
    let _ = k;
    Some((|| {
        let b = ours(body)?;
        let (s, facing) = sheet_tool(sheet, face)?;
        let mut picked: BTreeSet<FaceId> = faces.iter().map(|&f| scx_face(s, f)).collect::<Result<_, _>>()?;
        picked.insert(facing);
        if picked.len() != s.body.faces().len() {
            return Err(unported(
                Gap::Splits,
                "split body by some faces of a surface body: the adapter has no sheet of those faces alone to hand scx_boolean::split as Tool::Sheet",
            ));
        }
        let sides = with_cx(|cx| scx_boolean::split(&b.body, &Tool::Sheet { sheet: &s.body, facing }, cx)).map_err(|e| match e {
            BooleanError::Refused(scx_boolean::BooleanRefusal::Split(SplitRefusal::DoesNotDivide)) => {
                BackendError::Invalid("the tool faces do not cut the body through".into())
            }
            e => scx_error("split by sheet", &e),
        })?;
        parts(b, sides, false)
    })())
}

pub(crate) fn split_body_by_sheet_where_it_cuts(
    k: &ScxKernel,
    body: &dyn HeldBody,
    sheet: &dyn HeldBody,
    face: u64,
) -> Option<Result<Option<Vec<Arc<dyn HeldBody>>>, BackendError>> {
    let _ = k;
    Some((|| {
        let b = ours(body)?;
        let (s, facing) = sheet_tool(sheet, face)?;
        if is_solid(&s.body) {
            return Err(BackendError::Invalid("a solid cannot split as a whole surface body".into()));
        }
        match with_cx(|cx| scx_boolean::split(&b.body, &Tool::Sheet { sheet: &s.body, facing }, cx)) {
            Err(BooleanError::Refused(scx_boolean::BooleanRefusal::Split(SplitRefusal::DoesNotDivide))) => Ok(None),
            Err(e) => Err(scx_error("split by sheet", &e)),
            Ok(sides) => parts(b, sides, false).map(Some),
        }
    })())
}

pub(crate) fn trim_keep(
    k: &ScxKernel,
    body: &dyn HeldBody,
    tool: &HeldSplitTool<'_>,
    keep: solidcraft_kernel_api::TrimKeep<'_>,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, body, tool, keep);
    Some(Err(unported(
        Gap::TrimKeep,
        "trim and keep makes a sheet, and the adapter's exporter (exact.rs) writes solids only; scx_boolean::trim also wants the tool as a sheet Brep \
         (a plane or swept curves made into one) and keeps only the regions the points pick (TrimKeep::Side keeps every piece on a side)",
    )))
}

/// The parts of a split, held, each with its history over `[b]`: the back side's regions
/// first, then the front's, each a body of its own. A tool that leaves one side empty leaves the
/// body whole (with `whole_when_missed`), or is refused.
fn parts(b: &ScxBody, sides: scx_boolean::Sides, whole_when_missed: bool) -> Result<Vec<Arc<dyn HeldBody>>, BackendError> {
    let scx_boolean::Sides { done, front, back } = sides;
    if front.is_empty() || back.is_empty() {
        if !whole_when_missed {
            return Err(BackendError::Invalid("the tool does not cut the body through".into()));
        }
        return Ok(vec![made(done.body, &done.changes, &[b])?]);
    }
    let doc = Document::with_resolution(done.body.resolution());
    back.iter()
        .chain(&front)
        .map(|&r| {
            let piece = part(&done.body, r, &doc)?;
            made(piece, &done.changes, &[b])
        })
        .collect()
}

/// The solid region `keep` of `body` as a body of its own: every face with `keep` on neither
/// side gone (with the edges and vertices only they used), the other solid regions and the
/// voids they opened to the outside gone, and a face between `keep` and a region gone turned to
/// face the outside. Every id kept keeps its number, so the split's changes still say where
/// each face came from. scx has no call for this (a split holds both sides in one body).
fn part(body: &Brep, keep: RegionId, doc: &Document) -> Result<Brep, BackendError> {
    let stage = "split: one side as a body";
    if body.shells().any(|s| !s.record().wires.is_empty() || !s.record().lone_vertices.is_empty()) {
        return Err(unported(Gap::SheetsAndWires, "split: a body with wire edges or lone vertices (the adapter takes one side out of solids alone)"));
    }
    let region_of = |s: ShellId| body.shell(s).map(|s| s.region().id());
    let kept_face = |f: scx_brep::Face<'_>| f.shell(FaceSide::Front).region().id() == keep || f.shell(FaceSide::Back).region().id() == keep;
    let gone: BTreeSet<FaceId> = body.faces().filter(|f| !kept_face(*f)).map(|f| f.id()).collect();
    // A void region stays (a cavity of `keep`) when no face of it goes.
    let intact = |r: RegionId| -> bool {
        body.region(r)
            .is_some_and(|reg| !reg.is_solid() && !reg.is_outside() && reg.shells().all(|s| s.faces().all(|(f, _)| !gone.contains(&f.id()))))
    };
    // Each kept face side facing a region that goes: to face the outside, in one outside shell
    // per shell of `keep` it pairs with.
    let mut turned: Vec<(FaceId, usize, ShellId)> = Vec::new();
    let mut outer_of: BTreeMap<ShellId, Option<ShellId>> = BTreeMap::new();
    for f in body.faces().filter(|f| !gone.contains(&f.id())) {
        let sides = f.record().sides;
        let Some(k) = (0..2).find(|&i| region_of(sides[i]) == Some(keep)) else { continue };
        let o = 1 - k;
        let Some(other) = region_of(sides[o]) else { continue };
        if other == keep {
            continue;
        }
        let entry = outer_of.entry(sides[k]).or_insert(None);
        if other == RegionId::OUTSIDE {
            entry.get_or_insert(sides[o]);
        } else if !intact(other) {
            turned.push((f.id(), o, sides[k]));
        }
    }
    let mut d = body.edit();
    let mut shell_for: BTreeMap<ShellId, ShellId> = BTreeMap::new();
    for (&kept, outer) in &outer_of {
        if turned.iter().any(|t| t.2 == kept) {
            let s = match outer {
                Some(s) => *s,
                None => d.add_shell(ShellRecord::new(RegionId::OUTSIDE)).map_err(|e| failed(stage, format!("{e:?}")))?,
            };
            shell_for.insert(kept, s);
        }
    }
    for &(f, side, kept) in &turned {
        let s = shell_for.get(&kept).copied().ok_or_else(|| failed(stage, "no outside shell"))?;
        let rec = d.face_mut(f).ok_or_else(|| failed(stage, "a face went missing"))?;
        if let Some(slot) = rec.sides.get_mut(side) {
            *slot = s;
        }
    }
    // Every other face of the outside shells this side's faces now use is gone or kept: a face
    // still facing another outside shell of the same kept shell is moved onto the chosen one.
    for f in body.faces().filter(|f| !gone.contains(&f.id())) {
        let sides = f.record().sides;
        let Some(k) = (0..2).find(|&i| region_of(sides[i]) == Some(keep)) else { continue };
        let o = 1 - k;
        if let Some(&s) = shell_for.get(&sides[k])
            && region_of(sides[o]) == Some(RegionId::OUTSIDE)
            && sides[o] != s
            && let Some(rec) = d.face_mut(f.id())
            && let Some(slot) = rec.sides.get_mut(o)
        {
            *slot = s;
        }
    }
    let edges_gone: Vec<EdgeId> = body.edges().filter(|e| e.uses().all(|u| gone.contains(&u.face().id()))).map(|e| e.id()).collect();
    let edges_gone_set: BTreeSet<EdgeId> = edges_gone.iter().copied().collect();
    let vertices_gone: Vec<VertexId> = body.vertices().filter(|v| v.edges().all(|e| edges_gone_set.contains(&e.id()))).map(|v| v.id()).collect();
    for f in &gone {
        d.remove_face(*f);
    }
    for e in edges_gone {
        d.remove_edge(e);
    }
    for v in vertices_gone {
        d.remove_vertex(v);
    }
    let used: BTreeSet<ShellId> = d.faces().flat_map(|f| f.record().sides).collect();
    let shells: Vec<ShellId> = d.shells().map(|s| s.id()).filter(|s| !used.contains(s)).collect();
    for s in shells {
        d.remove_shell(s);
    }
    let regions: Vec<RegionId> = body.regions().map(|r| r.id()).filter(|&r| r != RegionId::OUTSIDE && r != keep && !intact(r)).collect();
    for r in regions {
        d.remove_region(r);
    }
    let (piece, _) = d.finish(doc).map_err(|e| failed(stage, e))?;
    Ok(piece)
}
