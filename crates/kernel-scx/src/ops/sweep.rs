//! Sweeps and lofts: sweep along a path, helical sweep, lofts between sections, lofts to a point.
//!
//! Each function answers the `HeldKernel`/`HeldBody` method of its name; `None` falls back to
//! solidcore (counted). Bodies made from profiles carry the history solidcore's give theirs (in its
//! builders' vocabulary): each wall from the profile segments it is swept from
//! ([`FaceOrigin::Profile`], numbered outer loop then holes), the caps ([`FaceOrigin::Cap`]), read
//! straight from scx's typed record of the faces by role.
//!
//! - [`sweep`]: `scx_make::sweep` along a path of lines and arcs, the profile square to the path
//!   at its start (any twist, end scale and orientation are scx's laws; rails are its `Rails`).
//! - [`sweep_helix`]: `scx_make::screw` about the helix's axis.
//! - [`loft`], [`loft_to_point`]: `scx_make::loft::loft` / `loft_to_point` through the sections,
//!   where each section keeps its segments (no pairing), so every wall's segments are known.
//! - [`loft_regions`] with no holes is [`loft`]; [`loft_to_point_tangent`] has no scx counterpart.

mod section;

use crate::gaps::{Gap, unported};
use std::collections::HashMap;
use std::sync::Arc;

use scx_brep::FaceId;
use scx_num::frame::Frame;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::record::brep::history::{Change, EdgeOrigin, FaceOrigin, FaceProv};
use solidcraft_kernel_api::{BackendError, HeldBody, HeldHistory, Loop2, PathSpan, Plane, Region2, SweepOrientation};

use crate::{ScxBody, ScxKernel, held, with_cx};

use section::{Into2, frame_on, loop_bases, normal};

fn p3(v: solidcraft_kernel_api::Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn v3(v: solidcraft_kernel_api::Vec3) -> XVec3 {
    XVec3::new(v.x, v.y, v.z)
}

/// The roles of a made body's faces: what each scx face was swept or lofted from.
#[derive(Default)]
struct Roles(HashMap<FaceId, Vec<FaceOrigin>>);

impl Roles {
    fn cap(&mut self, f: Option<FaceId>, end: bool) {
        if let Some(f) = f {
            self.0.entry(f).or_default().push(FaceOrigin::Cap { end });
        }
    }

    fn wall(&mut self, f: FaceId, segment: usize) {
        self.0.entry(f).or_default().push(FaceOrigin::Profile { segment });
    }

    /// `body` held, with the history of a body made from no operands: each record face's role.
    /// A face scx made that no role names is refused: the body is not the sweep's.
    fn held(self, body: scx_brep::Brep) -> Result<Arc<dyn HeldBody>, BackendError> {
        procedural_refused(&body)?;
        self.held_as(ScxBody::hold(body)?)
    }

    fn held_as(self, mut b: ScxBody) -> Result<Arc<dyn HeldBody>, BackendError> {
        let mut faces = Vec::with_capacity(b.face_of_record.len());
        for (i, f) in b.face_of_record.iter().enumerate() {
            let mut origins = f.and_then(|f| self.0.get(&f)).cloned().unwrap_or_default();
            if origins.is_empty() {
                return Err(BackendError::Failed(format!("scx: record face {i} ({f:?}) has no role in scx's record of the faces")));
            }
            origins.sort_unstable();
            origins.dedup();
            faces.push((i as u64, FaceProv { origins, change: Change::Generated }));
        }
        let edges = (0..b.edge_of_record.len()).map(|j| (j as u64, Vec::<EdgeOrigin>::new())).collect();
        b.history = Some(HeldHistory { operands: 0, faces, edges });
        Ok(held(b))
    }
}

/// A body with procedural walls (a screw's, a twisted or scaled sweep's) is refused: the record
/// holds such a wall only as its NURBS net, and solidcore's later operations and checks on that
/// net fail where solidcore's own `Sweep` surface passes (threads, coils, twisted cuts in the
/// kernel rig). scx exposing the sweep's definition, so the record can hold it as solidcore
/// does, lifts this.
fn procedural_refused(body: &scx_brep::Brep) -> Result<(), BackendError> {
    if body.faces().any(|f| matches!(f.surface(), scx_surface::Surface::Procedural(_))) {
        return Err(unported(
            Gap::ProceduralDefinition,
            "a swept wall scx holds as a procedural surface: the record would hold only its NURBS net (scx does not expose the sweep's definition)",
        ));
    }
    Ok(())
}

/// An scx constructor's refusal, named for the gap list.
fn refused(what: &str, e: impl std::fmt::Display) -> BackendError {
    unported(Gap::ScxRefuses, format!("{what}: {e}"))
}

/// A sweep path as scx's pieces: lines and arcs (a free-form piece has no scx path piece).
fn pieces(path: &[PathSpan]) -> Result<Vec<scx_make::Piece>, BackendError> {
    let mut out = Vec::with_capacity(path.len());
    for s in path {
        out.push(match s {
            PathSpan::Line { a, b } => scx_make::Piece::Line { from: p3(*a), to: p3(*b) },
            PathSpan::Arc { a, center, axis, angle } => {
                let k = v3(*axis).normalized().ok_or_else(|| BackendError::Invalid("scx: a path arc's axis has no direction".into()))?;
                let (k, angle) = if *angle < 0.0 { (-k, -angle) } else { (k, *angle) };
                scx_make::Piece::Arc { centre: p3(*center), axis: k, start: p3(*a), angle }
            }
            PathSpan::Curve { seg, .. } => {
                return Err(unported(Gap::FreeFormPath, format!(
                    "scx_make::Path takes lines, arcs and helices only: a path piece that is a sketch {} has no scx path piece (a free-form path sweep)",
                    match seg {
                        solidcraft_kernel_api::Seg2::Line { .. } => "line",
                        solidcraft_kernel_api::Seg2::Arc { .. } => "arc",
                        solidcraft_kernel_api::Seg2::Cubic { .. } => "cubic",
                        solidcraft_kernel_api::Seg2::Conic { .. } => "conic",
                        solidcraft_kernel_api::Seg2::Bezier { .. } => "Bézier",
                    }
                )));
            }
            PathSpan::Bezier(_) => {
                return Err(unported(Gap::FreeFormPath, "scx_make::Path takes lines, arcs and helices only: a rational Bézier path piece (a free-form path sweep)"));
            }
        });
    }
    Ok(out)
}

/// SolidCraft's least crossing angle of a parallel profile's path with its plane (5°), and least
/// sine between the path and an orientation direction (1e-3): scx takes them as the caller's.
const LEAST_CROSSING: f64 = 5.0 * std::f64::consts::PI / 180.0;
const LEAST_SINE: f64 = 1e-3;

/// A rail polyline as scx's rail.
fn rail(points: &[solidcraft_kernel_api::Vec3]) -> Result<scx_make::Rail, BackendError> {
    match points {
        [a, b] => Ok(scx_make::Rail::Line { from: p3(*a), to: p3(*b) }),
        _ if points.len() > 2 => {
            // A polyline: the degree-1 NURBS curve through its points, on their chord lengths.
            let mut at = vec![0.0];
            for w in points.windows(2) {
                if let [a, b] = w {
                    let step = (v3(*b) - v3(*a)).length();
                    at.push(at.last().copied().unwrap_or(0.0) + step);
                }
            }
            let total = at.last().copied().unwrap_or(0.0);
            if !(total > 0.0 && total.is_finite()) {
                return Err(BackendError::Invalid("scx: a rail of no length".into()));
            }
            let mut knots = vec![0.0];
            knots.extend(at.iter().map(|t| t / total));
            knots.push(1.0);
            let knots = scx_nurbs::KnotVector::new(1, knots).map_err(|e| refused("scx_nurbs::KnotVector::new (a polyline rail)", e))?;
            let curve = scx_nurbs::NurbsCurve::new(knots, points.iter().map(|p| [p.x, p.y, p.z]).collect(), None)
                .map_err(|e| refused("scx_nurbs::NurbsCurve::new (a polyline rail)", e))?;
            Ok(scx_make::Rail::Nurbs(Arc::new(curve)))
        }
        _ => Err(BackendError::Invalid("scx: a rail needs two points at least".into())),
    }
}

/// How the sweep places its profile, as scx's frame.
fn path_frame(options: &solidcraft_kernel_api::SweepOptions) -> Result<scx_make::PathFrame, BackendError> {
    if !options.rails.is_empty() {
        let rails = match options.rails.as_slice() {
            [a] => scx_make::Rails::One(rail(a)?),
            [a, b] => scx_make::Rails::Two(rail(a)?, rail(b)?),
            _ => return Err(BackendError::Invalid(format!("scx: a sweep takes one or two rails, not {}", options.rails.len()))),
        };
        if options.twist != 0.0 || options.scale != 1.0 || options.orientation != SweepOrientation::Perpendicular {
            return Err(unported(
                Gap::SweepFrames,
                "scx_make::PathFrame holds rails or shape laws, never both: rails with a twist, an end scale or an orientation",
            ));
        }
        let fit = match options.rail_fit {
            solidcraft_kernel_api::RailFit::Scale => scx_make::RailFit::Scale,
            solidcraft_kernel_api::RailFit::Stretch => scx_make::RailFit::Stretch,
        };
        return Ok(scx_make::PathFrame::Railed { rails, fit });
    }
    let orientation = match options.orientation {
        SweepOrientation::Perpendicular => scx_make::Orientation::Perpendicular,
        SweepOrientation::Parallel => scx_make::Orientation::Parallel { least_crossing: LEAST_CROSSING },
        SweepOrientation::Direction(d) => scx_make::Orientation::Direction {
            along: v3(d).normalized().ok_or_else(|| BackendError::Invalid("scx: an orientation direction of no length".into()))?,
            least_sine: LEAST_SINE,
        },
    };
    Ok(scx_make::PathFrame::Shaped(scx_make::Shape { orientation, twist: options.twist, end_scale: options.scale }))
}

pub(crate) fn sweep(
    k: &ScxKernel,
    plane: &Plane,
    region: &Region2,
    path: &[PathSpan],
    options: &solidcraft_kernel_api::SweepOptions,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = k;
    Some(sweep_on_scx(plane, region, path, options))
}

fn sweep_on_scx(
    plane: &Plane,
    region: &Region2,
    path: &[PathSpan],
    options: &solidcraft_kernel_api::SweepOptions,
) -> Result<Arc<dyn HeldBody>, BackendError> {
    if path.is_empty() || path.len() > 1000 {
        return Err(BackendError::Invalid("scx: the path needs 1…1000 segments".into()));
    }
    let frame_kind = path_frame(options)?;
    let pieces = pieces(path)?;
    let n = normal(plane).ok_or_else(|| BackendError::Invalid("scx: the profile's plane is degenerate".into()))?;
    with_cx(|cx| {
        let res = cx.doc.resolution();
        let route = scx_make::Path::new(&pieces, res).map_err(|e| refused("scx_make::Path::new", e))?;
        // The path's start and its direction there: scx draws the profile at the start, square to
        // the path (a perpendicular sweep) in a frame whose z is the start's tangent.
        let (start, t0) = match pieces.first() {
            Some(scx_make::Piece::Line { from, to }) => (*from, (*to - *from).normalized()),
            Some(scx_make::Piece::Arc { centre, axis, start, .. }) => {
                let r = *start - *centre;
                (*start, axis.as_vec().cross(r).normalized())
            }
            _ => return Err(BackendError::Invalid("scx: the path has no first piece".into())),
        };
        let t0 = *t0.ok_or_else(|| BackendError::Invalid("scx: the path has no direction at its start".into()))?;
        let size = path_size(&pieces);
        let off = (start - section::world(plane, solidcraft_kernel_api::Vec2::ZERO)).dot(n);
        if off.abs() > (size * 1e-9).max(1e-9) {
            return Err(unported(
                Gap::Sweeps,
                "scx_make::sweep draws the profile at the path's start: a profile drawn part way along the path, or beside it (solidcore carries it back to the start first: adapter work)",
            ));
        }
        let parallel = matches!(options.orientation, SweepOrientation::Parallel) && options.rails.is_empty();
        let z = if parallel {
            // A parallel profile is not turned: its frame is its own plane's.
            n
        } else {
            let lean = n.dot(t0);
            if lean.abs() < 1.0 - 1e-9 {
                return Err(unported(
                    Gap::ObliqueProfile,
                    format!(
                        "scx_make::sweep takes a profile square to the path at its start: this one leans {:.3}° off it (SMLib sweeps an oblique profile)",
                        lean.abs().clamp(0.0, 1.0).acos().to_degrees()
                    ),
                ));
            }
            t0
        };
        let frame = frame_on(plane, start, z, region.loops())?;
        let profile = Into2::new(plane, &frame)?.region(region, true, res)?;
        let made = scx_make::sweep(&profile, &frame, &route, &frame_kind, cx).map_err(|e| refused("scx_make::sweep", e))?;
        let mut roles = Roles::default();
        roles.cap(made.faces.start, false);
        roles.cap(made.faces.end, true);
        let bases = loop_bases(region.loops());
        for piece in &made.faces.walls {
            for (l, walls) in piece.iter().enumerate() {
                let base =
                    bases.get(l).copied().ok_or_else(|| BackendError::Failed(format!("scx: sweep wall of loop {l}, which the profile has not")))?;
                for (s, wall) in walls.iter().enumerate() {
                    match *wall {
                        // A buried wall (a bend's inside past its axis) has no face of the body.
                        scx_make::Wall::OnAxis | scx_make::Wall::Buried => {}
                        scx_make::Wall::Face(f) => roles.wall(f, base + s),
                        scx_make::Wall::Split { before, after } => {
                            roles.wall(before, base + s);
                            roles.wall(after, base + s);
                        }
                    }
                }
            }
        }
        roles.held(made.body)
    })
}

/// The size of a path: the most any of its points lies from the origin, and its pieces' reach.
fn path_size(pieces: &[scx_make::Piece]) -> f64 {
    pieces
        .iter()
        .map(|p| match *p {
            scx_make::Piece::Line { from, to } => from.to_vec().length().max(to.to_vec().length()),
            scx_make::Piece::Arc { centre, start, .. } | scx_make::Piece::Helix { centre, start, .. } => {
                centre.to_vec().length() + (start - centre).length()
            }
        })
        .fold(0.0, f64::max)
}

pub(crate) fn sweep_helix(
    k: &ScxKernel,
    plane: &Plane,
    region: &Region2,
    helix: &solidcraft_kernel_api::Helix<'_>,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = k;
    Some(helix_on_scx(plane, region, helix))
}

fn helix_on_scx(plane: &Plane, region: &Region2, helix: &solidcraft_kernel_api::Helix<'_>) -> Result<Arc<dyn HeldBody>, BackendError> {
    let n = normal(plane).ok_or_else(|| BackendError::Invalid("scx: the profile's plane is degenerate".into()))?;
    if !(helix.turns.is_finite() && helix.turns > 0.0 && helix.pitch.is_finite()) {
        return Err(BackendError::Invalid("scx: helix: the turns must be above 0 and the pitch finite".into()));
    }
    let law = match helix.law {
        None => Vec::new(),
        Some(law) => law.iter().map(|&(turn, offset)| scx_make::LawPoint { turn, offset }).collect(),
    };
    let motion = scx_make::Screw {
        pitch: helix.pitch,
        turns: helix.turns,
        law,
        walls: if helix.continuous_flanks { scx_make::Walls::Joined } else { scx_make::Walls::Pieces },
    };
    let axis = scx_make::ScrewAxis { origin: p3(helix.origin), direction: v3(helix.axis) };
    // Solidcore sweeps the region's outer loop alone.
    let outer = [&region.outer];
    let frame = frame_on(plane, section::world(plane, solidcraft_kernel_api::Vec2::ZERO), n, outer)?;
    with_cx(|cx| {
        let res = cx.doc.resolution();
        let profile = Into2::new(plane, &frame)?.region(region, false, res)?;
        let made = scx_make::screw(&profile, &frame, axis, &motion, cx).map_err(|e| refused("scx_make::screw", e))?;
        let mut roles = Roles::default();
        for f in &made.faces.start {
            roles.cap(Some(*f), false);
        }
        for f in &made.faces.end {
            roles.cap(Some(*f), true);
        }
        for (l, segs) in made.faces.walls.iter().enumerate() {
            if l > 0 {
                return Err(BackendError::Failed("scx: a screw wall of a hole the profile was not given".into()));
            }
            for (s, faces) in segs.iter().enumerate() {
                for f in faces {
                    roles.wall(*f, s);
                }
            }
        }
        // The walls are procedural screw sweeps: the record holds each as its NURBS net, as
        // scx's own STEP writer writes it.
        procedural_refused(&made.body)?;
        roles.held_as(ScxBody::hold_with_nets(made.body)?)
    })
}

/// A section loop on its plane as an scx loft section, in the plane's own frame (z its normal).
fn loft_section(plane: &Plane, lp: &Loop2) -> Result<scx_make::loft::Section, BackendError> {
    let n = normal(plane).ok_or_else(|| BackendError::Invalid("scx: a section's plane is degenerate".into()))?;
    let frame: Frame = frame_on(plane, section::world(plane, solidcraft_kernel_api::Vec2::ZERO), n, [lp])?;
    Ok(scx_make::loft::Section::new(frame, Into2::new(plane, &frame)?.segments(lp)?))
}

/// The walls of a loft through sections that keep their segments: wall `j` from segment `j` of
/// every section (numbered section after section). Refused unless every section has as many
/// segments as there are walls, which is when scx's pairing left them as given.
fn loft_walls(roles: &mut Roles, walls: &[FaceId], counts: &[usize]) -> Result<(), BackendError> {
    if counts.iter().any(|&c| c != walls.len()) {
        return Err(unported(
            Gap::LoftWallMap,
            format!(
                "scx_make::loft paired sections of {counts:?} segments into {} walls: LoftFaces names a wall by its matched segment, not by the segments of each section it came from",
                walls.len()
            ),
        ));
    }
    for (j, f) in walls.iter().enumerate() {
        let mut base = 0;
        for c in counts {
            roles.wall(*f, base + j);
            base += c;
        }
    }
    Ok(())
}

pub(crate) fn loft_regions(k: &ScxKernel, sections: &[(Plane, Region2)]) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    if sections.iter().any(|(_, r)| !r.holes.is_empty()) {
        return Some(Err(unported(Gap::LoftHoles, "a loft through sections with holes: scx_make::loft::loft_capped_loops")));
    }
    let loops: Vec<(Plane, Loop2)> = sections.iter().map(|(p, r)| (*p, r.outer.clone())).collect();
    loft(k, &loops, &[], solidcraft_kernel_api::RailFit::Scale)
}

pub(crate) fn loft_to_point(
    k: &ScxKernel,
    plane: &Plane,
    section: &Loop2,
    apex: solidcraft_kernel_api::Vec3,
    rails: &[Vec<solidcraft_kernel_api::Vec3>],
    fit: solidcraft_kernel_api::RailFit,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, fit);
    if !rails.is_empty() {
        return Some(Err(unported(
            Gap::Sweeps,
            "scx_make::loft::loft_rails_to_point takes NURBS rails: a loft to a point along polyline rails (adapter work)",
        )));
    }
    Some((|| {
        let s = loft_section(plane, section)?;
        with_cx(|cx| {
            let made = scx_make::loft::loft_to_point(&[s], p3(apex), scx_make::loft::LoftEnd::Free, cx)
                .map_err(|e| refused("scx_make::loft::loft_to_point", e))?;
            let mut roles = Roles::default();
            roles.cap(made.faces.start, false);
            roles.cap(made.faces.end, true);
            loft_walls(&mut roles, &made.faces.walls, &[section.segs.len()])?;
            roles.held(made.body)
        })
    })())
}

pub(crate) fn loft_to_point_tangent(
    k: &ScxKernel,
    plane: &Plane,
    section: &Loop2,
    apex: solidcraft_kernel_api::Vec3,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    // scx's loft to a point conditions the start only (`LoftEnd`): there is no apex reached
    // tangent to a plane (a dome).
    let _ = (k, plane, section, apex);
    Some(Err(unported(Gap::LoftToPointTangent, "a dome loft: scx_make::loft::loft_to_point_tangent")))
}

pub(crate) fn loft(
    k: &ScxKernel,
    sections: &[(Plane, Loop2)],
    rails: &[Vec<solidcraft_kernel_api::Vec3>],
    fit: solidcraft_kernel_api::RailFit,
) -> Option<Result<Arc<dyn HeldBody>, BackendError>> {
    let _ = (k, fit);
    if !rails.is_empty() {
        return Some(Err(unported(Gap::Sweeps, "scx_make::loft::loft_rails takes NURBS rails: a loft along polyline rails (adapter work)")));
    }
    Some((|| {
        let made_sections = sections.iter().map(|(p, l)| loft_section(p, l)).collect::<Result<Vec<_>, _>>()?;
        with_cx(|cx| {
            let made = scx_make::loft::loft(&made_sections, &scx_make::loft::Loft::new(), cx).map_err(|e| refused("scx_make::loft::loft", e))?;
            let mut roles = Roles::default();
            roles.cap(made.faces.start, false);
            roles.cap(made.faces.end, true);
            let counts: Vec<usize> = sections.iter().map(|(_, l)| l.segs.len()).collect();
            loft_walls(&mut roles, &made.faces.walls, &counts)?;
            roles.held(made.body)
        })
    })())
}
