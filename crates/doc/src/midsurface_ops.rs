//! The midsurface's geometric questions of planes, cylinders and sheets, in the plain arrays the
//! module works in, answered by scx (`scx_bodyq`'s face pairs, joints and sheets, `scx_planar`'s
//! regions). This module converts; scx decides. Every answer that depends on how near is near
//! takes a [`Near`]: a coincidence distance held over a reach (the body's size).

use scx_bodyq as bq;
use scx_num::budget::{Budget, Stop};
use scx_num::units::{Length, Resolution};
use scx_num::vector3d::{Point3, Vec3};
use scx_num::vector2d::Point2;
use solidcraft_values::{Region2, Vec2};

pub(crate) use scx_bodyq::Near;

/// The work one region question may do (scx's budget units).
const WORK: u64 = 1 << 28;

/// A refusal of one of these questions, in scx's words.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Error(String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<bq::BodyqError> for Error {
    fn from(e: bq::BodyqError) -> Self {
        Error(e.to_string())
    }
}

pub(crate) type Result<T> = std::result::Result<T, Error>;

fn fail(what: &str) -> Error {
    Error(what.to_owned())
}

/// `coincidence` mm held over `reach` mm.
pub(crate) fn near(coincidence: f64, reach: f64) -> Result<Near> {
    Ok(Near::new(Length::from_mm(coincidence), Length::from_mm(reach))?)
}

fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn ap(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn av(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

// ---- Face pairs ----

/// A planar face's plane and its outward normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct OutwardPlane {
    pub point: [f64; 3],
    pub outward: [f64; 3],
}

impl OutwardPlane {
    fn x(&self) -> bq::OutwardPlane {
        bq::OutwardPlane { point: p3(self.point), outward: v3(self.outward) }
    }

    fn of(p: &bq::OutwardPlane) -> Self {
        OutwardPlane { point: ap(p.point), outward: av(p.outward) }
    }
}

/// Two planar faces that face each other across material: the wall's thickness, a point of the
/// halfway plane, and the first plane's normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FacingPlanes {
    pub thickness: f64,
    pub mid_point: [f64; 3],
    pub toward_first: [f64; 3],
}

/// The wall between planes `a` and `b`; `None` where they do not face each other across
/// material (tilted, the same way, air or no thicker than coincidence).
pub(crate) fn facing_planes(a: &OutwardPlane, b: &OutwardPlane, near: &Near) -> Result<Option<FacingPlanes>> {
    Ok(match bq::facing_planes(&a.x(), &b.x(), near)? {
        bq::Facing::Pair(f) => Some(FacingPlanes { thickness: f.thickness.mm(), mid_point: ap(f.mid_point), toward_first: av(f.toward_first) }),
        _ => None,
    })
}

/// Two planes tilted apart across material: the draft between them (degrees), their bisector,
/// and the bisector's axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct DraftedPlanes {
    pub draft_degrees: f64,
    pub bisector: OutwardPlane,
    pub x: [f64; 3],
    pub y: [f64; 3],
}

/// The drafted wall between planes `a` and `b`; `None` where they are no such wall (parallel
/// over the reach, or facing the same way).
pub(crate) fn drafted_planes(a: &OutwardPlane, b: &OutwardPlane, near: &Near) -> Result<Option<DraftedPlanes>> {
    Ok(match bq::drafted_planes(&a.x(), &b.x(), near)? {
        bq::Facing::Pair(d) => Some(DraftedPlanes { draft_degrees: d.draft.to_degrees(), bisector: OutwardPlane::of(&d.bisector), x: av(d.x), y: av(d.y) }),
        _ => None,
    })
}

fn drafted(a: &OutwardPlane, b: &OutwardPlane, near: &Near) -> Result<bq::DraftedPlanes> {
    match bq::drafted_planes(&a.x(), &b.x(), near)? {
        bq::Facing::Pair(d) => Ok(d),
        bq::Facing::Apart(why) => Err(Error(format!("the planes are no drafted wall ({why:?})"))),
        _ => Err(fail("the planes are no drafted wall")),
    }
}

/// The drafted wall's thickness between planes `a` and `b` at each of `points`.
pub(crate) fn drafted_thickness(a: &OutwardPlane, b: &OutwardPlane, points: &[[f64; 3]], near: &Near) -> Result<Vec<f64>> {
    let d = drafted(a, b, near)?;
    points.iter().map(|p| Ok(d.thickness(p3(*p))?.mm())).collect()
}

/// How fast the drafted wall's thickness grows, per mm, along each direction.
pub(crate) fn drafted_thickness_gradient(a: &OutwardPlane, b: &OutwardPlane, near: &Near) -> Result<[f64; 3]> {
    Ok(av(drafted(a, b, near)?.gradient()))
}

/// How far apart a drafted wall's region and a neighbour's can stand where they only touch:
/// `thickest` times the draft (radians) over two.
pub(crate) fn drafted_contact_offset(thickest: f64, draft_degrees: f64) -> Result<f64> {
    if !(thickest.is_finite() && draft_degrees.is_finite() && thickest >= 0.0 && draft_degrees >= 0.0) {
        return Err(fail("the thickness and the draft must be finite and not negative"));
    }
    Ok(thickest * draft_degrees.to_radians() * 0.5)
}

/// Plane `p` moved `by` behind itself, against its outward normal.
pub(crate) fn inset(p: &OutwardPlane, by: f64) -> Result<OutwardPlane> {
    Ok(OutwardPlane::of(&p.x().inset(Length::from_mm(by))?))
}

/// A cylindrical face: its axis, radius and which side its material is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CylinderFace {
    pub axis_point: [f64; 3],
    pub axis: [f64; 3],
    pub radius: f64,
    pub material_toward_axis: bool,
}

impl CylinderFace {
    fn x(&self) -> bq::CylinderFace {
        bq::CylinderFace {
            axis_point: p3(self.axis_point),
            axis: v3(self.axis),
            radius: Length::from_mm(self.radius),
            material_toward_axis: self.material_toward_axis,
        }
    }
}

/// Two coaxial cylinders with material between them: the wall's thickness, the halfway radius
/// and the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FacingCylinders {
    pub thickness: f64,
    pub mid_radius: f64,
    pub axis_point: [f64; 3],
    pub axis: [f64; 3],
}

/// The round wall between cylinders `a` and `b`; `None` where they make none.
pub(crate) fn facing_cylinders(a: &CylinderFace, b: &CylinderFace, near: &Near) -> Result<Option<FacingCylinders>> {
    Ok(match bq::facing_cylinders(&a.x(), &b.x(), near)? {
        bq::Facing::Pair(f) => Some(FacingCylinders {
            thickness: f.thickness.mm(),
            mid_radius: f.mid_radius.mm(),
            axis_point: ap(f.axis_point),
            axis: av(f.axis),
        }),
        _ => None,
    })
}

/// Whether a cylinder's material lies toward its axis, from a point of it and the outward normal
/// there.
pub(crate) fn material_toward_axis(axis_point: [f64; 3], axis: [f64; 3], point: [f64; 3], outward: [f64; 3], near: &Near) -> Result<bool> {
    Ok(bq::material_toward_axis(p3(axis_point), v3(axis), p3(point), v3(outward), near)?)
}

/// The directions that stay on a cylinder from a point where a curve runs along `along`: along
/// the axis both ways, then round it both ways where the curve does not run along the axis.
pub(crate) fn round_directions(axis: [f64; 3], along: [f64; 3], near: &Near) -> Result<Vec<[f64; 3]>> {
    let d = bq::round_directions(v3(axis), v3(along), near)?;
    let mut out: Vec<[f64; 3]> = d.axial.iter().map(|v| av(*v)).collect();
    if let Some(round) = d.round {
        out.extend(round.iter().map(|v| av(*v)));
    }
    Ok(out)
}

/// Cylinder `a`'s axial range `range` in cylinder `b`'s axial coordinate.
pub(crate) fn axial_range_in(a: &CylinderFace, b: &CylinderFace, range: [f64; 2]) -> Result<[f64; 2]> {
    let [lo, hi] = bq::axial_range_in(&a.x(), &b.x(), range.map(Length::from_mm))?;
    Ok([lo.mm(), hi.mm()])
}

// ---- Joints ----

/// A line in space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Line {
    pub point: [f64; 3],
    pub direction: [f64; 3],
}

/// Where halfway planes `a` and `b` meet; `None` where they are parallel or meet nowhere either
/// plane's points can place.
pub(crate) fn planes_meeting(a: &OutwardPlane, b: &OutwardPlane, near: &Near) -> Result<Option<Line>> {
    Ok(match bq::planes_meeting(&a.x(), &b.x(), near)? {
        bq::Meeting::Line(l) => Some(Line { point: ap(l.point), direction: av(l.direction) }),
        _ => None,
    })
}

/// `polygon` with its edge `edge` moved onto `line`, its neighbours stretched to meet it;
/// `None` where the edge does not run along the line or a neighbour runs along it.
pub(crate) fn move_edge_onto_line(polygon: &[[f64; 3]], edge: usize, line: &Line, near: &Near) -> Result<Option<Vec<[f64; 3]>>> {
    let corners: Vec<Point3> = polygon.iter().map(|p| p3(*p)).collect();
    let line = bq::Line3 { point: p3(line.point), direction: v3(line.direction) };
    Ok(match bq::move_edge_onto_line(&corners, edge, &line, near.coincidence())? {
        bq::Moved::Polygon(moved) => Some(moved.into_iter().map(ap).collect()),
        _ => None,
    })
}

/// An ellipse in space: its centre and semi-axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Ellipse {
    pub centre: [f64; 3],
    pub major: [f64; 3],
    pub minor: [f64; 3],
}

/// Where a plane meets a cylinder.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum PlaneCylinder {
    Lines(Vec<Line>),
    Ellipse { ellipse: Ellipse, square: bool, tilted: bool },
}

/// Where plane `on` meets the cylinder about `axis` through `axis_point`; `None` where it misses.
pub(crate) fn plane_meets_cylinder(on: &OutwardPlane, axis_point: [f64; 3], axis: [f64; 3], radius: f64, near: &Near) -> Result<Option<PlaneCylinder>> {
    Ok(match bq::plane_meets_cylinder(&on.x(), p3(axis_point), v3(axis), Length::from_mm(radius), near)? {
        bq::PlaneCylinder::Lines(lines) => {
            Some(PlaneCylinder::Lines(lines.iter().map(|l| Line { point: ap(l.point), direction: av(l.direction) }).collect()))
        }
        bq::PlaneCylinder::Ellipse { ellipse, square, tilted } => Some(PlaneCylinder::Ellipse {
            ellipse: Ellipse { centre: ap(ellipse.centre), major: av(ellipse.major), minor: av(ellipse.minor) },
            square,
            tilted,
        }),
        _ => None,
    })
}

/// A quarter of an ellipse in a plane, as a rational quadratic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Conic {
    pub a: [f64; 2],
    pub apex: [f64; 2],
    pub b: [f64; 2],
    pub w: f64,
}

/// `ellipse` in `f`'s coordinates, as its four quarters counter-clockwise.
pub(crate) fn ellipse_in_frame(f: &Frame, ellipse: &Ellipse) -> Result<[Conic; 4]> {
    let e = bq::Ellipse3 { centre: p3(ellipse.centre), major: v3(ellipse.major), minor: v3(ellipse.minor) };
    let quarters = bq::ellipse_in_frame(&f.x()?, &e)?;
    Ok(quarters.map(|q| Conic { a: [q.a.x, q.a.y], apex: [q.apex.x, q.apex.y], b: [q.b.x, q.b.y], w: q.w }))
}

/// How far from `point` along `axis` plane `on` lies; `None` where the axis runs along it.
pub(crate) fn along_axis_to_plane(on: &OutwardPlane, point: [f64; 3], axis: [f64; 3], near: &Near) -> Result<Option<f64>> {
    Ok(bq::along_axis_to_plane(&on.x(), p3(point), v3(axis), near)?.map(Length::mm))
}

/// `point` moved square to the axis onto the cylinder about it.
pub(crate) fn onto_cylinder(axis_point: [f64; 3], axis: [f64; 3], radius: f64, point: [f64; 3]) -> Result<[f64; 3]> {
    Ok(ap(bq::onto_cylinder(p3(axis_point), v3(axis), Length::from_mm(radius), p3(point))?))
}

/// Whether an open circular edge of `sheet` (a rim: an edge one face uses) lies whole on plane
/// `on`, within the coincidence of `near`.
pub(crate) fn rim_on_plane(sheet: &scx_brep::Brep, on: &OutwardPlane, near: &Near) -> Result<bool> {
    for edge in solidcraft_kernel::surfaces::open_edges(sheet).into_iter().filter_map(|e| sheet.edge(e)) {
        let scx_brep::EdgeShape::Curve { curve: scx_curve::Curve::Circle(c), .. } = &edge.geometry().shape else { continue };
        let frame = c.frame();
        if bq::circle_on_plane(&on.x(), frame.origin(), frame.x().as_vec(), frame.y().as_vec(), c.radius(), near)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// A circle a flat sheet is joined to a round wall on, in the sheet's coordinates: its centre,
/// radius, and the wall's inner and outer radii.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct JointCircle {
    pub centre: Vec2,
    pub radius: f64,
    pub inner: f64,
    pub outer: f64,
}

/// A flat sheet joined on circles: what is left of it, the area its filled parts still cover,
/// and which circles were joined whole or only in part.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CircleJoints {
    pub shared: Vec<Region2>,
    pub filled_over: f64,
    pub joined: Vec<usize>,
    pub partial: Vec<usize>,
}

/// The sheet `shared` (with its filled parts `filled`, covering `filled_over`) joined on each of
/// `circles` in turn, at coincidence `tol`.
pub(crate) fn join_on_circles(shared: &[Region2], filled: &[Region2], filled_over: f64, circles: &[JointCircle], tol: f64) -> Result<CircleJoints> {
    let res = resolution(tol);
    let near = near(tol, tol)?;
    let shared = checked_regions(shared, res)?;
    let filled = checked_regions(filled, res)?;
    let circles: Vec<bq::JointCircle> = circles
        .iter()
        .map(|c| bq::JointCircle {
            centre: Point2::new(c.centre.x, c.centre.y),
            radius: Length::from_mm(c.radius),
            inner: Length::from_mm(c.inner),
            outer: Length::from_mm(c.outer),
        })
        .collect();
    let mut budget = Budget::new(WORK);
    let stop = Stop::new();
    let made = bq::join_on_circles(&shared, &filled, filled_over, &circles, res, &near, &mut budget, &stop)?;
    Ok(CircleJoints { shared: regions2(&made.shared)?, filled_over: made.filled_over, joined: made.joined, partial: made.partial })
}

// ---- Sheets ----

/// A wall a sheet stands in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Wall {
    Flat { face: OutwardPlane, thickness: f64 },
    Drafted { first: OutwardPlane, second: OutwardPlane },
    Round { axis_point: [f64; 3], axis: [f64; 3], inner: f64, outer: f64 },
}

/// A plane's frame: its origin and two unit axes in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub origin: [f64; 3],
    pub x: [f64; 3],
    pub y: [f64; 3],
}

impl Frame {
    fn x(&self) -> Result<scx_num::frame::Frame> {
        let (x, y) = (v3(self.x), v3(self.y));
        scx_num::frame::Frame::new(p3(self.origin), x.cross(y), x).ok_or_else(|| fail("the frame's axes make no plane"))
    }
}

/// Whether every one of `points` lies in `wall`, within `slack`.
pub(crate) fn wall_holds(wall: &Wall, points: &[[f64; 3]], slack: f64) -> Result<bool> {
    let wall = match *wall {
        Wall::Flat { face, thickness } => bq::Wall::Flat { face: face.x(), thickness: Length::from_mm(thickness) },
        Wall::Drafted { first, second } => bq::Wall::Drafted { first: first.x(), second: second.x() },
        Wall::Round { axis_point, axis, inner, outer } => {
            bq::Wall::Round { axis_point: p3(axis_point), axis: v3(axis), inner: Length::from_mm(inner), outer: Length::from_mm(outer) }
        }
    };
    let points: Vec<Point3> = points.iter().map(|p| p3(*p)).collect();
    Ok(matches!(bq::wall_holds(&wall, &points, Length::from_mm(slack))?, bq::Holds::Yes))
}

/// `regions` with every part narrower than `width` worn away, at `tolerance`.
pub(crate) fn eroded(regions: &[Region2], width: f64, tolerance: f64) -> Result<Vec<Region2>> {
    if regions.is_empty() {
        return Ok(Vec::new());
    }
    let res = resolution(tolerance);
    let checked = checked_regions(regions, res)?;
    let mut budget = Budget::new(WORK);
    let stop = Stop::new();
    let worn = scx_planar::eroded(&checked, width, res, &mut budget, &stop).map_err(|e| Error(e.to_string()))?;
    regions2(&worn.regions)
}

/// The area of the planar polygon through `corners`.
pub(crate) fn polygon_area(corners: &[[f64; 3]]) -> Result<f64> {
    let corners: Vec<Point3> = corners.iter().map(|p| p3(*p)).collect();
    Ok(bq::polygon_area(&corners)?)
}

/// `point` moved square onto plane `on`.
pub(crate) fn onto_plane(on: &OutwardPlane, point: [f64; 3]) -> Result<[f64; 3]> {
    Ok(ap(bq::onto_plane(&on.x(), p3(point))?))
}

/// `point` in `f`'s coordinates.
pub(crate) fn in_frame(f: &Frame, point: [f64; 3]) -> Result<[f64; 2]> {
    let q = bq::in_frame(&f.x()?, p3(point))?;
    Ok([q.x, q.y])
}

/// The point at `uv` in `f`'s coordinates.
pub(crate) fn from_frame(f: &Frame, uv: [f64; 2]) -> Result<[f64; 3]> {
    Ok(ap(bq::from_frame(&f.x()?, Point2::new(uv[0], uv[1]))?))
}

// ---- Regions ----

/// The resolution of coincidence `tol` (the default where `tol` makes none).
fn resolution(tol: f64) -> Resolution {
    Resolution::new(Length::from_mm(tol)).unwrap_or(Resolution::DEFAULT)
}

/// `regions` as scx's checked regions at `res` (the kernel's loose forms, checked here at the
/// sheet's own resolution).
fn checked_regions(regions: &[Region2], res: Resolution) -> Result<Vec<scx_planar::Region>> {
    regions
        .iter()
        .map(|r| {
            let loose = solidcraft_kernel::scx_values::loose_region(r).ok_or_else(|| fail("a sheet's outline has a Bézier segment scx does not hold"))?;
            scx_planar::Region::from_loose(&loose, res).map_err(|e| Error(e.to_string()))
        })
        .collect()
}

fn regions2(regions: &[scx_planar::Region]) -> Result<Vec<Region2>> {
    regions
        .iter()
        .map(|r| {
            solidcraft_kernel::scx_values::region2_of(r)
                .ok_or_else(|| fail("a region scx made has a curve a sheet's outline does not hold (an ellipse or Bézier arc)"))
        })
        .collect()
}
