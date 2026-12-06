//! The router's bodies from profiles, as `solidcraft_kernel::profiles`: a profile of curves in
//! space revolved or extruded, a sheet of planar faces, a ball, the pieces an scx curve gives a
//! profile, and a planar segment's Bézier spans.

use scx_num::extent1d::Extent1d;
use scx_num::math::Affine;
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::affine::Matrix;
use solidcraft_values::Seg2;

pub use solidcraft_kernel_api::profiles::{ProfileCurve, ProfileRefused};

use crate::body::Body;
use crate::scx::gaps::Gap;

/// The largest coordinate a profile's body may reach (mm).
pub const MAX_COORD: f64 = 1e9;

fn refused(e: impl std::fmt::Display) -> ProfileRefused {
    ProfileRefused(e.to_string())
}

/// The error for a profile sweep scx takes only as a planar region.
fn not_planar_region(what: &str) -> ProfileRefused {
    refused(super::unported(
        Gap::Helper,
        format!(
            "{what}: scx_make::{{sheet, extrude, revolve}} take an scx_planar::Region on a Frame; scx_curve::plane_of finds the curves' plane, \
             but scx has no step that chains curves in space into closed loops and writes them as that plane's Region"
        ),
    ))
}

/// How near two points are the same point (mm): scx's default zone.
///
/// # Errors
///
/// None: kept for callers that took the kernel's refusal.
pub fn zone_tolerance() -> Result<f64, ProfileRefused> {
    Ok(scx_num::consts::ZONE_DEFAULT)
}

/// The closed `profile` turned `angle` (radians) about the line through `origin` along `axis`.
/// Not ported: scx revolves a planar region, and turning curves in space into one is missing.
///
/// # Errors
///
/// Always: the gap.
pub fn revolve_curves(
    _profile: &[ProfileCurve],
    _origin: [f64; 3],
    _axis: [f64; 3],
    _angle: f64,
    _cap: bool,
    _place: Option<&Matrix>,
) -> Result<Body, ProfileRefused> {
    Err(not_planar_region("revolve_curves"))
}

/// The closed `profile` moved `distance` along `direction`. Not ported, as [`revolve_curves`].
///
/// # Errors
///
/// Always: the gap.
pub fn extrude_curves(_profile: &[ProfileCurve], _direction: [f64; 3], _distance: f64, _cap: bool) -> Result<Body, ProfileRefused> {
    Err(not_planar_region("extrude_curves"))
}

/// A sheet of planar faces bounded by the closed `loops`. Not ported, as [`revolve_curves`].
///
/// # Errors
///
/// Always: the gap.
pub fn planar_faces(_loops: &[ProfileCurve]) -> Result<Body, ProfileRefused> {
    Err(not_planar_region("planar_faces"))
}

/// `matrix` (rows the images of x, y and z, then the translation) as scx's map; `None` for one
/// that is not affine or not finite.
fn affine(m: &Matrix) -> Option<Affine> {
    if m.iter().flatten().any(|v| !v.is_finite()) || m[0][3] != 0.0 || m[1][3] != 0.0 || m[2][3] != 0.0 || m[3][3] != 1.0 {
        return None;
    }
    let row = |j: usize| XVec3::new(m[j][0], m[j][1], m[j][2]);
    Some(Affine::from_axes(row(0), row(1), row(2), Point3::new(m[3][0], m[3][1], m[3][2])))
}

/// A ball of `radius` about `center`, moved by `place` (rows the images of x, y and z, then the
/// translation).
///
/// # Errors
///
/// scx's refusal: a centre that is not finite, a radius that is not positive, a map that is not
/// a regular one.
pub fn ball(center: [f64; 3], radius: f64, place: Option<&Matrix>) -> Result<Body, ProfileRefused> {
    let frame = crate::scx::frame_along(center, [0.0, 0.0, 1.0]).map_err(refused)?;
    let made = crate::scx::with_cx(|cx| scx_make::sphere(&frame, Length::from_mm(radius), cx)).map_err(refused)?;
    let mut brep = made.body;
    if let Some(m) = place {
        let a = affine(m).ok_or_else(|| refused("the placing map is not a regular affine map"))?;
        let doc = scx_brep::Document::default();
        let mut draft = brep.edit();
        draft.transform(&a, &doc).map_err(refused)?;
        brep = draft.finish(&doc).map_err(refused)?.0;
    }
    Ok(Body::of_scx(crate::scx::ScxBody::hold(brep)))
}

/// `curve` over `interval`, as the profile curves that are it: a line as its line, any other
/// curve as its exact NURBS form.
///
/// # Errors
///
/// scx's refusal: an interval that is not finite and increasing, a curve with no NURBS form (an
/// intersection curve).
pub fn curve_pieces(curve: &scx_curve::Curve, interval: [f64; 2]) -> Result<Vec<ProfileCurve>, ProfileRefused> {
    let over = Extent1d::new(interval[0], interval[1])
        .filter(|e| e.min() < e.max())
        .ok_or_else(|| refused("the interval is not finite and increasing"))?;
    let arr = |p: Point3| [p.x, p.y, p.z];
    if let scx_curve::Curve::Line(_) = curve {
        return Ok(vec![ProfileCurve::Line { start: arr(curve.point(over.min())), end: arr(curve.point(over.max())) }]);
    }
    let n = curve.nurbs_over(over).map_err(refused)?;
    let weights = n.weights();
    let points = n
        .points()
        .iter()
        .enumerate()
        .map(|(i, p)| [p[0], p[1], p[2], weights.and_then(|w| w.get(i).copied()).unwrap_or(1.0)])
        .collect();
    Ok(vec![ProfileCurve::Nurbs { degree: n.degree(), points, knots: n.knots().to_vec() }])
}

/// A planar segment's homogeneous Bézier spans `(x w, y w, w)`, in the direction it runs: a
/// line one span of degree 1, an arc rational quadratics of at most a quarter turn each, the
/// others their own control points. `None` for a segment scx's profile does not read (an arc
/// past two turns, a Bézier of no degree).
pub fn seg_spans(seg: &Seg2) -> Option<Vec<Vec<[f64; 3]>>> {
    crate::prism::loose::seg(seg).ok()?.spans()
}
