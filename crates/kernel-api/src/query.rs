//! Exact queries of a body's record ([`Queries`]): points and tangents of its edges, where a point
//! lies on its faces and which way they face, how far a point is from an edge, the faces a ray
//! meets, the stretches of its edges on its outline. A record made ready for queries is the
//! kernel's own form ([`Queries::Query`]), held by the router; so is a face's exact surface
//! ([`Queries::FaceSurface`]), which finds the point of it nearest a given point.

use solidcraft_values::Vec3;


/// One stretch of an edge on a body's outline ([`Queries::query_outline_stretches`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineStretch {
    /// Into the record's edges.
    pub edge: usize,
    /// Its interval on the edge's parameter.
    pub range: [f64; 2],
    /// Its points at the ends of `range`.
    pub ends: [Vec3; 2],
    /// It is the whole edge.
    pub whole: bool,
}

/// The point of a face's surface nearest a given point ([`Queries::face_surface_closest`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePoint {
    /// Its (u, v), the face's.
    pub uv: [f64; 2],
    /// The point.
    pub point: [f64; 3],
    /// Its distance from the given point.
    pub distance: f64,
}

/// Position, outward unit normal, and area scale of a B-rep face at one parameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceSurfaceSample {
    /// Point in model coordinates, in mm.
    pub point: [f64; 3],
    /// Unit normal in the sense of the face's outward use.
    pub normal: [f64; 3],
    /// Area element in mm² per unit of parameter area.
    pub jacobian: f64,
}

/// A face available for measurement on its surface and trims.
pub trait TrimmedFace {
    /// The parameter ranges, in order `[[u_min, u_max], [v_min, v_max]]`.
    fn uv_bounds(&self) -> [[f64; 2]; 2];

    /// The interior spans of the v line at `u`. An empty list is a valid line with no interior.
    /// `None` means the kernel could not determine the spans.
    fn v_spans(&mut self, u: f64) -> Option<Vec<[f64; 2]>>;

    /// Evaluate the surface within its parameter box. Use the spans or trim samples to select
    /// points on the trimmed face. `None` means the kernel could not evaluate the sample.
    fn sample(&self, uv: [f64; 2]) -> Option<FaceSurfaceSample>;

    /// Points on the trim curves in UV, including their endpoints. The samples help locate
    /// extrema but do not enclose them.
    fn boundary_samples(&mut self, samples_per_curve: u16) -> Option<Vec<[f64; 2]>>;
}

/// Where a ray meets a face of a body (the router's `Body::face_hits_by_ray`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceHit {
    /// The record face.
    pub face: usize,
    /// The point on the ray where it meets the face.
    pub point: [f64; 3],
    /// The distance from the ray's origin to the point, along the ray.
    pub distance: f64,
}

/// The closest points of a curve or point and a body's chosen faces and edges, by the kernel's
/// minimum-distance solve on the exact geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MembersClosest {
    /// The solve's distance between the two points (a solve's, not certified).
    pub distance: f64,
    /// On the curve or point.
    pub from: [f64; 3],
    /// On the faces or edges.
    pub to: [f64; 3],
}

/// A query the kernel refuses, in its words: a view not a finite unit vector, a size not
/// finite and positive, an edge or face it cannot read.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct QueryRefused(pub String);

