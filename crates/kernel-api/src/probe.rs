//! Queries on one body in one kernel session ([`Probes::probe`]), general to any kernel: where a
//! ray meets the body's faces, a face's outward normal at a point, whether a point lies on a face,
//! and whether a point is in the body's material. A caller that asks many in a row (a scan of
//! rays, a search for a peak) asks them in one session, so the kernel takes the body once. With
//! them: the kernel's zone tolerance for a model of a given size, and a surface evaluated by its
//! parameters (its point and first derivatives, the parameters of a point, its B-spline net).



/// Where a ray met a face of a probed body ([`BodyProbe::ray_hits`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProbeHit {
    /// The face, by its index in the body's record; `None` for a face the record does not name.
    pub face: Option<usize>,
    /// The point where the ray meets the face.
    pub point: [f64; 3],
    /// The distance from the ray's origin to the point, along the ray.
    pub distance: f64,
}

/// The control net of a B-spline surface as the kernel evaluates it ([`Probes::surface_net`]).
#[derive(Clone, Debug, PartialEq)]
pub struct SplineNet {
    /// The degrees along u and v.
    pub degree: [usize; 2],
    /// The number of control points along u and v.
    pub count: [usize; 2],
    /// The knots along u and v.
    pub knots: [Vec<f64>; 2],
    /// The homogeneous control points `[wx, wy, wz, w]`, u fastest.
    pub ctrl: Vec<[f64; 4]>,
}

/// One body in one kernel session ([`Probes::probe`]). Faces are named by their index in the
/// body's record.
pub trait BodyProbe {
    /// The body's zone tolerance (mm): how far apart two of its points may be and still be one.
    fn zone_tolerance(&mut self) -> f64;
    /// Where the ray from `origin` along `direction` meets the body's faces. `None` for a ray the
    /// kernel refuses (not finite, no direction) or a query that fails.
    fn ray_hits(&mut self, origin: [f64; 3], direction: [f64; 3]) -> Option<Vec<ProbeHit>>;
    /// The normal of face `face` at `p`, out of the material, `p` taken onto the face within the
    /// face's band of the body's tolerance; not scaled to length one. `None` for a point not on
    /// the face, a face with material on both sides, or a query that fails.
    fn outward_normal(&mut self, face: usize, p: [f64; 3]) -> Option<[f64; 3]>;
    /// Whether `p` lies on face `face` itself (its trimmed area, an edge or a vertex of it)
    /// within `tolerance`.
    fn lies_on_face(&mut self, face: usize, p: [f64; 3], tolerance: f64) -> bool;
    /// The body's point classifier; while it lives, the probe asks nothing else.
    fn classifier(&mut self) -> Box<dyn PointMaterial + '_>;
}

/// The point classifier of a probed body ([`BodyProbe::classifier`]).
pub trait PointMaterial {
    /// Whether `p` lies in the body's material (`Some(true)`) or outside it or in a void
    /// (`Some(false)`), classified within `tolerance`; `None` for a point on the body's boundary
    /// or a classification that fails.
    fn material_at(&mut self, p: [f64; 3], tolerance: f64) -> Option<bool>;
}

