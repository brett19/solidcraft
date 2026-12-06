//! The Form editor's point transforms and viewport queries (`scx_forms`), on SolidCraft's
//! vectors: each converts at the scx call.
use scx_num::vector3d::{Point3, Vec3 as ScxVec3};
use solidcraft_kernel::api::Vec3;

fn point(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}
fn vector(v: Vec3) -> ScxVec3 {
    ScxVec3::new(v.x, v.y, v.z)
}
fn from_point(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}
fn from_vector(v: ScxVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// Point transforms in a Form editor.
pub(crate) mod transform {
    use super::*;
    use scx_forms::transform as scx;
    use std::collections::{BTreeMap, BTreeSet};

    pub(crate) use scx::MAX_WEIGHT_POINTS;

    /// Why proportional weights could not be found.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(crate) enum WeightError {
        /// The radius is not usable, or the falloff choice does not exist.
        InvalidRadius,
        /// The topology or its coordinates are invalid.
        InvalidSource,
        /// The source exceeds the point or face-vertex budget.
        Limit,
    }

    /// Translate a Form point by a weighted displacement.
    pub(crate) fn translate(p: Vec3, delta: Vec3, weight: f64) -> Vec3 {
        from_point(scx::translate(point(p), vector(delta), weight))
    }

    /// Rotate a Form point around a pivot by a weighted angle.
    pub(crate) fn rotate(p: Vec3, pivot: Vec3, axis: Vec3, angle: f64, weight: f64) -> Option<Vec3> {
        scx::rotate(point(p), point(pivot), vector(axis), angle, weight).map(from_point)
    }

    /// Scale a Form point in its orthonormal frame.
    pub(crate) fn scale(p: Vec3, pivot: Vec3, basis: [Vec3; 3], factors: [f64; 3], weight: f64) -> Vec3 {
        from_point(scx::scale(point(p), point(pivot), basis.map(vector), factors, weight))
    }

    /// Apply the numeric Form transform in a single frame.
    pub(crate) fn numeric(
        p: Vec3,
        pivot: Vec3,
        basis: [Vec3; 3],
        lengths: [f64; 3],
        angles: [f64; 3],
        factors: [f64; 3],
        weight: f64,
    ) -> Option<Vec3> {
        scx::numeric(point(p), point(pivot), basis.map(vector), lengths, angles, factors, weight).map(from_point)
    }

    /// The oriented scale factors for the transform and its feedback.
    pub(crate) fn scale_factors(delta: Vec3, length: f64, basis: [Vec3; 3]) -> [f64; 3] {
        scx::scale_factors(vector(delta), length, basis.map(vector))
    }

    /// The uniform scale factors for the transform and its feedback.
    pub(crate) fn uniform_factors(delta: Vec3, length: f64, right: Vec3, up: Vec3) -> [f64; 3] {
        scx::uniform_factors(vector(delta), length, vector(right), vector(up))
    }

    /// Length and axis components of a Form translation request.
    pub(crate) fn translation_measure(delta: Vec3, basis: [Vec3; 3]) -> (f64, [f64; 3]) {
        scx::translation_measure(vector(delta), basis.map(vector))
    }

    /// The axes of a plane facing a viewport ray.
    pub(crate) fn view_plane_basis(direction: Vec3, right: Vec3) -> Option<[Vec3; 2]> {
        scx::view_plane_basis(vector(direction), vector(right)).map(|axes| axes.map(from_vector))
    }

    /// A fixed axis or plane for one translation gesture.
    pub(crate) struct SnapFrame(scx::Frame);

    impl SnapFrame {
        /// A line constraint for axis translation.
        pub(crate) fn axis(direction: Vec3) -> Option<Self> {
            scx::Frame::axis(vector(direction)).map(Self)
        }

        /// A plane constraint with two orthogonal axes.
        pub(crate) fn plane(axes: [Vec3; 2]) -> Option<Self> {
            scx::Frame::plane(axes.map(vector)).map(Self)
        }

        /// Quantise a displacement in this frame.
        pub(crate) fn quantise(&self, delta: Vec3, step: f64) -> Option<Vec3> {
            self.0.quantise(vector(delta), step).map(from_vector)
        }
    }

    /// Weights for a Form selection, by distance along its logical edges. `kind` is the
    /// falloff: 0 smooth, 1 linear, 2 sharp.
    pub(crate) fn weights(
        points: &[Vec3],
        faces: &[Vec<usize>],
        seeds: &BTreeSet<usize>,
        editable: &BTreeSet<usize>,
        locked: &BTreeSet<usize>,
        radius: f64,
        kind: usize,
    ) -> Result<BTreeMap<usize, f64>, WeightError> {
        let kind = match kind {
            0 => scx::Falloff::Smooth,
            1 => scx::Falloff::Linear,
            2 => scx::Falloff::Sharp,
            _ => return Err(WeightError::InvalidRadius),
        };
        if !radius.is_finite() || !(0.000_001..=100_000.0).contains(&radius) {
            return Err(WeightError::InvalidRadius);
        }
        scx::check_weight_limits(points.len(), faces).map_err(|_| WeightError::Limit)?;
        let points: Vec<_> = points.iter().copied().map(point).collect();
        scx::weights(&points, faces, seeds, editable, locked, radius, kind).map_err(|error| match error {
            scx_forms::FormsError::TooLarge { .. } => WeightError::Limit,
            _ => WeightError::InvalidSource,
        })
    }
}

/// Viewport queries for the Form editor.
pub(crate) mod view {
    use super::*;
    use scx_forms::view_queries as scx;

    pub(crate) use scx::{MAX_CURVES, Projection, pixel_component, pixel_distance, pixel_segment_distance};

    /// Angle around an oriented manipulation ring.
    pub(crate) fn ring_angle(delta: Vec3, x: Vec3, y: Vec3) -> f64 {
        scx::ring_angle(vector(delta), vector(x), vector(y))
    }

    /// Curve bounds, in source order, for a projected pick query.
    pub(crate) struct BoundsIndex(scx::BoundsIndex);

    impl BoundsIndex {
        /// A projected query index from the lower and upper bounds of each source; `None` for
        /// too many sources or bounds that are not finite.
        pub(crate) fn new(bounds: impl IntoIterator<Item = [Vec3; 2]>) -> Option<Self> {
            let bounds = bounds
                .into_iter()
                .take(MAX_CURVES + 1)
                .map(|[min, max]| scx_num::extent3d::Extent3d::from_corners(point(min), point(max)))
                .collect::<Option<Vec<_>>>()?;
            scx::BoundsIndex::new(bounds).map(Self)
        }

        /// Indices whose projected bounds lie within the pointer's pick radius.
        pub(crate) fn candidates(&self, projection: Projection, pixel: [f32; 2], radius: f32, limit: usize) -> Option<Vec<usize>> {
            self.0.candidates(projection, pixel, radius, limit)
        }
    }

    /// Projected hits in distance order, as (squared screen distance, fraction, source point).
    pub(crate) fn curve_hits(
        projection: Projection,
        pixel: [f32; 2],
        radius: f32,
        evaluate: impl Fn(f64) -> Option<Vec3>,
    ) -> impl Iterator<Item = (f32, f64, Vec3)> {
        scx::curve_hits(projection, pixel, radius, |fraction| evaluate(fraction).map(point))
            .into_iter()
            .map(|hit| (hit.distance2, hit.fraction, from_point(hit.point)))
    }

    /// Squared screen distance and the world witness for the projected segment's nearest point.
    pub(crate) fn segment_hit(projection: Projection, pixel: [f32; 2], segment: [Vec3; 2]) -> Option<(f32, Vec3)> {
        scx::segment_hit(projection, pixel, segment.map(point)).map(|hit| (hit.distance2, from_point(hit.point)))
    }

    /// Depth and ray geometry for occlusion of an exact source point.
    pub(crate) struct Visibility(scx::Visibility);

    impl Visibility {
        /// Test a hit against the point's own display surface.
        pub(crate) fn own_surface_visible(&self, hit: Option<f64>) -> bool {
            scx::own_surface_visible(self.0.depth, self.0.tolerance, hit)
        }

        /// Exact-point ray and depth, used with independently displayed context bodies.
        pub(crate) fn context_ray(&self) -> (Vec3, Vec3, f64) {
            (from_point(self.0.origin), from_vector(self.0.direction), self.0.context_depth)
        }
    }

    /// Visibility tests from the original ray and the origin of a nearby screen ray.
    pub(crate) fn visibility(p: Vec3, origin: Vec3, direction: Vec3, nearby: Vec3, fit: f64, perspective: bool) -> Option<Visibility> {
        scx::visibility(point(p), point(origin), vector(direction), point(nearby), fit, perspective).map(Visibility)
    }

    /// Whether a context hit precedes the point by more than arithmetic roundoff.
    pub(crate) fn occludes(origin: Vec3, depth: f64, hit: f64) -> bool {
        scx::occludes(point(origin), depth, hit)
    }

    /// Squared eye distance used to sort overlapping projected Form points.
    pub(crate) fn distance2(p: Vec3, eye: Vec3) -> f64 {
        scx::distance2(point(p), point(eye))
    }
}
