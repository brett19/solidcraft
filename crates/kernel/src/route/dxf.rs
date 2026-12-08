//! The router's DXF geometry, as `solidcraft_kernel::dxf`: what writing a DXF file asks of the
//! kernel ([`export`]) and what reading one does ([`import`]). Both are scx-planar's
//! (`scx_planar`'s path admission, exact shapes, bulges, bounds and scale transforms), in its
//! own types.

/// Writing DXF: the checks a path must pass, its exact shapes, bulges and bounds.
pub mod export {
    use scx_num::vector2d::{Point2, Vec2};

    pub use scx_planar::{
        Bezier, Bounds, BoundsRefusal, BulgeError, Loop2, MAX_PATH_ITEMS, PathCause, PathRefusal, PathShape, PathStyle, PieceRef, PlanarPath,
        ScalarEncoding, Seg2, Vertex,
    };

    /// One exact export shape.
    pub type Shape = PathShape;

    /// Whether the path's pieces can be written: the input budget and each piece's source
    /// geometry. The style is the caller's to check (scx's PF2321).
    ///
    /// # Errors
    /// scx's refusal, naming the piece.
    pub fn admit_path(path: PlanarPath<'_>) -> Result<(), PathRefusal> {
        scx_planar::admit_path(path)
    }

    /// Whether piece `index` of `total` can be written.
    ///
    /// # Errors
    /// scx's refusal, naming the piece.
    pub fn admit_piece(seg: &Seg2, index: usize, total: usize) -> Result<(), PathRefusal> {
        scx_planar::admit_piece(seg, index, total)
    }

    /// The whole path as one shape (a circle, an ellipse, a bulged polyline), where it is one.
    ///
    /// # Errors
    /// scx's refusal.
    pub fn recognized_path(path: PlanarPath<'_>, style: PathStyle, encoding: ScalarEncoding) -> Result<Option<Shape>, PathRefusal> {
        scx_planar::recognized_path(path, style, encoding)
    }

    /// The path's exact shapes.
    ///
    /// # Errors
    /// scx's refusal.
    pub fn path_shapes(path: PlanarPath<'_>, style: PathStyle, encoding: ScalarEncoding) -> Result<Vec<Shape>, PathRefusal> {
        scx_planar::path_shapes(path, style, encoding)
    }

    /// One piece's exact shape.
    ///
    /// # Errors
    /// scx's refusal.
    pub fn exact_piece(seg: &Seg2, index: usize, total: usize, encoding: ScalarEncoding) -> Result<Shape, PathRefusal> {
        scx_planar::exact_piece(seg, index, total, encoding)
    }

    /// The arc a bulged vertex draws to `to`.
    ///
    /// # Errors
    /// No arc: a straight edge, a bulge past a half turn, a value not finite.
    pub fn bulge_arc(from: Vertex, to: Point2) -> Result<Seg2, BulgeError> {
        scx_planar::bulge_arc(from, to)
    }

    /// Points along a bulged edge.
    ///
    /// # Errors
    /// scx's refusal.
    pub fn bulged_edge_points(from: Vertex, to: Point2) -> Result<Vec<Point2>, PathRefusal> {
        scx_planar::bulged_edge_points(from, to)
    }

    /// Whether an arc's angle fields are finite and span something.
    #[must_use]
    pub fn arc_fields_finite(a0: f64, a1: f64) -> bool {
        scx_planar::arc_fields_finite(a0, a1)
    }

    /// Whether two angles (degrees) differ by other than whole turns.
    #[must_use]
    pub fn distinct_degrees(start: f64, end: f64) -> bool {
        scx_planar::distinct_degrees(start, end)
    }

    /// Whether an angle (degrees) is finite in degrees and radians.
    #[must_use]
    pub fn finite_degrees(angle: f64) -> bool {
        scx_planar::finite_degrees(angle)
    }

    /// Whether a span is finite.
    #[must_use]
    pub fn finite_span(start: f64, end: f64) -> bool {
        scx_planar::finite_span(start, end)
    }

    /// `value` scaled, refused unless positive and finite.
    ///
    /// # Errors
    /// scx's refusal.
    pub fn scaled_positive(value: f64, scale: f64) -> Result<f64, BoundsRefusal> {
        scx_planar::scaled_positive(value, scale)
    }

    /// Two validated bounds united.
    #[must_use]
    pub fn union_bounds(a: Bounds, b: Bounds) -> Bounds {
        a.union(b)
    }

    /// A whole circle's bounds, rounded outward.
    ///
    /// # Errors
    /// scx's refusal of the circle.
    pub fn supporting_circle(c: Point2, r: f64) -> Result<Bounds, BoundsRefusal> {
        scx_planar::supporting_circle(c, r)
    }

    /// An ellipse arc's bounds, outward along its axes.
    ///
    /// # Errors
    /// scx's refusal of the ellipse.
    pub fn ellipse_bounds(c: Point2, major: Vec2, ratio: f64, t0: f64, t1: f64) -> Result<Bounds, BoundsRefusal> {
        scx_planar::ellipse_bounds(c, major, ratio, t0, t1)
    }

    /// Stored points' bounds.
    ///
    /// # Errors
    /// scx's refusal of the points.
    pub fn point_bounds(points: &[Point2]) -> Result<Bounds, BoundsRefusal> {
        scx_planar::point_bounds(points)
    }

    /// `p` under a positive uniform scale and a translation.
    ///
    /// # Errors
    /// scx's refusal of the scale or the result.
    pub fn transformed_point(p: Point2, scale: f64, translation: Vec2) -> Result<Point2, BoundsRefusal> {
        scx_planar::transformed_point(p, scale, translation)
    }

    /// An axis scaled, not translated.
    ///
    /// # Errors
    /// scx's refusal of the scale or the result.
    pub fn scaled_axis(axis: Vec2, scale: f64) -> Result<Vec2, BoundsRefusal> {
        scx_planar::scaled_axis(axis, scale)
    }

    /// Whether an axis has a finite nonzero length.
    #[must_use]
    pub fn axis_nonzero(axis: Vec2) -> bool {
        scx_planar::axis_nonzero(axis)
    }

    /// A bulged path's bounds, at most `max_vertices` vertices and `max_work`.
    ///
    /// # Errors
    /// scx's refusal: a count or work past the budget, or a vertex it cannot bound.
    pub fn bulged_bounds(vertices: &[Vertex], closed: bool, max_vertices: usize, max_work: usize) -> Result<Bounds, BoundsRefusal> {
        scx_planar::bulged_bounds(vertices, closed, max_vertices, max_work)
    }

    /// A retained source anchor under a scale and a translation.
    #[must_use]
    pub fn transform_anchor(point: Point2, scale: f64, translation: Vec2) -> Point2 {
        scx_planar::transform_anchor(point, scale, translation)
    }
}

/// Reading DXF: a source's unit scale and the checks a read entity must pass.
pub mod import {
    use scx_num::vector2d::{Point2, Vec2};

    pub use scx_planar::EllipseSupport;

    /// A point in source units scaled to millimetres.
    #[must_use]
    pub fn scale_point(point: Point2, scale: f64) -> Point2 {
        scx_planar::scale_point(point, scale)
    }

    /// A value in source units scaled to millimetres.
    #[must_use]
    pub fn scale_value(value: f64, scale: f64) -> f64 {
        scx_planar::scale_value(value, scale)
    }

    /// Whether an angle (degrees) is finite in degrees and radians.
    #[must_use]
    pub fn finite_degrees(angle: f64) -> bool {
        scx_planar::finite_degrees(angle)
    }

    /// Whether an ellipse's centre, major axis and ratio describe one.
    #[must_use]
    pub fn ellipse_support(center: Point2, major: Vec2, ratio: f64) -> EllipseSupport {
        scx_planar::ellipse_support(center, major, ratio)
    }
}

#[cfg(test)]
mod tests {
    use scx_num::vector2d::{Point2, Vec2};

    use super::{export, import};

    #[test]
    fn dxf_geometry_is_scxs() {
        let p = Point2::new;
        let segs = [export::Seg2::Line { a: p(0.0, 0.0), b: p(4.0, 0.0) }, export::Seg2::Line { a: p(4.0, 0.0), b: p(4.0, 3.0) }];
        assert!(export::admit_path(export::PlanarPath::Open(&segs)).is_ok());
        let v = export::Vertex { at: p(0.0, 0.0), bulge: 1.0 };
        assert!(export::bulge_arc(v, p(2.0, 0.0)).is_ok());
        assert_eq!(import::scale_point(p(1.5, 2.0), 2.0), p(3.0, 4.0));
        assert_eq!(import::ellipse_support(p(0.0, 0.0), Vec2::new(2.0, 0.0), 0.5), import::EllipseSupport::Valid);
        assert!(export::scaled_positive(-1.0, 2.0).is_err());
    }
}
