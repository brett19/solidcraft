//! An edge of a body read exactly in a plane as profile pieces (`scx_planar::SketchPiece`, from
//! `Body::planar_edges`): lines, circular arcs and free-form segments, or a free-form curve of
//! several spans as the one B-spline it is.

use solidcraft_values::{Seg2, Vec2};

/// A free-form curve of several spans in a plane, as the one B-spline it is.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlanarSpline {
    /// Its degree.
    pub degree: usize,
    /// Its clamped knots.
    pub knots: Vec<f64>,
    /// Its control points in the plane's coordinates.
    pub points: Vec<Vec2>,
    /// Its weights (empty: all one).
    pub weights: Vec<f64>,
}

/// One piece of an edge read exactly in a plane.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlanarPiece {
    /// A line, arc or single free-form segment.
    Seg(Seg2),
    /// A free-form curve of several spans.
    Spline(PlanarSpline),
}

impl PlanarSpline {
    /// scx's planar NURBS curve as a spline.
    pub fn of(c: &scx_nurbs::NurbsCurve<2>) -> PlanarSpline {
        PlanarSpline {
            degree: c.degree(),
            knots: c.knots().to_vec(),
            points: c.points().iter().map(|p| Vec2::new(p[0], p[1])).collect(),
            weights: c.weights().map(<[f64]>::to_vec).unwrap_or_default(),
        }
    }

    /// The spline as scx's planar NURBS curve; `None` where it is not one.
    pub fn to_scx(&self) -> Option<scx_nurbs::NurbsCurve<2>> {
        let knots = scx_nurbs::KnotVector::new(self.degree, self.knots.clone()).ok()?;
        let points = self.points.iter().map(|p| [p.x, p.y]).collect();
        let weights = (!self.weights.is_empty()).then(|| self.weights.clone());
        scx_nurbs::NurbsCurve::new(knots, points, weights).ok()
    }
}

impl PlanarPiece {
    /// scx's sketch piece as a planar piece.
    pub fn of(p: &scx_planar::SketchPiece) -> Option<PlanarPiece> {
        Some(match p {
            scx_planar::SketchPiece::Seg(s) => PlanarPiece::Seg(crate::prism::loose::seg_from(s).ok()?),
            scx_planar::SketchPiece::Spline(c) => PlanarPiece::Spline(PlanarSpline::of(c)),
        })
    }
}
