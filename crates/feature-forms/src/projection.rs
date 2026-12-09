//! Least-squares line/plane projection for Form controls or evaluated surface points.
use super::{Result, bad};
use solidcraft_values::Vec3;

pub use solidcraft_geom::form_services::form_cage::projection::Projection;

/// With no direction, use the principal line or least-squares plane. A supplied direction
/// is the line direction or plane normal; an omitted origin uses the selection centroid.
pub fn project(points: &[Vec3], tool: Projection, direction: Option<Vec3>, origin: Option<Vec3>) -> Result<Vec<Vec3>> {
    use crate::scx_values::{from_points, point, points as scx_points, vector};
    solidcraft_geom::form_services::form_cage::projection::project(&scx_points(points), tool, direction.map(vector), origin.map(point))
        .map(|p| from_points(&p))
        .map_err(|error| bad(&error.to_string()))
}
