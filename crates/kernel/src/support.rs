//! What a rib or web asks of the bodies it stands on: whether its run leaves the part at a tip
//! (#22902), and its walls cut to the bodies before they are joined.

use solidcraft_math::plane_geom::EdgeRunProbes;
use solidcraft_values::Vec3;

use crate::{Body, PointClass, Result};

/// Distance to the nearest solid along a ray, zero when `origin` is on or in one already; `None`
/// when the ray meets none.
///
/// # Errors
/// A point classification or a ray query failed on one of the solids.
pub fn first_support_distance<'a>(solids: impl IntoIterator<Item = &'a Body>, origin: Vec3, direction: Vec3) -> Result<Option<f64>> {
    let mut nearest: Option<f64> = None;
    for solid in solids {
        if solid.classify_point(origin)? != PointClass::Outside {
            return Ok(Some(0.0));
        }
        for hit in solid.face_hits_by_ray(origin.into(), direction.into())? {
            if hit.distance.is_finite() && hit.distance > 0.0 && nearest.is_none_or(|d| hit.distance < d) {
                nearest = Some(hit.distance);
            }
        }
    }
    Ok(nearest)
}

/// Whether a run supported just inside a curve leaves the part at its tip. Both starts must lie
/// on the same solid's boundary, so a curve that comes to a wall through air keeps its run. A
/// second solid supporting the full run at the tip always wins. scx classifies each point
/// ([`Body::classify_point`]).
///
/// # Errors
/// A point classification failed on one of the solids.
pub fn leaves_support_edge<'a>(solids: impl IntoIterator<Item = &'a Body>, probes: EdgeRunProbes) -> Result<bool> {
    use PointClass::{OnBoundary, Outside};
    let mut leaves = false;
    for solid in solids {
        if solid.classify_point(probes.tip_end)? != Outside {
            return Ok(false);
        }
        if solid.classify_point(probes.tip)? == OnBoundary
            && solid.classify_point(probes.inset)? == OnBoundary
            && solid.classify_point(probes.inset_end)? != Outside
            && solid.classify_point(probes.first_step)? == Outside
        {
            leaves = true;
        }
    }
    Ok(leaves)
}

/// Fit every tool outside all supports before uniting the survivors. The difference distributes
/// over the union, but only in this order can a tool that would disappear entirely be named. A
/// single tool keeps its own history without an extra union. No tools give `None`.
///
/// # Errors
/// The first failed operation, or `consumed` with the zero-based tool index and the support whose
/// subtraction left it empty.
pub fn trim_and_union<T, S, E>(
    mut tools: Vec<T>,
    supports: &[S],
    mut cut: impl FnMut(&T, &S) -> std::result::Result<Option<T>, E>,
    consumed: impl FnOnce(usize, &S) -> E,
    unite: impl FnOnce(&[&T]) -> std::result::Result<T, E>,
) -> std::result::Result<Option<T>, E> {
    for (index, tool) in tools.iter_mut().enumerate() {
        for support in supports {
            let Some(remainder) = cut(tool, support)? else {
                return Err(consumed(index, support));
            };
            *tool = remainder;
        }
    }
    if tools.len() < 2 {
        return Ok(tools.pop());
    }
    unite(&tools.iter().collect::<Vec<_>>()).map(Some)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The nearest wall ahead counts, one behind the origin never, and touching is no distance.
    #[test]
    fn first_support_distance_uses_the_nearest_forward_body() {
        let at = |x: f64| crate::box_solid(Vec3::new(x, -1.0, -1.0), Vec3::new(x + 1.0, 1.0, 1.0)).unwrap();
        let (near, far, behind, touching) = (at(3.0), at(6.0), at(-3.0), at(0.0));
        let distance = |solids: &[&Body]| first_support_distance(solids.iter().copied(), Vec3::ZERO, Vec3::X).unwrap();
        for solids in [[&far, &near], [&near, &far]] {
            assert!((distance(&solids).unwrap() - 3.0).abs() < 1e-9);
        }
        assert_eq!(distance(&[&near, &touching]), Some(0.0));
        assert_eq!(distance(&[&behind]), None);
    }
}
