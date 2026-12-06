//! The router's planar fills, as `solidcraft_kernel::tessellate`: closed planar loops, or the
//! union of planar regions, filled with triangles (`scx_tess::cdt`, `scx_planar::boolean`).

use scx_num::units::Resolution;
use scx_num::vector2d::Point2;
use scx_planar::{Region, RegionOp, Segment};

pub use solidcraft_kernel_api::tessellate::{PlanarFill, TessRefused};

/// The loop's points, a closing point that repeats the first dropped.
fn loop_points(lp: &[[f64; 2]]) -> &[[f64; 2]] {
    match lp {
        [first, .., last] if first == last => &lp[..lp.len() - 1],
        _ => lp,
    }
}

/// `loops` (each closed) filled by scx's constrained triangulation: its points as given and the
/// triangles inside an odd number of loops.
fn fill(loops: &[&[[f64; 2]]]) -> Result<PlanarFill, TessRefused> {
    let mut points = Vec::new();
    let mut segments = Vec::new();
    for lp in loops {
        let lp = loop_points(lp);
        if lp.len() < 3 {
            return Err(TessRefused(format!("a boundary of {} points: a fill needs at least three", lp.len())));
        }
        let base = u32::try_from(points.len()).map_err(|_| TessRefused("too many points".into()))?;
        let n = u32::try_from(lp.len()).map_err(|_| TessRefused("too many points".into()))?;
        points.extend(lp.iter().map(|&[x, y]| Point2::new(x, y)));
        segments.extend((0..n).map(|i| [base + i, base + (i + 1) % n]));
    }
    let mut budget = crate::scx::budget();
    let triangles = scx_tess::cdt::triangulate(&points, &segments, &mut budget).map_err(|e| TessRefused(e.to_string()))?;
    Ok((points.into_iter().map(|p| [p.x, p.y]).collect(), triangles))
}

/// Closed planar boundary loops filled, their holes kept: the first loop is the outer boundary,
/// the rest are holes.
///
/// # Errors
/// The kernel's refusal, in its words.
pub fn triangulate_planar(loops: &[Vec<[f64; 2]>]) -> Result<PlanarFill, TessRefused> {
    if loops.is_empty() {
        return Err(TessRefused("no boundary to fill".into()));
    }
    let loops: Vec<&[[f64; 2]]> = loops.iter().map(Vec::as_slice).collect();
    fill(&loops)
}

/// A polygon's closed loop as scx's line segments.
fn polygon(lp: &[[f64; 2]]) -> Vec<Segment> {
    let lp = loop_points(lp);
    let p = |i: usize| {
        let [x, y] = lp[i % lp.len()];
        Point2::new(x, y)
    };
    (0..lp.len()).map(|i| Segment::line(p(i), p(i + 1))).collect()
}

/// The union of planar regions (each an outer loop, then its holes) filled: the regions merged
/// by scx's planar Boolean, then each piece filled.
///
/// # Errors
/// The kernel's refusal, in its words.
pub fn triangulate_union(regions: &[Vec<Vec<[f64; 2]>>]) -> Result<PlanarFill, TessRefused> {
    let res = Resolution::DEFAULT;
    let mut checked = Vec::with_capacity(regions.len());
    for region in regions {
        let (outer, holes) = region.split_first().ok_or_else(|| TessRefused("a region without an outline".into()))?;
        if loop_points(outer).len() < 3 || holes.iter().any(|h| loop_points(h).len() < 3) {
            return Err(TessRefused("a boundary of fewer than three points".into()));
        }
        let made = Region::new(polygon(outer), holes.iter().map(|h| polygon(h)).collect(), res).map_err(|e| TessRefused(e.to_string()))?;
        checked.push(made);
    }
    let operands: Vec<&Region> = checked.iter().collect();
    let stop = crate::scx::call_stop();
    let mut budget = crate::scx::budget();
    let pieces = scx_planar::boolean(&operands, &[], RegionOp::Union, res, &mut budget, &stop).map_err(|e| TessRefused(e.to_string()))?;
    let mut points: Vec<[f64; 2]> = Vec::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    for piece in &pieces {
        let loops: Vec<Vec<[f64; 2]>> = std::iter::once(piece.region.outer())
            .chain(piece.region.holes())
            .map(|l| l.segments().iter().map(|s| [s.start().x, s.start().y]).collect())
            .collect();
        let loops: Vec<&[[f64; 2]]> = loops.iter().map(Vec::as_slice).collect();
        let (p, t) = fill(&loops)?;
        let base = u32::try_from(points.len()).map_err(|_| TessRefused("too many points".into()))?;
        points.extend(p);
        triangles.extend(t.into_iter().map(|[a, b, c]| [a + base, b + base, c + base]));
    }
    Ok((points, triangles))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_square_with_a_hole_and_two_overlapping_squares_fill() {
        let square = vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
        let hole = vec![[1.0, 1.0], [1.0, 2.0], [2.0, 2.0], [2.0, 1.0]];
        let (points, triangles) = triangulate_planar(&[square.clone(), hole]).unwrap();
        assert_eq!(points.len(), 8);
        assert_eq!(triangles.len(), 8);
        let other = vec![[3.0, 0.0], [6.0, 0.0], [6.0, 3.0], [3.0, 3.0]];
        let (_, union) = triangulate_union(&[vec![square], vec![other]]).unwrap();
        assert!(!union.is_empty());
        assert!(triangulate_planar(&[]).is_err());
    }
}
