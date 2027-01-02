//! Straight strokes with what lies inside circles taken out of them, or kept: the lines of a hatch past the
//! round holes of the region they fill, or within its round outline.

use solidcraft_values::Vec2;

use crate::EPS;
use crate::prelude::*;
use crate::sketch::line_meets_circle;

/// The stroke from `a` to `b` without what of it lies inside one of `circles`, each a centre and a radius:
/// its pieces in order from `a`, none as short as [`EPS`]. A circle it only touches, or reaches no more than
/// [`EPS`] into, takes nothing.
#[must_use]
pub fn stroke_past_circles(a: Vec2, b: Vec2, circles: &[(Vec2, f64)]) -> Vec<[Vec2; 2]> {
    let length = (b - a).len();
    let Some(along) = (b - a).normalized() else { return Vec::new() };
    let mut inside: Vec<([f64; 2], [Vec2; 2])> = circles
        .iter()
        .filter_map(|&(centre, radius)| {
            if radius - along.cross(centre - a).abs() <= EPS {
                return None;
            }
            let meets = line_meets_circle(a, along, centre, radius)?;
            let at = meets.map(|p| (p - a).dot(along));
            (at[0] < at[1] && at[1] > 0.0 && at[0] < length).then_some((at, meets))
        })
        .collect();
    inside.sort_by(|p, q| p.0[0].total_cmp(&q.0[0]));
    let (mut pieces, mut from, mut start) = (Vec::new(), 0.0, a);
    for (at, meets) in inside {
        if at[0] - from > EPS {
            pieces.push([start, meets[0]]);
        }
        if at[1] > from {
            (from, start) = (at[1], meets[1]);
        }
    }
    if length - from > EPS {
        pieces.push([start, b]);
    }
    pieces
}

/// What of the stroke from `a` to `b` lies inside the circle of `centre` and `radius`. `None` where it is
/// outside, and where it is as short as [`EPS`] or reaches no more than that into the circle.
#[must_use]
pub fn stroke_in_circle(a: Vec2, b: Vec2, centre: Vec2, radius: f64) -> Option<[Vec2; 2]> {
    let length = (b - a).len();
    let along = (b - a).normalized()?;
    if radius - along.cross(centre - a).abs() <= EPS {
        return None;
    }
    let meets = line_meets_circle(a, along, centre, radius)?;
    let at = meets.map(|p| (p - a).dot(along));
    let start = if at[0] > 0.0 { (at[0], meets[0]) } else { (0.0, a) };
    let end = if at[1] < length { (at[1], meets[1]) } else { (length, b) };
    (end.0 - start.0 > EPS).then_some([start.1, end.1])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stroke along x from 0 to 20 past circles on it, beside it, touching it, over its ends and over
    /// each other: what is left, by hand.
    #[test]
    fn a_stroke_loses_what_lies_inside_the_circles() {
        let v = Vec2::new;
        let left = |circles: &[(Vec2, f64)], want: &[[f64; 2]]| {
            let pieces = stroke_past_circles(v(0.0, 0.0), v(20.0, 0.0), circles);
            assert_eq!(pieces.len(), want.len(), "{circles:?}: {pieces:?}");
            for (piece, want) in pieces.iter().zip(want) {
                let off = piece[0].dist(v(want[0], 0.0)).max(piece[1].dist(v(want[1], 0.0)));
                assert!(off < 1e-12, "{circles:?}: {piece:?}, by hand {want:?}");
            }
        };
        left(&[], &[[0.0, 20.0]]);
        left(&[(v(10.0, 0.0), 2.0)], &[[0.0, 8.0], [12.0, 20.0]]);
        // 3, 4, 5
        left(&[(v(10.0, 3.0), 5.0)], &[[0.0, 6.0], [14.0, 20.0]]);
        left(&[(v(15.0, 0.0), 1.0), (v(5.0, 0.0), 1.0)], &[[0.0, 4.0], [6.0, 14.0], [16.0, 20.0]]);
        // touching it, and clear of it
        left(&[(v(10.0, 2.0), 2.0), (v(10.0, -7.0), 2.0)], &[[0.0, 20.0]]);
        left(&[(v(10.0, 2.0 - 1e-12), 2.0)], &[[0.0, 20.0]]);
        // over an end, past both ends, and up to an end
        left(&[(v(0.0, 0.0), 3.0)], &[[3.0, 20.0]]);
        left(&[(v(-5.0, 0.0), 2.0), (v(25.0, 0.0), 2.0)], &[[0.0, 20.0]]);
        left(&[(v(19.0, 0.0), 1.0)], &[[0.0, 18.0]]);
        // one in another, and two that share a stretch
        left(&[(v(10.0, 0.0), 4.0), (v(9.0, 0.0), 1.0)], &[[0.0, 6.0], [14.0, 20.0]]);
        left(&[(v(8.0, 0.0), 2.0), (v(11.0, 0.0), 2.0)], &[[0.0, 6.0], [13.0, 20.0]]);
        // all of it, and a stroke of no length
        left(&[(v(10.0, 0.0), 11.0)], &[]);
        assert!(stroke_past_circles(v(1.0, 1.0), v(1.0, 1.0), &[]).is_empty());
    }

    /// A stroke along x from 0 to 20: what lies inside one circle, by hand.
    #[test]
    fn a_stroke_keeps_what_lies_inside_a_circle() {
        let v = Vec2::new;
        let kept = |centre: Vec2, radius: f64| stroke_in_circle(v(0.0, 0.0), v(20.0, 0.0), centre, radius).map(|p| p.map(|q| [q.x, q.y]));
        let near = |got: Option<[[f64; 2]; 2]>, from: f64, to: f64| {
            got.is_some_and(|[a, b]| (a[0] - from).abs() < 1e-12 && (b[0] - to).abs() < 1e-12 && a[1].abs() < 1e-12 && b[1].abs() < 1e-12)
        };
        // 3, 4, 5
        assert!(near(kept(v(10.0, 3.0), 5.0), 6.0, 14.0));
        // over an end, past both, all of it
        assert!(near(kept(v(0.0, 0.0), 3.0), 0.0, 3.0));
        assert!(near(kept(v(19.0, 0.0), 4.0), 15.0, 20.0));
        assert!(near(kept(v(10.0, 0.0), 11.0), 0.0, 20.0));
        // touching it, clear of it, past its end, and a stroke of no length
        assert_eq!(kept(v(10.0, 2.0), 2.0), None);
        assert_eq!(kept(v(10.0, 7.0), 2.0), None);
        assert_eq!(kept(v(25.0, 0.0), 2.0), None);
        assert_eq!(stroke_in_circle(v(1.0, 1.0), v(1.0, 1.0), v(1.0, 1.0), 3.0), None);
    }
}
