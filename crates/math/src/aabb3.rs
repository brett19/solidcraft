//! The axis-aligned box round points in space (main's `cad_geom::values::Aabb3`).

use serde::{Deserialize, Serialize};
use solidcraft_values::{Vec3, wire::Arr};

use crate::Vec3Geom as _;
use crate::det::DetMath;

/// Axis-aligned bounding box.
#[serde_with::serde_as]
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aabb3 {
    #[serde_as(as = "Arr")]
    pub min: Vec3,
    #[serde_as(as = "Arr")]
    pub max: Vec3,
}

impl Default for Aabb3 {
    fn default() -> Self {
        Aabb3::EMPTY
    }
}

impl Aabb3 {
    pub const EMPTY: Aabb3 = Aabb3 {
        min: Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        max: Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
    };
    pub fn is_empty(&self) -> bool {
        !(self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z)
    }
    pub fn add(&mut self, p: Vec3) {
        if p.is_finite() {
            self.min = self.min.min(p);
            self.max = self.max.max(p);
        }
    }
    /// The box holding the images under `f` of its eight corners: for an affine `f` (a move, a
    /// turn, a mirror), the box of the image of every point of this box. Empty for an empty box.
    #[must_use]
    pub fn image_bounds(&self, mut f: impl FnMut(Vec3) -> Vec3) -> Aabb3 {
        let mut out = Aabb3::EMPTY;
        if self.is_empty() {
            return out;
        }
        let (lo, hi) = (self.min, self.max);
        for x in [lo.x, hi.x] {
            for y in [lo.y, hi.y] {
                for z in [lo.z, hi.z] {
                    out.add(f(Vec3::new(x, y, z)));
                }
            }
        }
        out
    }
    pub fn union(&self, o: &Aabb3) -> Aabb3 {
        if self.is_empty() {
            return *o;
        }
        if o.is_empty() {
            return *self;
        }
        Aabb3 { min: self.min.min(o.min), max: self.max.max(o.max) }
    }
    pub fn center(&self) -> Vec3 {
        if self.is_empty() { Vec3::ZERO } else { (self.min + self.max) * 0.5 }
    }
    pub fn size(&self) -> Vec3 {
        if self.is_empty() { Vec3::ZERO } else { self.max - self.min }
    }
    pub fn diagonal(&self) -> f64 {
        self.size().len()
    }
    /// The point at the given fractions of the way from the least to the greatest corner.
    #[must_use]
    pub fn point_at_fractions(&self, fractions: Vec3) -> Vec3 {
        let between = |low: f64, high: f64, fraction: f64| {
            if low.is_sign_negative() == high.is_sign_negative() {
                low + (high - low) * fraction
            } else {
                // The difference between corners of opposite signs can overflow even inside the box.
                (1.0 - fraction) * low + fraction * high
            }
        };
        Vec3::new(
            between(self.min.x, self.max.x, fractions.x),
            between(self.min.y, self.max.y, fractions.y),
            between(self.min.z, self.max.z, fractions.z),
        )
    }
    /// The sum of the distances of its two corners from the origin, scaled before measuring.
    #[must_use]
    pub fn scaled_corner_lengths(&self, scale: f64) -> f64 {
        let length = |corner: Vec3| {
            let p = corner * scale;
            p.x.det_hypot(p.y).det_hypot(p.z)
        };
        length(self.min) + length(self.max)
    }
    /// Which side of a plane holds this box, given its least and greatest signed heights.
    /// Positive is the normal's side. A crossing or an uncertain side gives `None`.
    /// The ordinary half-space cut counts contact within a billionth of the box scale
    /// as lying on the plane. A caller skipping construction must instead supply the
    /// fitting and model tolerances and clear all three margins strictly.
    #[must_use]
    pub fn half_space_side(&self, [lo, hi]: [f64; 2], clearance: Option<[f64; 2]>) -> Option<bool> {
        if !lo.is_finite() || !hi.is_finite() || lo > hi {
            return None;
        }
        let size = self.diagonal();
        let tol = 1e-9 * (1.0 + size);
        let (above, below) = if let Some([fit, model]) = clearance {
            if ![size, fit, model].into_iter().all(|v| v.is_finite() && v > 0.0) {
                return None;
            }
            let margin = tol.max(fit).max(model);
            (lo > margin, hi < -margin)
        } else {
            (lo >= -tol, hi <= tol)
        };
        match (above, below) {
            (true, false) => Some(true),
            (false, true) => Some(false),
            _ => None,
        }
    }
    /// Whether a box that [`Aabb3::half_space_side`], without a clearance, takes to lie on one
    /// side of a plane still reaches past it by a slab: `heights` are its eight corners' signed
    /// heights over the plane, corner `k` at the greatest x where bit 0 of `k` is set, y where
    /// bit 1 is and z where bit 2 is, and all four corners of one side of the box lie past the
    /// plane by more than `contact`, the distance at which two faces touch. The billionth of the
    /// box scale is more than that from a size of `1e9 * contact` up. A plane that tilts by
    /// rounding, so that it passes one edge of the side and not the other, or a corner and its
    /// three neighbours, leaves a wedge that thins out to nothing: no slab. A height that is
    /// not finite tells nothing: no slab either.
    #[must_use]
    pub fn half_space_leaves_slab(&self, heights: [f64; 8], contact: f64) -> bool {
        if !contact.is_finite() || contact <= 0.0 || !heights.iter().all(|h| h.is_finite()) {
            return false;
        }
        let ends = heights.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], h| [lo.min(*h), hi.max(*h)]);
        let past = |other: f64| {
            [1, 2, 4].into_iter().any(|bit| {
                [0, bit].into_iter().any(|end| heights.iter().enumerate().filter(|(k, _)| k & bit == end).all(|(_, h)| h * other > contact))
            })
        };
        match self.half_space_side(ends, None) {
            Some(true) => past(-1.0),
            Some(false) => past(1.0),
            None => false,
        }
    }
    /// The box grown by `by` on every side; an empty box stays empty.
    pub fn inflated(&self, by: f64) -> Aabb3 {
        if self.is_empty() {
            return *self;
        }
        let d = Vec3::new(by, by, by);
        Aabb3 { min: self.min - d, max: self.max + d }
    }
    /// [`Aabb3::inflated`], each side rounded outward: no point within `by` of the box along an
    /// axis is lost to rounding. An empty box stays empty.
    #[must_use]
    pub fn inflated_outward(&self, by: f64) -> Aabb3 {
        let grown = self.inflated(by);
        if grown.is_empty() {
            return grown;
        }
        let (min, max) = (grown.min, grown.max);
        Aabb3 {
            min: Vec3::new(min.x.next_down(), min.y.next_down(), min.z.next_down()),
            max: Vec3::new(max.x.next_up(), max.y.next_up(), max.z.next_up()),
        }
    }
    /// Whether `p` lies in the box, its sides included (never in an empty box, never for NaN).
    pub fn contains(&self, p: Vec3) -> bool {
        p.x >= self.min.x && p.y >= self.min.y && p.z >= self.min.z && p.x <= self.max.x && p.y <= self.max.y && p.z <= self.max.z
    }
    /// How far `p` lies from the box: 0 in it or on its sides, infinite from an empty box. Not
    /// meaningful for a point or box that is not finite.
    pub fn distance_to(&self, p: Vec3) -> f64 {
        let d = (self.min - p).max(p - self.max).max(Vec3::ZERO);
        crate::det::hypot(crate::det::hypot(d.x, d.y), d.z)
    }
    /// The distance between the two boxes' nearest points: 0 when they meet.
    pub fn distance_to_box(&self, o: &Aabb3) -> f64 {
        let d = (self.min - o.max).max(o.min - self.max).max(Vec3::ZERO);
        crate::det::hypot(crate::det::hypot(d.x, d.y), d.z)
    }
    /// The box both hold: empty when they do not meet.
    pub fn intersection(&self, o: &Aabb3) -> Aabb3 {
        Aabb3 { min: self.min.max(o.min), max: self.max.min(o.max) }
    }
    /// Whether the two boxes share a point (never when either is empty).
    pub fn meets(&self, o: &Aabb3) -> bool {
        self.min.x <= o.max.x
            && o.min.x <= self.max.x
            && self.min.y <= o.max.y
            && o.min.y <= self.max.y
            && self.min.z <= o.max.z
            && o.min.z <= self.max.z
    }
}

/// The box around the finite points (non-finite ones are skipped, as [`Aabb3::add`] does).
impl FromIterator<Vec3> for Aabb3 {
    fn from_iter<I: IntoIterator<Item = Vec3>>(points: I) -> Aabb3 {
        let mut b = Aabb3::EMPTY;
        b.extend(points);
        b
    }
}

impl Extend<Vec3> for Aabb3 {
    fn extend<I: IntoIterator<Item = Vec3>>(&mut self, points: I) {
        for p in points {
            self.add(p);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_inflated_outward_holds_the_rounded_one_inside_it() {
        let b = Aabb3 { min: Vec3::new(0.1, -7.3, 1e6), max: Vec3::new(0.3, -7.1, 1e6 + 0.7) };
        let (near, out) = (b.inflated(0.2), b.inflated_outward(0.2));
        assert!(out.min.x < near.min.x && out.min.y < near.min.y && out.min.z < near.min.z, "{out:?}");
        assert!(out.max.x > near.max.x && out.max.y > near.max.y && out.max.z > near.max.z, "{out:?}");
        assert!(out.contains(near.min) && out.contains(near.max));
        assert!(Aabb3::EMPTY.inflated_outward(0.2).is_empty());
    }
}
