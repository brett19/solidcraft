//! SolidCraft's shared maths on plain values.
//!
//! A feature's maths is the feature crate's own, on the plain values of `solidcraft-values` ([`Vec2`],
//! [`Vec3`]). What several features need lives here once: dot and cross products, lengths,
//! directions and interpolation ([`Vec2Geom`], [`Vec3Geom`]) and the unit vector ([`UnitVec3`]).
//! No feature crate keeps a maths module of its own, and none calls a kernel crate for it: a
//! kernel is reached through `kernel-api` only, for work on bodies, curves and surfaces.
//!
//! `use solidcraft_math::prelude::*` brings the traits into scope.
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]

mod aabb2;
mod aabb3;
pub mod about_line;
pub mod affine;
pub mod analytic;
pub mod annotation;
pub mod arc_bands;
pub mod arc_fit;
pub mod arc_start;
pub mod axis_geom;
pub mod bands;
pub mod bend_clearance;
pub mod bend_side;
pub mod box_parts;
pub mod cable_split;
pub mod cage_merge;
/// Curves and joints end to end under main's module name (`cad_geom::chain`).
pub mod chain {
    pub use crate::curve_joins::even_steps;
    pub use crate::joint_chain::*;
    pub use crate::tangent_chain::*;
}
/// The spacing of copies along a path by a straight line (a Pattern on Path's chain links).
pub mod chord_step;
pub mod circle_points;
pub mod close_points;
pub mod conic_segment;
pub mod conjugate;
pub mod corner_section;
pub mod correlation;
pub mod cover;
pub mod csg;
pub mod curve_joins;
pub mod cylinder;
pub mod det;
pub mod dimension;
pub mod edge_ends;
pub mod ellipse_distance;
pub mod exact;
pub mod extrude;
pub mod facet_side;
pub mod facing;
pub mod failure_limit;
pub mod fair_chain;
pub mod fillet_reach;
pub mod film_rays;
pub mod frame;
pub mod heavier_glyph;
pub mod interval;
pub mod isolated;
mod joint_chain;
pub mod label_place;
pub mod lay_against;
pub mod lead_in;
pub mod least_width;
pub mod line_pair;
pub mod linear_range;
pub mod loop_close;
pub mod loop_corner;
pub mod loop_flatten;
pub mod loop_lines;
pub mod mass;
pub mod mirror_image;
pub mod moved_end;
pub mod moved_profile;
pub mod narrow_bump;
pub mod normal_tail;
pub mod offset_ends;
pub mod panel_drill;
pub mod paper_snap;
pub mod parted;
pub mod path;
pub mod path_trim;
pub mod placed_copy;
pub mod planar;
mod plane;
pub mod plane_geom;
pub mod plate_layout;
pub mod plate_samples;
pub mod polyline;
pub mod process_drift;
pub mod process_spread;
pub mod profile;
pub mod random_shapes;
pub mod ray_frame;
pub mod rigid;
pub mod rigid_match;
/// Chains and rings under main's module name (`cad_geom::ring`).
pub mod ring {
    pub use crate::ring_chain::*;
}
#[path = "chain.rs"]
mod ring_chain;
pub mod ring_section;
pub mod round_form;
pub mod round_reach;
pub mod round_step;
pub mod rounded_line;
pub mod runs_along;
pub mod scatter;
pub mod section_line;
pub mod section_path;
pub mod section_points;
pub mod shadow_strips;
pub mod shared_spread;
pub mod sheet_corner;
pub mod sheet_crossing;
pub mod sheet_tear;
pub mod simplify;
pub mod size_walls;
pub mod sketch;
pub mod space_points;
pub mod space_section;
pub mod split_curve;
pub mod spread;
pub mod spread_sum;
pub mod stepped_lines;
pub mod stock_surf;
pub mod strokes_past_circles;
pub mod symmetry;
pub mod tangent_chain;
pub mod tangent_draft;
#[cfg(test)]
mod test_rng;
mod text_corner;
pub mod thickness_ramp;
pub mod tolerance_stack;
pub mod torus_view;
pub mod touch;
pub mod track;
pub mod trial_counts;
pub mod turned_wall;
mod unit_vec3;
mod vec;
/// The vector maths under main's module name (`cad_geom::vec_geom`).
pub mod vec_geom {
    pub use crate::EPS;
    pub use crate::vec::*;
}
pub mod vector;
pub mod view_orientation;
pub mod view_part;
pub mod wide_ring;

pub use aabb2::{Aabb2, EdgeSnap, Snapped};
pub use aabb3::Aabb3;
pub use planar::Box2;
pub use plane::PlaneGeom;
pub use profile::ArcMap;
pub use profile::Loop2Geom;
pub use profile::MAX_DERIVATIVE_ORDER;
pub use profile::PreparedRegion2;
pub use profile::Region2Geom;
pub use profile::RegionClip;
pub use profile::Seg2Geom;
pub use profile::Similarity2;
pub use profile::bezier;
pub use profile::binom;
pub use profile::coordinates;
pub use profile::regions_apart;
pub use rigid::{Rigid2, Rigid3};
pub use ring_chain::*;
pub use solidcraft_values::{Loop2, MAX_BEZIER_CTRL, MAX_BEZIER_DEGREE, Plane, Region2, Seg2, Vec2, Vec3};
pub use text_corner::{TextCorner, WidestPlacement, cubic_cleanup_corners, cubic_cleanup_corners_for_diagonal, cubic_widest_placement};
pub use unit_vec3::UnitVec3;
pub use vec::UNIT_ZERO_SQ;
pub use vec::Vec2Geom;
pub use vec::Vec3Geom;
pub use vec::{line_point_distance, nearest_on_polylines, span_along};

/// A computation refused for its input (numbers that are not finite, a map that cannot be
/// formed): main's `cad_geom::Refused`, for the maths moved here from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refused;

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("invalid argument")
    }
}

impl std::error::Error for Refused {}

/// What two lengths or coordinates may differ by and still be taken as equal.
pub const EPS: f64 = 1e-9;

/// The maths traits, for a glob import.
pub mod prelude {
    pub use crate::Loop2Geom as _;
    pub use crate::PlaneGeom as _;
    pub use crate::Region2Geom as _;
    pub use crate::Seg2Geom as _;
    pub use crate::Vec2Geom as _;
    pub use crate::Vec3Geom as _;
    pub use crate::det::DetMath as _;
}
