//! Sweep and loft inputs between this crate's types and the kernel interface's plain data
//! ([`solidcraft_kernel_api::sweep`]): copies field for field, for a kernel that takes them.

use solidcraft_geom::prelude::*;
use solidcraft_kernel_api::{PathSpan, PointPiece, SpaceSpan, SweepOptions};
use solidcraft_math::det::DetMath;
use solidcraft_values::{Plane, Vec3};

use crate::PathSeg;
use crate::point_path::{PathPiece, PointPath};

pub(crate) fn span(s: &PathSeg) -> PathSpan {
    match *s {
        PathSeg::Line { a, b } => PathSpan::Line { a, b },
        PathSeg::Arc { a, center, axis, angle } => PathSpan::Arc { a, center, axis, angle },
        PathSeg::Curve { plane, seg } => PathSpan::Curve { plane, seg },
        PathSeg::Bezier(b) => PathSpan::Bezier(SpaceSpan { ctrl: b.ctrl().iter().map(|q| [q.x, q.y, q.z, q.w]).collect() }),
        PathSeg::Helix { a, center, axis, angle, rise } => PathSpan::Helix { a, center, axis, angle, rise },
    }
}

pub(crate) fn spans(path: &[PathSeg]) -> Vec<PathSpan> {
    path.iter().map(span).collect()
}

/// `plane` turned by the options' `lean` about the direction of travel where `path` starts, and the
/// options without it: the lean turns the profile before the path carries it, so scx is given the
/// turned profile.
pub(crate) fn leaned(plane: &Plane, path: &[PathSeg], ctl: &SweepOptions) -> crate::Result<(Plane, SweepOptions)> {
    let options = SweepOptions { lean: 0.0, ..ctl.clone() };
    if ctl.lean == 0.0 {
        return Ok((*plane, options));
    }
    let way = path.first().and_then(|first| Some((first.start(), first.tangents()?.0.normalized()?)));
    let (at, axis) = way.ok_or_else(|| crate::KernelError::Invalid("a path segment has no direction".into()))?;
    let (sin, cos) = ctl.lean.det_sin_cos();
    let turned = |v: Vec3| v * cos + axis.cross(v) * sin + axis * (axis.dot(v) * (1.0 - cos));
    Ok((Plane { origin: at + turned(plane.origin - at), x: turned(plane.x), y: turned(plane.y) }, options))
}

pub(crate) fn point_path(p: &PointPath) -> solidcraft_kernel_api::PointPath {
    let piece = |x: &PathPiece| match x {
        PathPiece::Polyline(pts) => PointPiece::Polyline(pts.clone()),
        PathPiece::Spline { fit, reversed } => PointPiece::Spline { fit: fit.clone(), reversed: *reversed },
        PathPiece::Segs(s) => PointPiece::Spans(spans(s)),
    };
    solidcraft_kernel_api::PointPath { pieces: p.pieces.iter().map(piece).collect() }
}
