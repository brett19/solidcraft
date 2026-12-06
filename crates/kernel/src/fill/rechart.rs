//! A regular chart for a singular tensor chart: the exact pole atlas of
//! `scx_forms::fill::rechart` (atlas domains, the Duffy triangle of a corner pole), each piece an
//! exact restriction of the source.
use scx_forms::fill::rechart as geometry;
use scx_forms::fill::rechart::chart;
use scx_num::extent1d::Extent1d;
use scx_num::extent2d::Extent2d;
use scx_nurbs_surface::ParamAxis;
use solidcraft_geom::bspline::{HPoint, NurbsSurface};

use crate::scx::ScxBody;
use crate::{KernelError, Result};

mod pole;

/// `source` as scx's.
fn scx_of(source: &NurbsSurface) -> Result<scx_nurbs_surface::NurbsSurface<3>> {
    source.to_scx().ok_or_else(|| failed("scx does not take the surface's net"))
}

/// An scx surface as the kernel's tensor surface (homogeneous, u fastest).
pub(super) fn geom_of(s: &scx_nurbs_surface::NurbsSurface<3>) -> Result<NurbsSurface> {
    let (ku, kv) = (s.knot_vector(ParamAxis::U), s.knot_vector(ParamAxis::V));
    let points = s.points();
    let (nu, nv) = (ku.point_count(), kv.point_count());
    let mut ctrl = Vec::with_capacity(nu * nv);
    for j in 0..nv {
        for i in 0..nu {
            let p = points.get(i, j).ok_or_else(|| failed("control net shape"))?;
            let w = s.weights().and_then(|w| w.get(i, j).copied()).unwrap_or(1.0);
            ctrl.push(HPoint { x: p[0] * w, y: p[1] * w, z: p[2] * w, w });
        }
    }
    NurbsSurface::from_homogeneous([ku.degree(), kv.degree()], [ku.knots().to_vec(), kv.knots().to_vec()], ctrl).map_err(failed)
}

/// The rectangle of `domain` as a closed wire, counter-clockwise.
pub(super) fn rectangle([[u0, u1], [v0, v1]]: [[f64; 2]; 2]) -> [[f64; 2]; 4] {
    [[u0, v0], [u1, v0], [u1, v1], [u0, v1]]
}

/// A collinear tensor corner is singular even when its geometric boundary is
/// smooth. Express it as an explicit collapsed pole side, preserving the exact
/// rational surface instead of introducing an approximate corner fit.
pub(super) fn pole_atlas(source: &NurbsSurface, domain: [[f64; 2]; 2]) -> Result<Option<crate::Body>> {
    let source_scx = scx_of(source)?;
    if chart::singular_corner(&source_scx).map_err(failed)?.is_none() {
        return Ok(None);
    }
    let knots = source.knots();
    let domains = chart::atlas_domains([&knots[0], &knots[1]], domain).map_err(failed)?;
    let mut sheets = Vec::new();
    for domain in domains {
        let crop = restricted(source, domain)?;
        let wire = rectangle(domain).to_vec();
        let exact = crate::nurbs_region_sheet(&crop, &[wire])?;
        if super::checked_rechart(&exact).is_ok() {
            sheets.push(exact);
            continue;
        }
        let corner = chart::singular_corner(&scx_of(&crop)?).map_err(failed)?.ok_or_else(|| failed("a singular Bezier cell has no corner pole"))?;
        for corners in [[corner, (corner + 1) % 4, (corner + 3) % 4], [(corner + 2) % 4, (corner + 3) % 4, (corner + 1) % 4]] {
            let sheet = pole_triangle(&crop, corners)?;
            super::checked_rechart(&sheet)?;
            sheets.push(sheet);
        }
    }
    let sheet = crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-7)?;
    super::checked_rechart(&sheet)?;
    Ok(Some(sheet))
}

/// The sheet of the Duffy triangle of `source` on `corners`: one face over the triangle
/// surface's whole domain, its collapsed side a pole.
fn pole_triangle(source: &NurbsSurface, corners: [usize; 3]) -> Result<crate::Body> {
    geometry::triangle_parameters(source.domain(), corners).map_err(failed)?;
    let surface = pole::triangle(&scx_of(source)?, corners)?;
    let made = crate::scx::with_cx(|cx| scx_make::nurbs_sheet(surface, None, cx)).map_err(failed)?;
    Ok(crate::Body::of_scx(ScxBody::hold(made.body)))
}

/// Exact restriction, retaining original parameters and coefficient ordering.
pub(super) fn restricted(source: &NurbsSurface, domain: [[f64; 2]; 2]) -> Result<NurbsSurface> {
    let [[u0, u1], [v0, v1]] = domain;
    let (u, v) = (Extent1d::new(u0, u1), Extent1d::new(v0, v1));
    let (Some(u), Some(v)) = (u, v) else { return Err(failed("restriction domain")) };
    let output = scx_of(source)?.restrict(&Extent2d::from_intervals(u, v)).map_err(failed)?;
    geom_of(&output)
}

pub(super) fn failed(detail: impl std::fmt::Display) -> KernelError {
    KernelError::Invalid(format!("cannot rechart the subdivision surface: {detail}"))
}
