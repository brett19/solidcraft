//! Attach a kernel junction to the existing branch cage.
use super::{Cage, Result, bad};
use solidcraft_values::Vec3;

/// An ordered port: a branch's direction away from the junction, its ring of existing control
/// IDs, its radius, and whether the ring is consumed in reverse order.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Port {
    pub direction: Vec3,
    pub ring: Vec<usize>,
    pub radius: f64,
    pub reverse: bool,
}

pub(super) fn attach(cage: &mut Cage, center: Vec3, ports: &[Port], density: usize) -> Result<()> {
    use crate::scx_values::{from_points, point, vector};
    let ports = ports
        .iter()
        .map(|port| {
            let ring = port.ring.iter().map(|&v| Ok((v, point(cage.point(v)?)))).collect::<Result<Vec<_>>>()?;
            Ok(solidcraft_geom::form_services::form_pipe::junction::Port { direction: vector(port.direction), ring, radius: port.radius, reverse: port.reverse })
        })
        .collect::<Result<Vec<_>>>()?;
    let addition =
        solidcraft_geom::form_services::form_pipe::junction::append_geometry(cage.points.len(), cage.faces.len(), point(center), &ports, density)
            .map_err(|error| bad(&error.to_string()))?;
    cage.points.extend(from_points(&addition.points));
    cage.faces.extend(addition.faces);
    Ok(())
}
