//! The swept volume of a body (everything it passes through as a slide, a turn or a screw carries
//! it), built by scx (`scx_make::sweep_solid`): the interface's motion handed to it, its refusals
//! made the kernel's own error.

use scx_make::Motion;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::sweep::SolidMotion;

use crate::body::Body;
use crate::scx::ScxBody;
use crate::{KernelError, Result};

/// The swept volume of `b` under `motion`.
///
/// # Errors
/// [`KernelError::Invalid`] for a motion or a face scx refuses by name (its reason kept);
/// [`KernelError::Failed`] when the build fails. A screw with a rise is unported: scx does not
/// build its helical walls yet.
pub fn swept_volume(b: &Body, motion: &SolidMotion) -> Result<Body> {
    let brep = b.scx()?;
    let p = |v: solidcraft_values::Vec3| Point3::new(v.x, v.y, v.z);
    let d = |v: solidcraft_values::Vec3| XVec3::new(v.x, v.y, v.z);
    let motion = match *motion {
        SolidMotion::Slide { by } => Motion::Translate(d(by)),
        SolidMotion::Turn { angle, .. } if !(angle.abs() < std::f64::consts::TAU) => {
            return Err(KernelError::Invalid(format!("a turn of {angle} radians is a whole turn or more: a swept turn is short of a whole turn")));
        }
        SolidMotion::Turn { point, axis, angle } => Motion::Turn { origin: p(point), axis: d(axis), angle },
        SolidMotion::Screw { point, axis, angle, rise } => {
            if !(angle.is_finite() && angle != 0.0 && rise.is_finite()) {
                return Err(KernelError::Invalid("a screw needs a turn and a finite rise".into()));
            }
            Motion::Screw { origin: p(point), axis: d(axis), angle, pitch: rise * std::f64::consts::TAU / angle.abs() }
        }
    };
    let swept = crate::scx::with_cx(|cx| scx_make::sweep_solid(brep, &motion, cx)).map_err(|e| match e {
        scx_make::SweepSolidError::Refused(r) => KernelError::Invalid(format!("swept volume: {r:?}")),
        scx_make::SweepSolidError::Unsupported(
            u @ (scx_make::SweepSolidUnsupported::Screw
            | scx_make::SweepSolidUnsupported::ScrewFace { .. }
            | scx_make::SweepSolidUnsupported::ScrewSplit { .. }),
        ) => KernelError::from(crate::scx::gaps::unported(
            crate::scx::gaps::Gap::ScxRefuses,
            format!(
                "the swept volume of a screw that advances along its axis: scx_make::sweep_solid builds slides and turns, not yet a screw's helical walls ({u:?})"
            ),
        )),
        scx_make::SweepSolidError::Unsupported(u) => KernelError::from(crate::scx::gaps::unported(crate::scx::gaps::Gap::ScxRefuses, format!("scx_make::sweep_solid: {u:?}"))),
        e => KernelError::Failed(format!("swept volume: {e:?}")),
    })?;
    Ok(Body::of_scx(ScxBody::hold(swept.body)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box slid aslant through the interface: brep-bench's swept/box-slid-aslant (MIT OR
    /// Apache-2.0), 812 exactly.
    #[test]
    fn a_box_slid_aslant_through_the_interface() {
        let v = solidcraft_values::Vec3::new;
        let b = crate::box_solid(v(0.0, 0.0, 0.0), v(10.0, 6.0, 4.0)).unwrap();
        let swept = crate::swept_volume(&b, &SolidMotion::Slide { by: v(8.0, 5.0, 3.0) }).unwrap();
        let volume = crate::measure(&swept).unwrap().volume;
        assert!((volume - 812.0).abs() < 1e-6, "{volume}");
    }

    /// A whole turn is refused by name, the reason kept.
    #[test]
    fn a_whole_turn_is_refused_by_name() {
        let v = solidcraft_values::Vec3::new;
        let b = crate::box_solid(v(5.0, 0.0, 0.0), v(6.0, 1.0, 1.0)).unwrap();
        let r = crate::swept_volume(&b, &SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(0.0, 0.0, 1.0), angle: 7.0 });
        assert!(matches!(&r, Err(KernelError::Invalid(why)) if why.contains("whole")), "{r:?}");
    }
}
