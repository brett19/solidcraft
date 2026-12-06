//! A body's display plan in the form the viewport evaluates on the GPU. The kernel plans with
//! scx-tess, so [`crate::ModelBody::gpu_plan_at`] shares the cached
//! [`crate::ModelBody::display_plan_at`] allocation directly without cloning it.

use scx_tess::TessPlan;

/// `plan` in the form the viewport evaluates on the GPU: scx-tess's plan, which the kernel's
/// already is.
pub fn gpu_plan(plan: &TessPlan) -> scx_tess::TessPlan {
    plan.clone()
}

#[cfg(test)]
mod tests {
    use solidcraft_values::Vec3;

    /// A body's GPU plan shares the display plan's single cached allocation per display quality,
    /// by the body and its clones (the viewport keys its uploads by it), without cloning it.
    #[test]
    fn a_bodys_gpu_plan_is_one_allocation_across_reads() {
        let body = solidcraft_kernel::box_solid(Vec3::ZERO, Vec3::new(10.0, 8.0, 4.0)).unwrap();
        let b = crate::ModelBody::new("Body1".into(), body, 0);
        let q = crate::display_quality::DisplayQuality::default();
        let first = b.gpu_plan_at(q).unwrap();
        assert!(std::sync::Arc::ptr_eq(&first, &b.display_plan_at(q).unwrap()));
        assert!(std::sync::Arc::ptr_eq(&first, &b.gpu_plan_at(q).unwrap()));
        assert!(std::sync::Arc::ptr_eq(&first, &b.clone().gpu_plan_at(q).unwrap()));
        assert!(std::sync::Arc::ptr_eq(&first, &b.refined_display(q, 0).unwrap().0));
        assert_eq!(*first, super::gpu_plan(&b.display_plan_at(q).unwrap()));
    }
}
