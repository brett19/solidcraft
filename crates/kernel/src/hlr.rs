//! Exact orthographic hidden lines for placed scx bodies, and the silhouettes of their curved
//! faces: scx's (`scx_hlr`). See `docs/drawing-hlr.md` for the contract and its measured limits.

pub use scx_brep::{EdgeId, FaceId};
pub use scx_hlr::*;

use std::sync::Arc;

use scx_num::frame::Frame;

/// The hidden-line drawing of `bodies`, each placed by its frame, under `view`
/// ([`scx_hlr::prepare`] then [`Scene::hidden_lines`]), on one call's budget and stop.
///
/// # Errors
/// The kernel's refusal: an invalid placement or view, a budget exceeded, cancelled.
pub fn hidden_lines(bodies: &[(&scx_brep::Brep, Frame)], view: &View) -> Result<Drawing, HlrError> {
    crate::scx::with_cx(|cx| {
        let scene = prepare(bodies, cx)?;
        scene.hidden_lines(view, cx)
    })
}

/// The hidden-line drawing of `bodies`, each placed by its frame, under `view`, leaving out
/// `omissions`, within `budget` work (less when the work over this thread sets less) and under
/// that work's stop.
///
/// # Errors
/// The kernel's refusal: a body with no B-rep (a mesh body), an invalid placement or view, a
/// budget exceeded, cancelled ([`HlrError::Stopped`]). A mesh body is refused as a bad placement.
pub fn hidden_lines_within(bodies: &[(&crate::Body, Frame)], view: &View, omissions: &Omissions, budget: u64) -> Result<Drawing, HlrError> {
    let mut breps = Vec::with_capacity(bodies.len());
    for (at, (body, frame)) in bodies.iter().enumerate() {
        // A mesh body has nothing to place in the scene.
        breps.push((body.scx().map_err(|_| HlrError::BadPlacement { body: at })?, *frame));
    }
    let doc = scx_brep::Document::default();
    let stop = Arc::new(scx_num::budget::Stop::new());
    let over = crate::stop::current();
    let hook: crate::stop::StopHook = {
        let stop = Arc::clone(&stop);
        Arc::new(move || stop.set())
    };
    let limit = over.as_ref().and_then(|s| s.work_limit()).map_or(budget, |limit| limit.min(budget));
    if let Some(over) = &over {
        over.on_stop(&hook);
        if over.is_stopped() {
            stop.set();
        }
    }
    let mut plain = scx_brep::op::PlainCx::with_budget(limit);
    let mut cx = plain.cx_stopping(&doc, &stop);
    let scene = prepare(&breps, &mut cx)?;
    scene.hidden_lines_without(view, omissions, &mut cx)
}

/// A curve's accuracy on a view's paper: its deviation scaled as the view scales the curve (by
/// the paper map's scale); an analytic curve stays analytic.
pub fn accuracy_on_paper(
    frame: &solidcraft_geom::drawing_view::ViewFrame,
    accuracy: solidcraft_geom::section::CurveAccuracy,
) -> solidcraft_geom::section::CurveAccuracy {
    use solidcraft_geom::section::CurveAccuracy;
    let scale = frame.paper_map().scale();
    match accuracy {
        CurveAccuracy::Analytic => CurveAccuracy::Analytic,
        CurveAccuracy::Bounded { max_deviation_mm } => CurveAccuracy::Bounded { max_deviation_mm: max_deviation_mm * scale },
        CurveAccuracy::Sampled { max_sample_deviation_mm } => CurveAccuracy::Sampled { max_sample_deviation_mm: max_sample_deviation_mm * scale },
    }
}

#[cfg(test)]
mod tests {
    /// On a 2:1 view a bound doubles, and an analytic curve stays analytic.
    #[test]
    fn an_accuracy_on_paper_scales_with_the_view() {
        use solidcraft_geom::drawing_view::{NamedView, ViewFrame};
        use solidcraft_geom::section::CurveAccuracy;
        use solidcraft_values::Vec2;
        let frame = ViewFrame::new(NamedView::Front.basis(), "2:1".parse().unwrap(), Vec2::new(50.0, 10.0), Vec2::new(210.0, 148.5)).unwrap();
        let bounded = CurveAccuracy::Bounded { max_deviation_mm: 0.01 };
        assert_eq!(super::accuracy_on_paper(&frame, bounded), CurveAccuracy::Bounded { max_deviation_mm: 0.02 });
        assert_eq!(super::accuracy_on_paper(&frame, CurveAccuracy::Analytic), CurveAccuracy::Analytic);
    }
}
