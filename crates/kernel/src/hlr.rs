//! Exact orthographic hidden lines for placed scx bodies, and the silhouettes of their curved
//! faces: scx's (`scx_hlr`). See `docs/drawing-hlr.md` for the contract and its measured limits.

pub use scx_hlr::*;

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
