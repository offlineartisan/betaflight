//! Minimal GEDK telemetry view for `betaflight_filters`.

use gedk::prelude::*;

use crate::dsp::{Backend, FilterTelemetry};

/// Renders the latest Betaflight filter outputs and LMA drift comparison.
pub struct BetaflightFiltersView {
    pub telemetry: FilterTelemetry,
    pub backend: Backend,
}

impl BetaflightFiltersView {
    pub fn new(telemetry: FilterTelemetry, backend: Backend) -> Self {
        Self { telemetry, backend }
    }
}

impl Render for BetaflightFiltersView {
    fn render(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement {
        let t = self.telemetry;
        div()
            .size_full()
            .flex()
            .flex_col()
            .gap(px(12.0))
            .p(px(16.0))
            .bg(rgb(0x16181d))
            .text_color(white())
            .child(format!(
                "betaflight_filters GEDK — backend: {}",
                self.backend.as_str()
            ))
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap(px(4.0))
                    .child(format!("PT1:        {:.5}", t.pt1_last))
                    .child(format!("PT2:        {:.5}", t.pt2_last))
                    .child(format!("PT3:        {:.5}", t.pt3_last))
                    .child(format!("SVF LP:     {:.5}", t.svf_lp_last))
                    .child(format!("SVF Notch:  {:.5}", t.svf_notch_last))
                    .child(format!(
                        "RPM Notch:  [{:.4}, {:.4}, {:.4}]",
                        t.rpm_notch_last[0], t.rpm_notch_last[1], t.rpm_notch_last[2]
                    ))
                    .child(format!("Phase Comp: {:.5}", t.phase_comp_last))
                    .child(format!("Slew:       {:.5}", t.slew_last))
                    .child(format!("Simple LP:  {}", t.simple_lp_last)),
            )
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap(px(4.0))
                    .child(format!("LMA f32 tail max:   {:.3e}", t.lma_f32_tail_max))
                    .child(format!("LMA Q24 tail max:   {:.3e}", t.lma_fixed_tail_max)),
            )
    }
}
