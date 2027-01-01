//! The kernel the whole program is switched to. It is one for the process, so this is the only test here:
//! beside others it would change the kernel under them.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::sync::Arc;

use solidcraft_kernel::held_kernel::{WorkKernel, first, offer, route_for_a_cache, switch, switch_to_start};
use solidcraft_kernel::{kernel_route, route_spelling};
use solidcraft_kernel_api::{BackendId, HeldKernel};

#[derive(Debug)]
struct Named(&'static str);

impl HeldKernel for Named {
    fn backend(&self) -> BackendId {
        BackendId(self.0)
    }
}

/// A switch made inside a design's work is the program's: the work stays on its own kernel, and the
/// program is on the other after. A cache kept on disk, a report and a saved design tell the program's
/// kernel, the same one alone for a design, and scx apart.
#[test]
fn a_switch_inside_work_is_the_programs() {
    let cache = |want: Option<&str>| assert_eq!(route_for_a_cache().as_deref(), want);
    let named = |want: &str| {
        assert_eq!(kernel_route().route, format!("all {want}"));
        assert_eq!(route_spelling().get("*").map(String::as_str), Some(want));
    };
    offer(vec![Arc::new(Named("alt"))]);
    assert_eq!(WorkKernel::named(" alt ").unwrap().name(), "alt");
    assert!(WorkKernel::named("missing").is_err());
    cache(None);
    named("scx");
    WorkKernel::only(Arc::new(Named("probe"))).run(|| {
        switch(Some("alt")).unwrap();
        cache(Some("route:*=probe alone"));
        named("probe");
    });
    assert_eq!(first().as_deref(), Some("alt"));
    cache(Some("route:*=alt"));
    named("alt");
    WorkKernel::only(Arc::new(Named("alt"))).run(|| cache(Some("route:*=alt alone")));
    WorkKernel::scx().run(|| {
        cache(None);
        named("scx");
    });
    assert!(switch(Some("missing")).is_err());
    assert_eq!(first().as_deref(), Some("alt"), "a switch that fails changes nothing");
    assert!(switch_to_start());
    assert_eq!(first(), None, "the program started on scx, not on the work's kernel");
    cache(None);
    named("scx");
}
