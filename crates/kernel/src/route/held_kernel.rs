//! A kernel the composition root hands the router ([`register`]): its bodies are held in its own
//! form ([`solidcraft_kernel_api::HeldBody`]) and read through the kernel interface alone, so a
//! kernel built outside this tree makes bodies with no type the router names
//! (`docs/design/kernel-layer.md` §12, "Decoupling stages").
//!
//! The router asks the kernel first for each operation it routes this way; one the kernel does
//! not take (`None`), or answers with an error or a panic (logged), runs on solidcore as it would
//! with no kernel registered. Builds we ship register none.

use std::cell::RefCell;
use std::sync::{Arc, PoisonError, RwLock};

use solidcraft_kernel_api::{BackendError, HeldKernel};

static REGISTERED: RwLock<Option<Arc<dyn HeldKernel>>> = RwLock::new(None);

thread_local! {
    static SCOPED: RefCell<Option<Arc<dyn HeldKernel>>> = const { RefCell::new(None) };
}

/// Registers `kernel` for the whole program: from now on the router asks it first for the
/// operations it takes. The composition root calls this once, at start.
pub fn register(kernel: Arc<dyn HeldKernel>) {
    *REGISTERED.write().unwrap_or_else(PoisonError::into_inner) = Some(kernel);
}

/// The environment variable that names the kernel a run asks first, as for the loopback and
/// Open CASCADE builds (`SOLIDCRAFT_KERNEL=probe`, say).
pub const KERNEL_ENV: &str = "SOLIDCRAFT_KERNEL";

/// The kernels the router itself handles by name, never registered: solidcore (the default),
/// and the loopback and Open CASCADE of builds with those features.
const BUILT_IN: &[&str] = &["solidcore", "loopback", "occt"];

/// Of the kernels a binary is built with (`compiled`), the one `name` asks for; `None` for no
/// name, a kernel the router handles itself ([`BUILT_IN`]), or one this binary does not have.
pub fn choose(name: Option<&str>, compiled: &[Arc<dyn HeldKernel>]) -> Option<Arc<dyn HeldKernel>> {
    let name = name.map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n))?;
    compiled.iter().find(|k| k.backend().0 == name).cloned()
}

/// The composition root's one call: of the kernels this binary is built with (`compiled`, none
/// in the builds we ship), registers the one [`KERNEL_ENV`] names, and says which. A name this
/// binary has no kernel for is logged and solidcore runs every operation.
pub fn install(compiled: Vec<Arc<dyn HeldKernel>>) -> Option<&'static str> {
    let name = std::env::var(KERNEL_ENV).ok();
    match choose(name.as_deref(), &compiled) {
        Some(kernel) => {
            let chosen = kernel.backend().0;
            log::info!("{KERNEL_ENV}={chosen}: the kernel {chosen} makes the bodies it takes; solidcore the rest");
            register(kernel);
            Some(chosen)
        }
        None => {
            if let Some(name) = name.as_deref().map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n)) {
                let have: Vec<&str> = compiled.iter().map(|k| k.backend().0).collect();
                log::warn!("{KERNEL_ENV}={name}: this build has no such kernel (it has {have:?}); solidcore runs every operation");
            }
            None
        }
    }
}

/// `f` run with `kernel` asked first on this thread only, whatever is registered: for a test, or
/// work that compares kernels side by side. The thread's earlier choice comes back after, even
/// when `f` panics.
pub fn with<R>(kernel: Arc<dyn HeldKernel>, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Arc<dyn HeldKernel>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let before = self.0.take();
            SCOPED.with(|s| *s.borrow_mut() = before);
        }
    }
    let _restore = Restore(SCOPED.with(|s| s.borrow_mut().replace(kernel)));
    f()
}

/// The kernel asked first on this thread: the one [`with`] set, else the registered one.
fn active() -> Option<Arc<dyn HeldKernel>> {
    SCOPED.with(|s| s.borrow().clone()).or_else(|| REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone())
}

/// The active kernel's name: the one [`with`] set on this thread, else the registered one.
pub(crate) fn active_backend() -> Option<solidcraft_kernel_api::BackendId> {
    active().map(|k| k.backend())
}

/// The active kernel's answer to `ask`, `what` naming the operation, asked only where the
/// operation is the kernel's to make (its own bodies, or none). `None` when no kernel is active.
/// There is no fallback to solidcore: an operation the kernel does not take, or fails at, is the
/// step's error (an `unported (<gap>)` error names what is missing), counted
/// ([`unported_counts`]).
pub(crate) fn run<T>(what: &str, ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>) -> Option<crate::Result<T>> {
    let kernel = active()?;
    Some(match crate::guard(what, || ask(&*kernel).transpose().map_err(crate::KernelError::from)) {
        Ok(Some(made)) => Ok(made),
        Ok(None) => {
            unported(&format!("{what}: {} does not take it", kernel.backend()));
            Err(crate::KernelError::Failed(format!("unported ({} adapter): {what}: the adapter does not take it", kernel.backend())))
        }
        Err(e) => {
            unported(&format!("{what}: {} failed", kernel.backend()));
            Err(e)
        }
    })
}

static UNPORTED: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());

thread_local! {
    /// A solidcore operation on a body the active kernel holds: the outermost
    /// [`crate::guard`] returns it as the step's error ([`take_crossing`]).
    static CROSSING: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// Counts one step that failed because the active kernel did not make it ([`unported_counts`]).
fn unported(what: &str) {
    UNPORTED.lock().unwrap_or_else(PoisonError::into_inner).push(what.to_owned());
}

/// Every step that failed because the active kernel did not make it, by kind, with counts.
pub fn unported_counts() -> Vec<(String, u64)> {
    let mut counts = std::collections::BTreeMap::<String, u64>::new();
    for what in UNPORTED.lock().unwrap_or_else(PoisonError::into_inner).iter() {
        *counts.entry(what.clone()).or_default() += 1;
    }
    counts.into_iter().collect()
}

/// The solidcore operation on a held body this thread ran since the last call: the step's error
/// ([`crate::guard`]).
pub(crate) fn take_crossing() -> Option<crate::KernelError> {
    CROSSING.with(|c| c.borrow_mut().take()).map(|what| crate::KernelError::Failed(format!("unported (solidcore on a held body): {what}")))
}

/// Whether the active kernel adopts bodies it does not hold
/// ([`solidcraft_kernel_api::HeldKernel::adopts`]).
pub(crate) fn adopts() -> bool {
    active().is_some_and(|k| k.adopts())
}

static ADOPTIONS: std::sync::Mutex<std::collections::BTreeMap<String, u64>> = std::sync::Mutex::new(std::collections::BTreeMap::new());

/// Counts one body the active kernel adopted from its record, by who held it (`None`: solidcore):
/// each is a crossing between kernels, which [`adoptions`] reports.
pub(crate) fn adopted(from: Option<solidcraft_kernel_api::BackendId>) {
    let from = from.map_or("solidcore", |b| b.0);
    *ADOPTIONS.lock().unwrap_or_else(PoisonError::into_inner).entry(format!("from {from}")).or_insert(0) += 1;
}

/// Every body the active kernel adopted since the program started ([`adopted`]), by who held it.
pub fn adoptions() -> Vec<(String, u64)> {
    ADOPTIONS.lock().unwrap_or_else(PoisonError::into_inner).iter().map(|(k, &n)| (k.clone(), n)).collect()
}

/// Solidcore's own operation reading the record of a body the active kernel holds
/// ([`crate::Body`]'s op internals): the work is unported, counted ([`unported_counts`]), and the
/// outermost [`crate::guard`] fails the step with it.
pub(crate) fn crossed(what: &str) {
    unported(what);
    CROSSING.with(|c| {
        c.borrow_mut().get_or_insert_with(|| what.to_owned());
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_kernel_api::BackendId;

    #[derive(Debug)]
    struct Named(&'static str);

    impl HeldKernel for Named {
        fn backend(&self) -> BackendId {
            BackendId(self.0)
        }
    }

    /// The composition root picks the kernel the environment names from those it is built with;
    /// solidcore's own names and names it has no kernel for pick none.
    #[test]
    fn the_named_compiled_kernel_is_chosen() {
        let compiled: Vec<Arc<dyn HeldKernel>> = vec![Arc::new(Named("probe")), Arc::new(Named("other"))];
        let pick = |name: Option<&str>| choose(name, &compiled).map(|k| k.backend().0);
        assert_eq!(pick(Some("probe")), Some("probe"));
        assert_eq!(pick(Some(" other ")), Some("other"));
        for none in [None, Some(""), Some("solidcore"), Some("loopback"), Some("occt"), Some("missing")] {
            assert_eq!(pick(none), None, "{none:?}");
        }
        assert!(choose(Some("probe"), &[]).is_none(), "a build with no kernels compiled in picks none");
    }
}
