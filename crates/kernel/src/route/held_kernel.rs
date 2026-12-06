//! The kernel that makes bodies ([`HeldKernel`]): scx ([`crate::scx::ScxKernel`]) unless the
//! composition root registers another ([`register`]) or a thread runs under one ([`with`]). Its
//! bodies are held in its own form ([`solidcraft_kernel_api::HeldBody`]). There is no fallback:
//! an operation the kernel does not take, or fails at, is the step's error, counted per thread
//! ([`unported_counts`]).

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

/// The environment variable that names the kernel a run uses (`SOLIDCRAFT_KERNEL=probe`, say).
pub const KERNEL_ENV: &str = "SOLIDCRAFT_KERNEL";

/// The kernel the router runs by default, never registered by name: scx.
const BUILT_IN: &[&str] = &[crate::scx::NAME];

/// Of the kernels a binary is built with (`compiled`), the one `name` asks for; `None` for no
/// name, a kernel the router handles itself ([`BUILT_IN`]), or one this binary does not have.
pub fn choose(name: Option<&str>, compiled: &[Arc<dyn HeldKernel>]) -> Option<Arc<dyn HeldKernel>> {
    let name = name.map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n))?;
    compiled.iter().find(|k| k.backend().0 == name).cloned()
}

/// The composition root's one call: of the kernels this binary is built with (`compiled`, none
/// in the builds we ship), registers the one [`KERNEL_ENV`] names, and says which. A name this
/// binary has no kernel for is logged and scx runs every operation.
pub fn install(compiled: Vec<Arc<dyn HeldKernel>>) -> Option<&'static str> {
    let name = std::env::var(KERNEL_ENV).ok();
    match choose(name.as_deref(), &compiled) {
        Some(kernel) => {
            let chosen = kernel.backend().0;
            log::info!("{KERNEL_ENV}={chosen}: the kernel {chosen} makes the bodies");
            register(kernel);
            Some(chosen)
        }
        None => {
            if let Some(name) = name.as_deref().map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n)) {
                let have: Vec<&str> = compiled.iter().map(|k| k.backend().0).collect();
                log::warn!("{KERNEL_ENV}={name}: this build has no such kernel (it has {have:?}); scx runs every operation");
            }
            None
        }
    }
}

/// `f` run with `kernel` as the kernel on this thread only, whatever is registered: for a test, or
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

/// The kernel on this thread: the one [`with`] set, else the registered one, else scx.
fn active() -> Arc<dyn HeldKernel> {
    SCOPED
        .with(|s| s.borrow().clone())
        .or_else(|| REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone())
        .unwrap_or_else(|| Arc::new(crate::scx::ScxKernel))
}

/// The active kernel's name.
pub(crate) fn active_backend() -> solidcraft_kernel_api::BackendId {
    active().backend()
}

/// The active kernel itself.
pub(crate) fn active_kernel() -> Arc<dyn HeldKernel> {
    active()
}

/// `kernel`'s answer to `ask`, `what` naming the operation, or `None` when it does not take the
/// operation (not counted: the caller decides what runs it instead). A failure is counted
/// ([`unported_counts`]).
pub(crate) fn run_with<T>(kernel: &dyn HeldKernel, what: &str, ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>) -> Option<crate::Result<T>> {
    match crate::guard(what, || ask(kernel).transpose().map_err(crate::KernelError::from)) {
        Ok(made) => made.map(Ok),
        // Stopped by the token over this work (a closed design, a cancelled dialog): the
        // kernel's own stop, not a gap.
        Err(_) if crate::Stop::current().is_some_and(|s| s.is_stopped()) => Some(Err(crate::KernelError::from(BackendError::Cancelled(what.to_owned())))),
        Err(e) => {
            unported(&format!("{what}: {} failed", kernel.backend()));
            Some(Err(e))
        }
    }
}

/// The active kernel's answer to `ask`, `what` naming the operation. An operation the kernel
/// does not take, or fails at, is the step's error (an `unported (<gap>)` error names what is
/// missing), counted ([`unported_counts`]).
pub(crate) fn run<T>(what: &str, ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>) -> crate::Result<T> {
    let kernel = active();
    run_with(&*kernel, what, ask).unwrap_or_else(|| {
        unported(&format!("{what}: {} does not take it", kernel.backend()));
        Err(crate::KernelError::Failed(format!("unported ({}): {what}: the kernel does not take it", kernel.backend())))
    })
}

thread_local! {
    /// The steps this thread could not make ([`unported_counts`]); per thread, so tests running
    /// side by side count only their own.
    static UNPORTED: RefCell<std::collections::BTreeMap<String, u64>> = const { RefCell::new(std::collections::BTreeMap::new()) };
}

/// Counts one step that failed because the active kernel did not make it ([`unported_counts`]).
pub(crate) fn unported(what: &str) {
    UNPORTED.with(|u| *u.borrow_mut().entry(what.to_owned()).or_insert(0) += 1);
}

/// Every step on this thread that failed because the active kernel did not make it, by kind,
/// with counts.
pub fn unported_counts() -> Vec<(String, u64)> {
    UNPORTED.with(|u| u.borrow().iter().map(|(k, &n)| (k.clone(), n)).collect())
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
    /// scx's own name and names it has no kernel for pick none.
    #[test]
    fn the_named_compiled_kernel_is_chosen() {
        let compiled: Vec<Arc<dyn HeldKernel>> = vec![Arc::new(Named("probe")), Arc::new(Named("other"))];
        let pick = |name: Option<&str>| choose(name, &compiled).map(|k| k.backend().0);
        assert_eq!(pick(Some("probe")), Some("probe"));
        assert_eq!(pick(Some(" other ")), Some("other"));
        for none in [None, Some(""), Some("scx"), Some("missing")] {
            assert_eq!(pick(none), None, "{none:?}");
        }
        assert!(choose(Some("probe"), &[]).is_none(), "a build with no kernels compiled in picks none");
    }

    /// The count of unported steps is the thread's own.
    #[test]
    fn unported_counts_are_per_thread() {
        unported("here");
        let there = std::thread::spawn(unported_counts).join().unwrap();
        assert!(there.is_empty(), "{there:?}");
        assert!(unported_counts().iter().any(|(k, n)| k == "here" && *n >= 1));
    }
}
