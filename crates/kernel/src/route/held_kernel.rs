//! The kernel that makes bodies ([`HeldKernel`]): scx ([`crate::scx::ScxKernel`]) unless the
//! composition root registers another ([`register`]) or a thread runs under one ([`with`]). Its
//! bodies are held in its own form ([`solidcraft_kernel_api::HeldBody`]). There is no fallback:
//! an operation the kernel does not take, or fails at, is the step's error, counted per thread
//! ([`not_made_counts`]).

use std::cell::RefCell;
use std::sync::{Arc, OnceLock, PoisonError, RwLock};

use solidcraft_kernel_api::{BackendError, HeldKernel};

static REGISTERED: RwLock<Option<Arc<dyn HeldKernel>>> = RwLock::new(None);

/// The kernels the program may be switched to while it runs ([`offer`], [`switch`]).
static OFFERED: RwLock<Vec<Arc<dyn HeldKernel>>> = RwLock::new(Vec::new());

/// The kernel registered before the first [`switch`] ([`switch_to_start`]): `None` before any
/// switch, `Some(None)` when scx ran everything.
static START: RwLock<Option<Option<Arc<dyn HeldKernel>>>> = RwLock::new(None);

/// The kernel a design opened by the program is to run on alone ([`set_for_designs`]).
static DESIGNS: RwLock<Option<Arc<dyn HeldKernel>>> = RwLock::new(None);

thread_local! {
    static SCOPED: RefCell<Option<Arc<dyn HeldKernel>>> = const { RefCell::new(None) };
    static WORK: RefCell<Option<WorkKernel>> = const { RefCell::new(None) };
    static SCOPED_DESIGNS: RefCell<Option<WorkKernel>> = const { RefCell::new(None) };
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

/// Whether `name` is one the router handles itself ([`BUILT_IN`]): a kernel registered from
/// outside the tree may not take it.
pub fn reserved(name: &str) -> bool {
    BUILT_IN.contains(&name.trim())
}

/// The kernels the program may be switched to while it runs (Preferences' Kernel), scx not among
/// them: the composition root's [`install`] offers every kernel the binary has.
pub fn offer(kernels: Vec<Arc<dyn HeldKernel>>) {
    *OFFERED.write().unwrap_or_else(PoisonError::into_inner) = kernels;
}

/// The names of the kernels the program may be switched to ([`offer`]), scx not among them: none
/// in the builds we ship.
pub fn offered() -> Vec<&'static str> {
    OFFERED.read().unwrap_or_else(PoisonError::into_inner).iter().map(|k| k.backend().0).collect()
}

/// Switches the program to the offered kernel `name`: every operation from now on is asked of it
/// ([`register`]). `None`, an empty name or scx's switches back to scx. The bodies already made
/// stay whose they are: a design is built again to move to the new kernel. An error names a
/// kernel the program was not offered, and changes nothing.
///
/// # Errors
/// `name` is no kernel the program was offered.
pub fn switch(name: Option<&str>) -> Result<(), String> {
    {
        let mut start = START.write().unwrap_or_else(PoisonError::into_inner);
        if start.is_none() {
            *start = Some(REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone());
        }
    }
    let Some(name) = name.map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n)) else {
        *REGISTERED.write().unwrap_or_else(PoisonError::into_inner) = None;
        return Ok(());
    };
    let kernel = OFFERED.read().unwrap_or_else(PoisonError::into_inner).iter().find(|k| k.backend().0 == name).cloned();
    match kernel {
        Some(kernel) => {
            register(kernel);
            Ok(())
        }
        None => Err(format!("no kernel {name} to switch to (this program has {:?} besides scx)", offered())),
    }
}

/// Switches the program back to the kernel it started with (the composition root's [`install`]
/// or [`register`]), as it was before the first [`switch`]. `false`, changing nothing, when no
/// switch was made or the program runs it already; `true` when it switched, and a design is built
/// again to move back.
pub fn switch_to_start() -> bool {
    let Some(start) = START.read().unwrap_or_else(PoisonError::into_inner).clone() else { return false };
    let name = |k: &Option<Arc<dyn HeldKernel>>| k.as_ref().map(|k| k.backend().0);
    let mut registered = REGISTERED.write().unwrap_or_else(PoisonError::into_inner);
    if name(&registered) == name(&start) {
        return false;
    }
    *registered = start;
    true
}

/// The kernel the program asks for every operation, by name, when one is registered: `None` while
/// scx runs them ([`switch`], [`install`]).
pub fn first() -> Option<String> {
    REGISTERED.read().unwrap_or_else(PoisonError::into_inner).as_ref().map(|k| k.backend().0.to_owned())
}

/// The kernel besides the built-in one that this thread's work runs on ([`WorkKernel::run`]), else
/// the one the program asks ([`switch`], [`install`]), whatever a thread set with [`with`]: what a
/// report and a saved design record. `None` where the built-in kernel makes the bodies.
pub(crate) fn registered() -> Option<Arc<dyn HeldKernel>> {
    let kernel = match work() {
        Some(work) => Some(work.0),
        None => REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone(),
    };
    kernel.filter(|k| !BUILT_IN.contains(&k.backend().0))
}

/// What a kernel did with an operation asked of it, as the op sink hears it ([`OpEvent`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// It made the result.
    Made,
    /// It does not take the operation (or these operands): the step's error.
    Declined,
    /// It failed or panicked: the step's error.
    Failed,
}

/// One operation the router asked of a kernel other than scx and what came of it, as the op sink
/// receives it ([`set_op_sink`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpEvent<'a> {
    /// The feature being built on this thread when it was asked ([`feature_scope`]), if any. It is
    /// the user's own name for the feature: a sink that reports anything off the machine leaves it
    /// out.
    pub feature: Option<&'a str>,
    /// The operation, as the router names it (`fillet`, `boolean`).
    pub op: &'a str,
    /// The kernel asked, by name.
    pub kernel: &'a str,
    /// What it did ([`Outcome`]).
    pub outcome: Outcome,
    /// When it did not make it, the router's words for why. `None` when it made it.
    pub reason: Option<&'a str>,
}

/// Where each operation asked of a kernel other than scx is reported ([`set_op_sink`]).
pub type OpSink = Box<dyn Fn(&OpEvent<'_>) + Send + Sync>;

static OP_SINK: OnceLock<OpSink> = OnceLock::new();

thread_local! {
    static FEATURE: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// Reports every operation asked of a kernel other than scx to `sink` from now on, with the
/// feature it was asked for. Set once per program: a second sink is refused.
///
/// # Errors
/// A sink was set already.
pub fn set_op_sink(sink: OpSink) -> Result<(), String> {
    OP_SINK.set(sink).map_err(|_| "an operation sink is set already".to_owned())
}

/// The feature named `name` is being built on this thread until the returned guard drops: the
/// operations asked meanwhile are reported with it ([`OpEvent::feature`]). Nothing is kept when no
/// op sink is set ([`set_op_sink`]).
pub fn feature_scope(name: &str) -> FeatureScope {
    if OP_SINK.get().is_none() {
        return FeatureScope(None);
    }
    FeatureScope(Some(FEATURE.with(|f| f.borrow_mut().replace(name.to_owned()))))
}

/// The feature reported before a [`feature_scope`], back when the scope ends, even when the
/// feature's build panics.
#[must_use = "the feature is reported only while the scope lives"]
pub struct FeatureScope(Option<Option<String>>);

impl Drop for FeatureScope {
    fn drop(&mut self) {
        if let Some(before) = self.0.take() {
            FEATURE.with(|f| *f.borrow_mut() = before);
        }
    }
}

/// Tells the op sink, if one is set, what `kernel` did with `op`; scx's own work is not reported.
fn report(op: &str, kernel: &dyn HeldKernel, outcome: Outcome, reason: Option<&str>) {
    let name = kernel.backend().0;
    if BUILT_IN.contains(&name) {
        return;
    }
    if let Some(sink) = OP_SINK.get() {
        let feature = FEATURE.with(|f| f.borrow().clone());
        sink(&OpEvent { feature: feature.as_deref(), op, kernel: name, outcome, reason });
    }
}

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
    // Every kernel this binary has may be switched to while it runs (Preferences' Kernel).
    offer(compiled.clone());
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

/// The one kernel a piece of work runs on ([`WorkKernel::run`]), whatever kernel the program runs
/// on: scx, or one the program has. Two designs open side by side can each run on their own. What
/// is asked of that kernel, it makes or refuses: no other answers in its place.
#[derive(Clone, Debug)]
pub struct WorkKernel(Arc<dyn HeldKernel>);

// A design holds one, and work on a design is caught when it panics. A kernel is asked by many
// threads at once and the router catches a panic in each ask, so what a panic leaves of one is what
// the next ask finds with or without a design.
impl std::panic::UnwindSafe for WorkKernel {}
impl std::panic::RefUnwindSafe for WorkKernel {}

impl WorkKernel {
    /// scx, the built-in kernel.
    #[must_use]
    pub fn scx() -> WorkKernel {
        WorkKernel(Arc::new(crate::scx::ScxKernel))
    }

    /// `kernel` alone.
    #[must_use]
    pub fn only(kernel: Arc<dyn HeldKernel>) -> WorkKernel {
        WorkKernel(kernel)
    }

    /// The kernel called `name`: scx, or one this program offers ([`offer`]).
    ///
    /// # Errors
    /// The program has no kernel of that name.
    pub fn named(name: &str) -> Result<WorkKernel, String> {
        let name = name.trim();
        if name == crate::scx::NAME {
            return Ok(WorkKernel::scx());
        }
        let kernel = OFFERED.read().unwrap_or_else(PoisonError::into_inner).iter().find(|k| k.backend().0 == name).cloned();
        kernel.map(WorkKernel::only).ok_or_else(|| format!("no kernel {name} (this program has {:?} besides scx)", offered()))
    }

    /// The kernel's name.
    #[must_use]
    pub fn name(&self) -> &'static str {
        self.0.backend().0
    }

    /// The version the kernel gives; `None` for one that gives none.
    #[must_use]
    pub fn version(&self) -> Option<String> {
        self.0.version()
    }

    /// `f` run on this kernel, on this thread and on the threads started for it with [`carrying`]. A
    /// kernel the caller set on the thread ([`with`]) does not reach into it. The thread's earlier
    /// choice comes back after, even when `f` panics.
    pub fn run<R>(&self, f: impl FnOnce() -> R) -> R {
        ThreadKernels { work: Some(self.clone()), scoped: None }.within(f)
    }
}

/// Which kernel one thread asks: what [`WorkKernel::run`] and [`with`] set on it.
#[derive(Clone, Debug, Default)]
pub(crate) struct ThreadKernels {
    work: Option<WorkKernel>,
    scoped: Option<Arc<dyn HeldKernel>>,
}

impl ThreadKernels {
    /// This thread's.
    pub(crate) fn here() -> ThreadKernels {
        ThreadKernels { work: work(), scoped: SCOPED.with(|s| s.borrow().clone()) }
    }

    /// Makes these this thread's own, and gives those it had.
    fn set(self) -> ThreadKernels {
        ThreadKernels { work: WORK.with(|w| w.replace(self.work)), scoped: SCOPED.with(|s| s.replace(self.scoped)) }
    }

    /// `f` run with these as this thread's kernels. The thread's own come back after, even when `f`
    /// panics.
    pub(crate) fn within<R>(self, f: impl FnOnce() -> R) -> R {
        struct Restore(ThreadKernels);
        impl Drop for Restore {
            fn drop(&mut self) {
                let _ = std::mem::take(&mut self.0).set();
            }
        }
        let _restore = Restore(self.set());
        f()
    }
}

/// The kernel this thread's work runs on ([`WorkKernel::run`]); `None` where the program's does.
#[must_use]
pub fn work() -> Option<WorkKernel> {
    WORK.with(|w| w.borrow().clone())
}

/// The one kernel this thread's operations are held to: its work's ([`WorkKernel::run`]). `None` on
/// the program's kernel, and where a caller named a kernel ([`with`]).
#[must_use]
pub fn held_to() -> Option<WorkKernel> {
    if SCOPED.with(|s| s.borrow().is_some()) {
        return None;
    }
    work()
}

/// `f` run on the program's own kernel, also inside work that runs on one of its own
/// ([`WorkKernel::run`]).
pub fn on_the_programs<R>(f: impl FnOnce() -> R) -> R {
    ThreadKernels { work: None, ..ThreadKernels::here() }.within(f)
}

/// `f` to be run on another thread, on the kernel this one asks now. What is noted there stays on
/// that thread: a caller that wants it takes it with [`noting`] and gives it back with [`noted`].
pub fn carrying<R>(f: impl FnOnce() -> R) -> impl FnOnce() -> R {
    let kernels = ThreadKernels::here();
    move || kernels.within(f)
}

/// Sets the kernel a design runs on, alone ([`WorkKernel::run`]), when it opens and can be built on
/// it whole ([`for_designs`]). No build we ship does: every design runs on the program's kernel.
pub fn set_for_designs(kernel: Option<Arc<dyn HeldKernel>>) {
    *DESIGNS.write().unwrap_or_else(PoisonError::into_inner) = kernel;
}

/// The kernel a design is to run on alone: the one [`with_for_designs`] set on this thread, else the
/// program's ([`set_for_designs`]). `None` where designs run on the program's kernel.
#[must_use]
pub fn for_designs() -> Option<WorkKernel> {
    if let Some(scoped) = SCOPED_DESIGNS.with(|d| d.borrow().clone()) {
        return Some(scoped);
    }
    DESIGNS.read().unwrap_or_else(PoisonError::into_inner).clone().map(WorkKernel::only)
}

/// `f` run with designs opened on this thread to run on `kernel`, whatever the program's: for a test.
/// The thread's earlier choice comes back after, even when `f` panics.
pub fn with_for_designs<R>(kernel: Arc<dyn HeldKernel>, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<WorkKernel>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let before = self.0.take();
            SCOPED_DESIGNS.with(|d| *d.borrow_mut() = before);
        }
    }
    let _restore = Restore(SCOPED_DESIGNS.with(|d| d.borrow_mut().replace(WorkKernel::only(kernel))));
    f()
}

/// The kernel of this thread's work as a cache kept on disk names it: `route:*=other`, with ` alone`
/// where the work runs on that kernel and no other ([`WorkKernel::run`]). `None` on scx, whichever
/// of the two it is.
#[must_use]
pub fn route_for_a_cache() -> Option<String> {
    let work = work();
    let name = work.as_ref().map(|w| w.name().to_owned()).or_else(first)?;
    (!BUILT_IN.contains(&name.as_str())).then(|| format!("route:*={name}{}", if work.is_some() { " alone" } else { "" }))
}

/// Refuses operation `what` on bodies of two kernels in work that runs on one ([`WorkKernel::run`]),
/// for a question whose answer decides what a feature makes.
///
/// # Errors
/// A body of `bodies` is another kernel's than the work's.
pub fn one_kernel(bodies: &[&crate::Body], what: &str) -> crate::Result<()> {
    let Some(work) = held_to() else { return Ok(()) };
    let holder = |b: &crate::Body| b.held_body().map_or(crate::scx::NAME, |h| h.backend().0);
    // Bodies all scx's, as the ones kept in an older design, are asked as they are: scx answers for them.
    if bodies.iter().all(|b| holder(b) == crate::scx::NAME) {
        return Ok(());
    }
    match bodies.iter().map(|b| holder(b)).find(|h| *h != work.name()) {
        None => Ok(()),
        Some(other) => Err(crate::KernelError::Refused(format!("{what}: the kernel {} does not hold this body (it is {other}'s)", work.name()))),
    }
}

/// What the operations of a piece of work noted ([`noting`]), to be given back ([`noted`]) or let go.
#[derive(Clone, Debug, Default)]
#[must_use = "notes let go are not said; give them back with `noted`"]
pub struct Notes(crate::validation::Queues);

impl Notes {
    /// Whether nothing was noted.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// `f` run, with what the operations in it noted on this thread: the notices, the typed notes, the
/// warnings' places and the checks' warnings. What was noted before stays noted, and nothing of `f`'s
/// is noted until the caller gives it back ([`noted`]): a trial that is thrown away leaves no note.
pub fn noting<R>(f: impl FnOnce() -> R) -> (R, Notes) {
    let (made, notes) = crate::validation::set_aside(f);
    (made, Notes(notes))
}

/// Gives `notes` to the work under way on this thread, as said there. The same words are said once.
pub fn noted(notes: Notes) {
    notes.0.give_back();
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

/// The kernel on this thread: the one [`with`] set, else its work's ([`WorkKernel::run`]), else the
/// registered one, else scx.
fn active() -> Arc<dyn HeldKernel> {
    SCOPED
        .with(|s| s.borrow().clone())
        .or_else(|| work().map(|w| w.0))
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
/// ([`not_made_counts`]).
pub(crate) fn run_with<T>(
    kernel: &dyn HeldKernel,
    what: &str,
    ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>,
) -> Option<crate::Result<T>> {
    match crate::guard(what, || ask(kernel).transpose().map_err(crate::KernelError::from)) {
        Ok(made) => {
            let outcome = if made.is_some() { Outcome::Made } else { Outcome::Declined };
            report(what, kernel, outcome, made.is_none().then_some("does not take it"));
            made.map(Ok)
        }
        // Stopped by the token over this work (a closed design, a cancelled dialog): the
        // kernel's own stop, not a gap.
        Err(_) if crate::Stop::current().is_some_and(|s| s.is_stopped()) => {
            Some(Err(crate::KernelError::from(BackendError::Cancelled(what.to_owned()))))
        }
        Err(e) => {
            not_made(&format!("{what}: {} failed", kernel.backend()));
            report(what, kernel, Outcome::Failed, Some(&format!("failed ({e})")));
            Some(Err(e))
        }
    }
}

/// The active kernel's answer to `ask`, `what` naming the operation. An operation the kernel
/// does not take, or fails at, is the step's error (a "not supported yet" error for one
/// it does not take), counted ([`not_made_counts`]).
pub(crate) fn run<T>(what: &str, ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>) -> crate::Result<T> {
    let kernel = active();
    run_with(&*kernel, what, ask).unwrap_or_else(|| {
        not_made(&format!("{what}: {} does not take it", kernel.backend()));
        Err(super::not_yet(what))
    })
}

thread_local! {
    /// The steps this thread could not make ([`not_made_counts`]); per thread, so tests running
    /// side by side count only their own.
    static NOT_MADE: RefCell<std::collections::BTreeMap<String, u64>> = const { RefCell::new(std::collections::BTreeMap::new()) };
}

/// Counts one step that failed because the active kernel did not make it ([`not_made_counts`]).
pub(crate) fn not_made(what: &str) {
    NOT_MADE.with(|u| *u.borrow_mut().entry(what.to_owned()).or_insert(0) += 1);
}

/// Every step on this thread that failed because the active kernel did not make it, by kind,
/// with counts.
pub fn not_made_counts() -> Vec<(String, u64)> {
    NOT_MADE.with(|u| u.borrow().iter().map(|(k, &n)| (k.clone(), n)).collect())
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

    /// Work on a kernel of its own asks that one alone, also on the threads started for it, and the
    /// thread's choice comes back after; [`on_the_programs`] steps out of it.
    #[test]
    fn work_runs_on_its_own_kernel_and_gives_the_thread_back() {
        let probe = WorkKernel::only(Arc::new(Named("probe")));
        assert!(held_to().is_none() && route_for_a_cache().is_none());
        probe.run(|| {
            assert_eq!(active_backend().0, "probe");
            assert_eq!(held_to().map(|w| w.name()), Some("probe"));
            assert_eq!(route_for_a_cache().as_deref(), Some("route:*=probe alone"));
            let there = std::thread::spawn(carrying(|| active_backend().0)).join().unwrap();
            assert_eq!(there, "probe");
            assert_eq!(std::thread::spawn(|| active_backend().0).join().unwrap(), crate::scx::NAME);
            on_the_programs(|| assert_eq!(active_backend().0, crate::scx::NAME));
            WorkKernel::scx().run(|| assert!(active_backend().0 == crate::scx::NAME && route_for_a_cache().is_none()));
            with(Arc::new(Named("other")), || assert!(active_backend().0 == "other" && held_to().is_none()));
            assert_eq!(active_backend().0, "probe");
        });
        assert!(work().is_none() && active_backend().0 == crate::scx::NAME);
        assert_eq!(WorkKernel::named("scx").map(|w| w.name()), Ok("scx"));
        assert!(WorkKernel::named("missing").is_err());
    }

    /// A trial that is thrown away leaves no note, one that is kept leaves each of its notes once,
    /// and what was noted before stays.
    #[test]
    fn a_trials_notes_go_with_it() {
        use crate::validation::{notice, take_feature_notices};
        let _ = take_feature_notices();
        notice("before".into());
        let ((), lost) = noting(|| notice("lost".into()));
        assert!(!lost.is_empty());
        drop(lost);
        let ((), kept) = noting(|| notice("kept".into()));
        noted(kept.clone());
        noted(kept);
        assert_eq!(take_feature_notices(), ["before", "kept"]);
    }

    /// What the operations note reaches the work that asked for it, whichever kernel the work under it ran
    /// on, and an inner gathering keeps its own.
    // Test change: what another thread notes stays there ([`carrying`]), where main gives it to the caller.
    #[test]
    fn notes_reach_the_work_that_asked_for_them() {
        use crate::validation::{notice, take_feature_notices};
        let _ = take_feature_notices();
        let said = |notes: Notes| {
            noted(notes);
            take_feature_notices()
        };
        let (inner, all) = noting(|| {
            notice("a".into());
            WorkKernel::only(Arc::new(Named("probe"))).run(|| notice("b".into()));
            std::thread::spawn(carrying(|| notice("c".into()))).join().unwrap();
            noting(|| notice("d".into())).1
        });
        assert_eq!(said(inner), ["d"]);
        assert_eq!(said(all), ["a", "b"]);
        assert!(noting(|| ()).1.is_empty());
    }

    /// What a caller set on the thread ([`with`]) does not reach into work on one kernel, and is back
    /// after it, also where the work panics (main's `work_on_one_kernel_leaves_out_what_its_caller_set`
    /// and `work_runs_on_its_own_kernel_whatever_the_programs_route`, without a route and its fallback).
    #[test]
    fn work_on_one_kernel_leaves_out_what_its_caller_set() {
        let probe = WorkKernel::only(Arc::new(Named("probe")));
        with(Arc::new(Named("alt")), || {
            probe.run(|| {
                assert_eq!(active_backend().0, "probe");
                WorkKernel::scx().run(|| assert_eq!(active_backend().0, crate::scx::NAME));
                assert_eq!(active_backend().0, "probe", "the outer work's kernel is back");
            });
            let failed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| probe.run(|| panic!("the work failed"))));
            assert!(failed.is_err());
            assert_eq!(active_backend().0, "alt");
        });
        assert_eq!(active_backend().0, crate::scx::NAME);
    }

    /// A kernel's failure comes back as it gave it, kind and words, so "too large" still names the size
    /// that fits. One that was cancelled is a stop, also where it fails in other words after the work
    /// was stopped. (Main's two tests of solidcore's stand-in: no other kernel does the work here.)
    #[test]
    fn a_kernel_fails_in_its_own_words_and_a_cancelled_one_is_a_stop() {
        use crate::KernelError;
        let gives = |error: BackendError| run_with(&Named("fails"), "sphere", |_| Some(Err::<(), _>(error))).expect("it takes it").unwrap_err();
        let too_large = BackendError::TooLarge { why: "the round leaves the face".into(), largest: Some(2.5) };
        for error in [too_large, BackendError::Invalid("an open profile".into()), BackendError::Failed("no section".into())] {
            assert_eq!(gives(error.clone()), KernelError::from(error), "the kernel's own error");
        }
        let cancelled = gives(BackendError::Cancelled("sphere".into()));
        assert!(matches!(cancelled, KernelError::Stopped(_)), "{cancelled:?}");
        let stop = crate::Stop::new();
        stop.stop();
        let stopped = stop.within(|| gives(BackendError::Failed("no section".into())));
        assert!(matches!(stopped, KernelError::Stopped(_)), "{stopped:?}");
    }

    /// The kernel a test names for designs stands on its own thread alone, and goes when its work ends.
    #[test]
    fn designs_have_a_kernel_of_their_own_once_one_is_named() {
        let name = || for_designs().map(|k| k.name());
        assert_eq!(name(), None);
        with_for_designs(Arc::new(Named("mine")), || {
            assert_eq!(name(), Some("mine"));
            assert_eq!(std::thread::spawn(|| for_designs().map(|k| k.name())).join().unwrap(), None);
            with_for_designs(Arc::new(Named("inner")), || assert_eq!(name(), Some("inner")));
            assert_eq!((name(), active_backend().0), (Some("mine"), crate::scx::NAME), "the program's kernel is as it was");
        });
        assert_eq!(name(), None);
    }

    /// Everything a thread was told of kernels goes with work handed to another thread, which has
    /// its own back after.
    #[test]
    fn another_thread_takes_over_the_callers_kernels() {
        let (own, scoped) = WorkKernel::only(Arc::new(Named("probe")))
            .run(|| (carrying(|| active_backend().0), with(Arc::new(Named("inner")), || carrying(|| (active_backend().0, held_to().is_none())))));
        std::thread::spawn(move || {
            assert_eq!(own(), "probe");
            assert_eq!(scoped(), ("inner", true));
            assert!(work().is_none() && active_backend().0 == crate::scx::NAME);
        })
        .join()
        .unwrap();
    }

    /// Two pieces of work at once, each held to a kernel of its own, on threads of their own: every body is
    /// made by the kernel of its work, and outside both the program's kernel makes it.
    // Test change: main's second kernel is solidcore; here it is scx, which makes the balls of every work, so
    // that the probe has none to refuse.
    #[test]
    fn two_pieces_of_work_run_side_by_side_each_on_its_own_kernel() {
        use solidcraft_kernel_probe::{NAME, ProbeKernel};
        use solidcraft_values::Vec3;
        let sizes: Vec<f64> = (1..=24).map(f64::from).collect();
        let boxes = || -> Vec<crate::Body> {
            let one = |s: &f64| {
                std::thread::sleep(std::time::Duration::from_millis(1));
                crate::box_solid(Vec3::ZERO, Vec3::new(*s, 2.0, 3.0)).unwrap()
            };
            let mut made = vec![one(&1.0)];
            made.extend(crate::map_on_threads(&sizes, 4, one).into_iter().map(Option::unwrap));
            made
        };
        let holders = |made: &[crate::Body]| made.iter().map(|b| b.held_body().map(|h| h.backend().0)).collect::<Vec<_>>();
        std::thread::scope(|threads| {
            threads.spawn(|| {
                WorkKernel::only(Arc::new(ProbeKernel)).run(|| {
                    assert_eq!(holders(&boxes()), vec![Some(NAME); 25]);
                });
            });
            threads.spawn(|| {
                WorkKernel::scx().run(|| {
                    assert_eq!(holders(&boxes()), vec![Some(crate::scx::NAME); 25]);
                });
            });
        });
        let outside = crate::box_solid(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)).unwrap();
        assert_eq!(holders(&[outside]), [Some(active_backend().0)], "outside both, the program's kernel");
    }

    /// In work that runs on one kernel a report names that kernel, with its version, and so does the
    /// route a design built there records; the program's kernel is back after. (Main's test of the
    /// same name, its solidcore being scx here.)
    #[test]
    fn a_report_names_the_kernel_of_the_work() {
        use crate::{kernel_route, route_spelling};
        use solidcraft_kernel_probe::{NAME, ProbeKernel};
        let only = |name: &str| std::collections::BTreeMap::from([("*".to_owned(), name.to_owned())]);
        let (route, spelling) = WorkKernel::only(Arc::new(ProbeKernel)).run(|| (kernel_route(), route_spelling()));
        assert_eq!(route.route, format!("all {NAME}"));
        assert_eq!(route.versions.keys().collect::<Vec<_>>(), [NAME]);
        assert_eq!(route.versions.get(NAME), ProbeKernel.version().as_ref());
        assert_eq!(spelling, only(NAME));
        let unversioned = WorkKernel::only(Arc::new(Named("alt"))).run(kernel_route);
        assert_eq!(unversioned.line(), "Kernel: all alt (alt unknown)");
        if crate::active_backend() == crate::scx::NAME {
            for route in [WorkKernel::scx().run(kernel_route), kernel_route()] {
                assert_eq!(route.line(), format!("Kernel: all scx (scx {})", env!("CARGO_PKG_VERSION")));
            }
            // A design saves this text and the model cache's key holds it: another one builds every design anew.
            for spelling in [route_spelling(), WorkKernel::scx().run(route_spelling)] {
                assert_eq!(serde_json::to_string(&spelling).unwrap(), r#"{"*":"scx"}"#);
            }
            assert_eq!(WorkKernel::scx().run(route_for_a_cache), None);
        }
    }

    /// The count of steps not made is the thread's own.
    #[test]
    fn not_made_counts_are_per_thread() {
        not_made("here");
        let there = std::thread::spawn(not_made_counts).join().unwrap();
        assert!(there.is_empty(), "{there:?}");
        assert!(not_made_counts().iter().any(|(k, n)| k == "here" && *n >= 1));
    }
}
