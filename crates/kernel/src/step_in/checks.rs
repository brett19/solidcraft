//! What an import found after its parts were read, and the parts it healed: [`ImportChecks`].
//! scx's STEP import checks and heals each part as it builds it, so an import's checks have
//! ended when it returns; the handle keeps the interface a window waits on, shows the progress
//! of and cancels, for imports kept between runs and for tests.

use std::sync::{
    Arc, Condvar, Mutex, PoisonError,
    atomic::{AtomicU64, Ordering},
};

use super::ImportIssue;
use crate::body::Body;

/// One body of an import replaced by its part healed ([`ImportHeals`]).
#[derive(Clone, Debug)]
pub struct HealedBody {
    /// The body's index in [`super::StepImport::bodies`].
    pub index: usize,
    /// The healed part, placed and dressed as the body was.
    pub body: Body,
    /// The file face of each of its faces.
    pub face_origin: Vec<u64>,
    /// For each of its faces, the face of the body as read it was (the heal only removes
    /// faces): what a reference to a face of the body as read finds in it.
    pub face_source: Vec<usize>,
}

/// The bodies of an import whose parts the checks healed, in the order of the import's bodies
/// ([`ImportChecks::heals`]).
#[derive(Debug)]
pub struct ImportHeals {
    bodies: Vec<HealedBody>,
    digest: u64,
}

impl ImportHeals {
    /// The healed body that replaces the import's body `index`, if its part was healed.
    pub fn body(&self, index: usize) -> Option<&HealedBody> {
        self.bodies.binary_search_by_key(&index, |b| b.index).ok().and_then(|i| self.bodies.get(i))
    }

    /// The healed bodies, by index.
    pub fn bodies(&self) -> &[HealedBody] {
        &self.bodies
    }

    /// A digest of what was healed (which bodies, and their faces' file faces). It does not hash
    /// the healed geometry: the heal of a file is the same every time (deterministic, whatever
    /// the threads), and a heal is only ever compared with heals of the same text, so equal heals
    /// of one file have equal digests.
    pub fn digest(&self) -> u64 {
        self.digest
    }

    fn new(mut bodies: Vec<HealedBody>) -> ImportHeals {
        use std::hash::{Hash, Hasher};
        bodies.sort_by_key(|b| b.index);
        let mut h = std::collections::hash_map::DefaultHasher::new();
        "import heals".hash(&mut h);
        for b in &bodies {
            (b.index, b.body.face_count(), &b.face_origin, &b.face_source).hash(&mut h);
        }
        // Never 0, which says "no heals" to a digest that folds this in.
        ImportHeals { digest: h.finish() | 1, bodies }
    }
}

/// What the checks of an import found, once all have run.
#[derive(Clone, Debug)]
struct Settled {
    /// A `NeedsRepair` issue for each part a check fails or could not run on, in read order.
    issues: Arc<Vec<ImportIssue>>,
    /// A token stopped a check: the list is not complete.
    stopped: bool,
    /// The bodies whose parts were healed (none when stopped).
    heals: Option<Arc<ImportHeals>>,
}

/// Held for writing by a test that keeps the check runs open ([`ImportChecks::hold_open_for_tests`]).
static HOLD_OPEN: std::sync::RwLock<()> = std::sync::RwLock::new(());

/// How a run of the checks ended, for what is kept of its import ([`ImportChecks::after_end`]).
#[derive(Clone, Debug)]
pub(super) enum Ended {
    /// It ran to the end: what it found, and the parts it healed.
    Found { issues: Arc<Vec<ImportIssue>>, heals: Option<Arc<ImportHeals>> },
    /// A token stopped it: what it found is not complete.
    Stopped,
}

impl Ended {
    fn of(settled: &Settled) -> Ended {
        if settled.stopped { Ended::Stopped } else { Ended::Found { issues: settled.issues.clone(), heals: settled.heals.clone() } }
    }
}

/// What runs when the checks end ([`ImportChecks::after_end`]).
pub(super) type AfterEnd = Box<dyn FnOnce(Ended) + Send>;

/// A new run's number, which names its row in the operations panel.
static NEXT_RUN: AtomicU64 = AtomicU64::new(1);

/// Which of an import's two background stages is under way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImportCheckStage {
    /// The check of the parts, one or more at a time.
    Checking,
    /// Healing the parts the checks failed.
    Healing,
}

/// How far an import's background checks are, for a window's operations panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImportCheckProgress {
    /// The stage under way.
    pub stage: ImportCheckStage,
    /// Parts (or, healing, items) finished of `total`.
    pub done: usize,
    pub total: usize,
    /// A token stopped the run: it is finishing, and nothing it finds is kept.
    pub cancelled: bool,
}
struct Shared {
    /// The run's number: names its row in the operations panel while it runs, so a later check
    /// of the same import is not taken for this one.
    serial: u64,
    /// Stops the checks when nobody holds the import any more.
    stop: Arc<std::sync::atomic::AtomicBool>,
    settled: Mutex<Option<Settled>>,
    done: Condvar,
    /// Called once when the run ends ([`Shared::finish`]): a window's request for the frame its
    /// result needs, instead of polling [`ImportChecks::is_running`] while it runs.
    wake: Mutex<Option<Arc<dyn Fn() + Send + Sync>>>,
    /// Run once when the run ends, apart from the window's `wake`, with its [`Ended`] outcome:
    /// keeping the checked import in the import store ([`super::store`]).
    after: Mutex<Vec<AfterEnd>>,
    /// The stage under way and how far it is ([`ImportChecks::progress`]).
    progress: Mutex<Progress>,
}

/// What [`Shared::progress`] reports, kept together so a window never sees a stage's new
/// total beside the last stage's count.
#[derive(Clone, Copy, Debug)]
struct Progress {
    stage: ImportCheckStage,
    done: usize,
    total: usize,
}

impl Shared {
    /// How far the run is, `None` once it ended (its result is [`Shared::settled`]).
    fn progress(&self) -> Option<ImportCheckProgress> {
        if self.settled.lock().unwrap_or_else(PoisonError::into_inner).is_some() {
            return None;
        }
        let progress = *self.progress.lock().unwrap_or_else(PoisonError::into_inner);
        Some(ImportCheckProgress { stage: progress.stage, done: progress.done, total: progress.total, cancelled: self.stop.load(Ordering::Relaxed) })
    }

    fn finish(&self, settled: Settled) {
        let ended = Ended::of(&settled);
        // The lock is released before `wake` is taken: `set_wake` locks them in the other order.
        *self.settled.lock().unwrap_or_else(PoisonError::into_inner) = Some(settled);
        let wake = self.wake.lock().unwrap_or_else(PoisonError::into_inner).take();
        let after = std::mem::take(&mut *self.after.lock().unwrap_or_else(PoisonError::into_inner));
        self.done.notify_all();
        if let Some(wake) = wake {
            wake();
        }
        for f in after {
            f(ended.clone());
        }
    }

    /// Keep `f` for [`Shared::finish`], unless the run ended already: given back then, for the
    /// caller to run.
    fn set_after(&self, f: AfterEnd) -> Option<AfterEnd> {
        let mut after = self.after.lock().unwrap_or_else(PoisonError::into_inner);
        if self.settled.lock().unwrap_or_else(PoisonError::into_inner).is_some() {
            return Some(f);
        }
        after.push(f);
        None
    }

    /// Keep `wake` for [`Shared::finish`], unless the run ended already: `false` then, and the
    /// caller wakes itself.
    fn set_wake(&self, wake: Arc<dyn Fn() + Send + Sync>) -> bool {
        let mut slot = self.wake.lock().unwrap_or_else(PoisonError::into_inner);
        if self.settled.lock().unwrap_or_else(PoisonError::into_inner).is_some() {
            return false;
        }
        if slot.is_none() {
            *slot = Some(wake);
        }
        true
    }

    fn settled(&self) -> Option<Settled> {
        self.settled.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }

    fn wait(&self) -> Settled {
        let mut g = self.settled.lock().unwrap_or_else(PoisonError::into_inner);
        loop {
            if let Some(s) = g.as_ref() {
                return s.clone();
            }
            g = self.done.wait(g).unwrap_or_else(PoisonError::into_inner);
        }
    }
}

/// Held by every copy of the import's report: the checks stop when the last copy goes.
struct Handle(Arc<Shared>);

impl Drop for Handle {
    fn drop(&mut self) {
        self.0.stop.store(true, Ordering::Relaxed);
    }
}

/// The check of an import's parts ([`super::ImportReport::checks`]), running or done. Copies
/// share the one run; the run stops when no copy is left.
#[derive(Clone, Default)]
pub struct ImportChecks(Option<Arc<Handle>>);

impl std::fmt::Debug for ImportChecks {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.issues() {
            None => f.write_str("ImportChecks(running)"),
            Some(issues) => write!(f, "ImportChecks({} issues)", issues.len()),
        }
    }
}

/// Two reports' checks are the same when they are one run (or neither has any).
impl PartialEq for ImportChecks {
    fn eq(&self, other: &Self) -> bool {
        match (&self.0, &other.0) {
            (None, None) => true,
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}

impl ImportChecks {
    fn shared(settled: Option<Settled>) -> (ImportChecks, Arc<Shared>) {
        let shared = Arc::new(Shared {
            serial: NEXT_RUN.fetch_add(1, Ordering::Relaxed),
            stop: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            settled: Mutex::new(settled),
            done: Condvar::new(),
            wake: Mutex::new(None),
            after: Mutex::new(Vec::new()),
            progress: Mutex::new(Progress { stage: ImportCheckStage::Checking, done: 0, total: 0 }),
        });
        (ImportChecks(Some(Arc::new(Handle(shared.clone())))), shared)
    }

    /// Checks that have ended, finding `issues` and healing `bodies`: for callers' tests, which
    /// cannot make a file whose part the check faults.
    #[doc(hidden)]
    pub fn ended_for_tests(issues: Vec<ImportIssue>, bodies: Vec<HealedBody>) -> ImportChecks {
        Self::ended(issues, bodies)
    }

    /// Checks that ended, finding `issues` and healing `bodies`, as a run that ended so does:
    /// an import kept with what its check found ([`super::store`]).
    pub(super) fn ended(issues: Vec<ImportIssue>, bodies: Vec<HealedBody>) -> ImportChecks {
        let heals = (!bodies.is_empty()).then(|| Arc::new(ImportHeals::new(bodies)));
        ImportChecks::shared(Some(Settled { issues: Arc::new(issues), stopped: false, heals })).0
    }

    /// Checks still running until the returned function ends them, finding `issues`: for
    /// callers' tests of what happens while an import's check runs.
    #[doc(hidden)]
    pub fn running_for_tests() -> (ImportChecks, impl FnOnce(Vec<ImportIssue>) + Send) {
        let (checks, shared) = ImportChecks::shared(None);
        (checks, move |issues: Vec<ImportIssue>| {
            // Cancelled is cancelled, as a real run's token leaves it: its findings are not kept.
            let stopped = shared.stop.load(Ordering::Relaxed);
            shared.finish(Settled { issues: Arc::new(issues), stopped, heals: None })
        })
    }

    /// Keep every check run started from now on from ending until the returned guard is
    /// dropped: for callers' tests of what happens while an import's check still runs after the
    /// import has shown (a check of a few boxes otherwise ends at once).
    #[doc(hidden)]
    pub fn hold_open_for_tests() -> impl Drop {
        HOLD_OPEN.write().unwrap_or_else(PoisonError::into_inner)
    }

    /// The checks ended stopped by a token: their list is not complete.
    pub fn stopped(&self) -> bool {
        self.0.as_ref().and_then(|h| h.0.settled()).is_some_and(|s| s.stopped)
    }

    /// No part was checked (none to check, or the report was read from a saved design).
    pub fn is_empty(&self) -> bool {
        self.0.is_none()
    }

    /// The checks are still running.
    pub fn is_running(&self) -> bool {
        self.issues().is_none()
    }

    /// The run's number, for the operations panel's row key; `None` when there is no run.
    pub fn run_id(&self) -> Option<u64> {
        self.0.as_ref().map(|handle| handle.0.serial)
    }

    /// How far the checks are and which stage they are at, for a window's operations panel;
    /// `None` once they have ended (or when there is no run).
    pub fn progress(&self) -> Option<ImportCheckProgress> {
        self.0.as_ref()?.0.progress()
    }

    /// Ask the run to stop at its next check (the operations panel's Cancel): what it has not
    /// checked is left, no part is healed, and nothing it found is kept.
    pub fn cancel(&self) {
        if let Some(handle) = &self.0 {
            handle.0.stop.store(true, Ordering::Relaxed);
        }
    }

    /// The run was asked to stop and is finishing its current step.
    pub fn cancelling(&self) -> bool {
        self.0.as_ref().is_some_and(|handle| handle.0.stop.load(Ordering::Relaxed))
    }

    /// Call `wake` once when the checks end, or at once if they have ended: a window asks for the
    /// one frame the result needs, instead of asking [`Self::is_running`] every frame while they
    /// run. A report with no run (nothing to check, or read from a saved design) wakes nothing.
    pub fn on_end(&self, wake: Arc<dyn Fn() + Send + Sync>) {
        let Some(handle) = &self.0 else { return };
        if !handle.0.set_wake(wake.clone()) {
            wake();
        }
    }

    /// Run `f` once when the checks end, or at once if they have ended or there is no run, with
    /// how they ended. Unlike [`Self::on_end`] it takes no window's place (every `f` given runs),
    /// and `f` holds no copy of the run, so the run still stops when nobody holds the import.
    pub(super) fn after_end(&self, f: AfterEnd) {
        match &self.0 {
            Some(handle) => {
                if let Some(f) = handle.0.set_after(f) {
                    f(handle.0.settled().as_ref().map_or(Ended::Stopped, Ended::of));
                }
            }
            None => f(Ended::Found { issues: Arc::default(), heals: None }),
        }
    }

    /// What the checks found, `None` while they run: a `NeedsRepair` issue for each part a check
    /// fails or cannot run on, in the order the parts were read.
    pub fn issues(&self) -> Option<Arc<Vec<ImportIssue>>> {
        match &self.0 {
            None => Some(Arc::default()),
            // A stopped run keeps nothing it found, but it has ended: `Some` with no issues, not
            // `None`, which would still say it is running.
            Some(h) => h.0.settled().map(|s| if s.stopped { Arc::default() } else { s.issues }),
        }
    }

    /// The bodies whose parts the checks healed, once they have ended (`None` while they run,
    /// when a token stopped them, or when no part was healed).
    pub fn heals(&self) -> Option<Arc<ImportHeals>> {
        self.0.as_ref().and_then(|h| h.0.settled()).and_then(|s| s.heals)
    }

    /// [`Self::heals`], waiting for the checks to end.
    pub fn wait_heals(&self) -> Option<Arc<ImportHeals>> {
        self.0.as_ref().and_then(|h| h.0.wait().heals)
    }

    /// [`Self::issues`], waiting for the checks to end; `None` when a token stopped them.
    pub fn wait(&self) -> Option<Arc<Vec<ImportIssue>>> {
        match &self.0 {
            None => Some(Arc::default()),
            Some(h) => {
                let s = h.0.wait();
                (!s.stopped).then_some(s.issues)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The operations panel reads the stage without waiting, and its Cancel stops the run: the
    /// progress stays until the run ends.
    #[test]
    fn progress_names_the_stage_and_cancel_stops_the_run() {
        let (checks, shared) = ImportChecks::shared(None);
        assert_eq!(checks.progress(), Some(ImportCheckProgress { stage: ImportCheckStage::Checking, done: 0, total: 0, cancelled: false }));
        assert!(!checks.cancelling());
        checks.cancel();
        assert!(checks.cancelling());
        assert_eq!(checks.progress().map(|p| p.cancelled), Some(true));
        assert!(checks.is_running(), "the worker finishes its step first");
        shared.finish(Settled { issues: Arc::default(), stopped: true, heals: None });
        assert!(!checks.is_running());
        assert_eq!(checks.progress(), None, "an ended run has no progress");
    }
}
