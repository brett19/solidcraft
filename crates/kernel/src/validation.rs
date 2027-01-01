//! How often the kernel's full check runs while a model is evaluated. An evaluation leaves the
//! checks of the sweeps, booleans and blends a feature runs to one check of each body the feature
//! keeps ([`Validation::EachFeature`], the default), can check every step's result as it is made
//! ([`Validation::EachStep`]), or skips them ([`Validation::Off`]). The check is the kernel's that
//! holds the body ([`solidcraft_kernel_api::HeldBody::check`]; scx's `scx_check::check`).
//!
//! The evaluation installs its mode around a feature with [`validating`], as [`crate::watch`]
//! installs a watch: the operations a feature runs are reached through hundreds of public kernel
//! functions, and the mode is the evaluation's, not each operation's. Outside [`validating`]
//! (the kernel called directly, a preview, a test) a step does not check its result: the check is
//! a test of the bodies an evaluation keeps, not part of each operation. A caller that wants every
//! step checked asks for it with `validating(Validation::EachStep, ..)`, and [`check_kept`] and
//! [`failing_check`] check a body on request. The worker threads the kernel starts for a step run
//! under the same mode ([`crate::par`]).

use std::cell::RefCell;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use serde::{Deserialize, Serialize};

use crate::body::Body;
use crate::scx::bends::InputCorners;
use crate::{KernelError, Result};

/// When the kernel's full check of a result runs during a model evaluation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Validation {
    /// After every sweep, boolean and blend: a step whose result fails the check fails the
    /// feature there (how every evaluation checked before the mode existed).
    EachStep,
    /// Once per feature: the steps inside a feature are not checked, and each body the feature
    /// makes or changes is checked before it is kept, so a feature that makes a body the check
    /// refuses still fails, with the check's reason.
    #[default]
    EachFeature,
    /// Never (experimental): a body the check would refuse is kept.
    Off,
}

impl Validation {
    pub const ALL: [Validation; 3] = [Validation::EachStep, Validation::EachFeature, Validation::Off];

    /// The mode's name: `each_step`, `each_feature` or `off` (as it is saved and sent).
    pub fn id(self) -> &'static str {
        match self {
            Validation::EachStep => "each_step",
            Validation::EachFeature => "each_feature",
            Validation::Off => "off",
        }
    }

    /// The mode named `id` ([`Validation::id`]), `None` for anything else.
    pub fn parse(id: &str) -> Option<Validation> {
        Validation::ALL.into_iter().find(|v| v.id() == id)
    }
}

/// One feature's work under a mode, shared with the worker threads it starts.
#[derive(Debug)]
pub(crate) struct Scope {
    mode: Validation,
    /// A step's check was left for the end of the feature ([`Validation::EachFeature`]).
    deferred: AtomicBool,
    /// Under [`Validation::Off`]: each step's check is left as [`Validation::EachFeature`] leaves
    /// it, unchecked ([`validating_recorded`]).
    record: bool,
    /// Under a recording [`Validation::Off`]: the work is not the one [`Validation::EachFeature`]
    /// would have done ([`not_recordable`]).
    diverged: AtomicBool,
}

/// What work under a recording [`Validation::Off`] left ([`validating_recorded`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Recorded {
    /// A step left its check to the end of the feature: under [`Validation::EachFeature`] the
    /// bodies the feature keeps are checked ([`check_kept`]).
    pub deferred: bool,
    /// The work is not what [`Validation::EachFeature`] would have done: the caller said so
    /// ([`not_recordable`]). Its bodies are not [`Validation::EachFeature`]'s, checked or not.
    pub diverged: bool,
}

thread_local! {
    static CURRENT: RefCell<Option<Arc<Scope>>> = const { RefCell::new(None) };
}

/// Run `f` with `mode` deciding which checks the kernel work it does on this thread runs. Also
/// gives whether a step's check was left for later under [`Validation::EachFeature`]: the
/// caller then checks the bodies it keeps ([`check_kept`]).
pub fn validating<R>(mode: Validation, f: impl FnOnce() -> R) -> (R, bool) {
    let (r, recorded) = validating_recorded(mode, false, f);
    (r, recorded.deferred)
}

/// [`validating`], and with `record` under [`Validation::Off`], each step leaves its check as
/// under [`Validation::EachFeature`], unchecked: the bodies kept can be checked later
/// ([`check_kept`], [`detach_kept`]) with the verdict [`Validation::EachFeature`] gives, when
/// [`Recorded::diverged`] is not set. A live preview builds so, and OK takes its build and only
/// checks it. Outside [`Validation::Off`], `record` changes nothing. (The check here is of the
/// whole body a feature keeps, so a recorded build's bodies are checked exactly as
/// [`Validation::EachFeature`] checks its own.)
pub fn validating_recorded<R>(mode: Validation, record: bool, f: impl FnOnce() -> R) -> (R, Recorded) {
    let record = record && mode == Validation::Off;
    let scope = Arc::new(Scope { mode, deferred: AtomicBool::new(false), record, diverged: AtomicBool::new(false) });
    let r = within(Some(scope.clone()), f);
    (r, Recorded { deferred: scope.deferred.load(Ordering::Relaxed), diverged: scope.diverged.load(Ordering::Relaxed) })
}

/// The work under way does what [`Validation::EachFeature`] does otherwise: under a recording
/// [`Validation::Off`] ([`validating_recorded`]) its result is no longer
/// [`Validation::EachFeature`]'s ([`Recorded::diverged`]). For the caller's own decisions by the
/// mode (a refusal searched further, a check it makes itself only under one mode).
pub fn not_recordable() {
    CURRENT.with(|c| {
        if let Some(s) = c.borrow().as_deref().filter(|s| s.record) {
            s.diverged.store(true, Ordering::Relaxed);
        }
    });
}

/// Whether [`check_kept`] of `body` would still judge it as the step that made it left it. The
/// check here is always of the whole body, which no earlier check takes, so it always would.
pub fn kept_check_intact(_body: &Body) -> bool {
    true
}

/// The scope this thread's work runs in, to hand to the worker threads it starts.
pub(crate) fn current() -> Option<Arc<Scope>> {
    CURRENT.with(|c| c.borrow().clone())
}

/// The mode this thread's work is checked under, `None` outside [`validating`].
pub(crate) fn current_mode() -> Option<Validation> {
    CURRENT.with(|c| c.borrow().as_deref().map(|s| s.mode))
}

/// Run `f` in `scope` (one [`current`] gave on another thread), restoring this thread's own
/// afterwards, also when `f` panics.
pub(crate) fn within<R>(scope: Option<Arc<Scope>>, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Option<Arc<Scope>>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            if let Some(previous) = self.0.take() {
                CURRENT.with(|c| *c.borrow_mut() = previous);
            }
        }
    }
    let previous = CURRENT.with(|c| c.replace(scope));
    let _restore = Restore(Some(previous));
    f()
}

/// What a step does with the check of its result ([`step`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Step {
    /// Check it now (under [`Validation::EachStep`]).
    Check,
    /// Leave it to the end of the feature (under [`Validation::EachFeature`]): the feature checks
    /// the bodies it keeps ([`check_kept`]).
    Defer,
    /// Don't check it (outside [`validating`], and under [`Validation::Off`]).
    Skip,
}

/// What the step about to check its result does. [`Step::Defer`] also tells the feature a check
/// was left for its end.
pub(crate) fn step() -> Step {
    CURRENT.with(|c| match c.borrow().as_deref() {
        Some(Scope { mode: Validation::EachStep, .. }) => Step::Check,
        Some(s @ Scope { mode: Validation::EachFeature, .. }) => {
            s.deferred.store(true, Ordering::Relaxed);
            Step::Defer
        }
        // A recording `Off` leaves the check as `EachFeature` does, and runs none.
        Some(s @ Scope { mode: Validation::Off, record: true, .. }) => {
            s.deferred.store(true, Ordering::Relaxed);
            Step::Skip
        }
        None | Some(Scope { mode: Validation::Off, .. }) => Step::Skip,
    })
}

/// What step `what` made, checked now when the evaluation checks each step ([`Step::Check`]):
/// the step's error with the check's reason unless it passes. Under [`Validation::EachFeature`]
/// the check is left to the end of the feature ([`check_kept`]), which [`step`] tells it. A mesh
/// body has nothing to check.
pub(crate) fn check_step(what: &str, made: Body) -> Result<Body> {
    if step() != Step::Check || made.is_mesh() {
        return Ok(made);
    }
    verdict(what, held_check(&made))?;
    Ok(made)
}

thread_local! {
    /// Whether this thread's checks run scx's full scope ([`with_full_check`]).
    static FULL_CHECK: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `f` with this thread's checks at scx's full scope, `Scope::Full`, which also asks whether
/// any two faces cross. Outside it a check is the per-feature one, `Scope::Feature`: every test
/// of the full scope but the face pairs (the owner's ruling of 2026-12-09). The full check runs
/// at save, at STEP export and in the kernel rig.
pub fn with_full_check<T>(f: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            FULL_CHECK.with(|c| c.set(self.0));
        }
    }
    let _restore = Restore(FULL_CHECK.with(|c| c.replace(true)));
    f()
}

/// Whether this thread's checks run at the full scope ([`with_full_check`]).
pub(crate) fn full_check() -> bool {
    FULL_CHECK.with(std::cell::Cell::get)
}

/// The full check of `body` ([`with_full_check`]): its findings, one per `Kind: detail` line,
/// or `None` when it passes or there is nothing to check (a mesh body). Save and STEP export
/// warn with this and carry on; they never refuse.
pub fn full_check_findings(body: &Body) -> Result<Option<String>> {
    if body.is_mesh() {
        return Ok(None);
    }
    with_full_check(|| {
        Ok(match held_check(body)? {
            Verdict::Valid | Verdict::Undecided => None,
            Verdict::Refused(detail, _) => Some(detail),
        })
    })
}

/// What the kernel's full check says of a body ([`full_check_report`]), each kind of answer on
/// its own: a question the check could not decide is no finding, and no pass either.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct FullCheckReport {
    /// What the check found wrong, one `Kind: detail` each, as [`full_check_findings`] gives them.
    pub findings: Vec<String>,
    /// What the check could not decide, one `Kind: detail` each. A check that ran out of work is
    /// one of these, and answered nothing else.
    pub undecided: Vec<String>,
    /// The vertices where the body is not manifold, one `Kind: detail` each. They fail no body.
    pub not_manifold: Vec<String>,
    /// The proofs the body still owes, each once, by scx's name for it (as
    /// [`crate::Body::sampled_not_proved`] names them): taken as recorded, not proved. A body made
    /// with Certify Geometry off may owe some and be right.
    pub not_proved: Vec<String>,
}

impl FullCheckReport {
    /// Whether the check proved the body: nothing found, undecided or owed. A vertex that is not
    /// manifold is passed.
    #[must_use]
    pub fn proves(&self) -> bool {
        self.findings.is_empty() && self.undecided.is_empty() && self.not_proved.is_empty()
    }
}

/// The full check of `body` at this thread's rigor, told apart as [`FullCheckReport`] does. A mesh
/// body has nothing to check: an empty report.
///
/// # Errors
///
/// The check was cancelled, or failed in the kernel.
pub fn full_check_report(body: &Body) -> Result<FullCheckReport> {
    if body.is_mesh() {
        return Ok(FullCheckReport::default());
    }
    let held = body.scx_held()?;
    crate::guard("body check", || crate::scx::queries::full_check_report(held).map_err(KernelError::from))
}

/// Outcome of the kernel's check of a body, as [`held_check`] reads it.
enum Verdict {
    /// The check accepted the body.
    Valid,
    /// Nothing found wrong, but the check couldn't decide everything it asked (decision 311).
    Undecided,
    /// The check refused the body: each finding, one per `Kind: detail` line, and where the
    /// first is, where the check names it (decision 86).
    Refused(String, Option<Box<crate::failure::location::Site>>),
}

/// The check of `body` by the kernel that holds it ([`solidcraft_kernel_api::HeldBody::check`]),
/// at the rigor the work runs at. A check that passes with a warning is kept for
/// [`take_check_warnings`]. A mesh body, or a kernel that gives no check, is valid. A check that
/// cannot run is the error why.
fn held_check(body: &Body) -> Result<Verdict> {
    held_check_since(body, None)
}

/// [`held_check`] of `body`, the result of a feature that started from `base`: where scx holds
/// both, its check of the edit (`scx_check::check_edit`), which asks the edge gaps only of the
/// edges the feature changed and every other question of the per-feature check as before; else,
/// and with no `base`, [`held_check`]'s.
fn held_check_since(body: &Body, base: Option<&Body>) -> Result<Verdict> {
    let Some(held) = body.held_body() else { return Ok(Verdict::Valid) };
    let rigor = crate::rigor::rigor();
    fn scx_of(h: &dyn solidcraft_kernel_api::HeldBody) -> Option<&crate::scx::ScxBody> {
        h.as_any().downcast_ref::<crate::scx::ScxBody>()
    }
    let edit = base.and_then(Body::held_body).and_then(scx_of).zip(scx_of(held));
    // The check, with where its first failing finding is where scx holds the body (decision 86).
    let given = match (edit, scx_of(held)) {
        (Some((before, after)), _) => crate::guard("body check", || crate::scx::check_edit(after, before).map(Some).map_err(KernelError::from))?,
        (None, Some(b)) => crate::guard("body check", || crate::scx::queries::check_located(b, None, rigor).transpose().map_err(KernelError::from))?,
        (None, None) => crate::guard("body check", || held.check(None, rigor).transpose().map_err(KernelError::from))?.map(|v| (v, None)),
    };
    Ok(given.map_or(Verdict::Valid, |(validity, site)| read(body, validity, site)))
}

/// The verdict on `body` a kernel's check gives, a warning it passes with kept for
/// [`take_check_warnings`].
fn read(body: &Body, validity: solidcraft_kernel_api::Validity, site: Option<crate::failure::location::Site>) -> Verdict {
    match validity {
        solidcraft_kernel_api::Validity::Valid => Verdict::Valid,
        solidcraft_kernel_api::Validity::Invalid(why) => {
            Verdict::Refused(why, site.map(|site| Box::new(crate::failure::location::Site { body: Some(body.clone()), ..site })))
        }
        solidcraft_kernel_api::Validity::Warned(why) => {
            let undecided = why.contains(UNDECIDED);
            warn(why);
            if undecided { Verdict::Undecided } else { Verdict::Valid }
        }
    }
}

/// The word a kernel's check warns with when it couldn't decide a question, which no other warning
/// of it has (a vertex that is not manifold alone: decision 12).
pub(crate) const UNDECIDED: &str = "undecided";

thread_local! {
    /// The warnings of the checks that passed with one on this thread ([`take_check_warnings`]).
    static WARNINGS: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// A check passed with a warning (what it could not decide, a finding that fails no body).
fn warn(why: String) {
    log::warn!("check passes with a warning: {why}");
    WARNINGS.with(|w| w.borrow_mut().push(why));
}

/// The warnings of the checks on this thread that passed with one since the last call, taken:
/// for the feature that ran them to show.
pub fn take_check_warnings() -> Vec<String> {
    WARNINGS.with(|w| std::mem::take(&mut *w.borrow_mut()))
}

thread_local! {
    /// What the operations on this thread built differently from what was asked, to say on the
    /// feature ([`take_feature_notices`]).
    static NOTICES: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
    /// Where the feature's warnings on this thread are, in the order said ([`warning_at`]).
    static WARNING_PLACES: RefCell<Vec<crate::failure::location::FailureLocation>> = const { RefCell::new(Vec::new()) };
}

/// Something an operation built differently from what was asked, as data for the feature to
/// show (behaviour decision 95): the display says it in the user's language from its locale
/// key and arguments ([`FeatureNote::key`], [`FeatureNote::args`]); [`FeatureNote::words`] is
/// the plain English a command or the CLI gives. The kernel stays locale-free.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FeatureNote {
    /// What the kernel's check found wrong with a body the feature made or changed, where none of
    /// its steps asks for the check ([`fault_found`], behaviour decision 311): the body is kept.
    CheckFound {
        /// The body's name in the model.
        body: String,
        /// The one thing found is a face that runs through itself.
        folds: bool,
        /// What was found, in words; no "; " in them, which parts a feature's warnings.
        found: String,
    },
    /// The kernel's check found nothing wrong with these bodies of the feature, but couldn't decide
    /// everything it asked of them (behaviour decision 311): one note for the feature.
    CheckUndecided {
        /// The bodies' names in the model.
        bodies: Vec<String>,
    },
    /// Edges or corners of these bodies are held more widely than the check allows a result of the
    /// kernel's own, as an imported part the feature took has such edges (behaviour decision 321).
    EdgesWide {
        /// The bodies' names in the model.
        bodies: Vec<String>,
        /// The widest (mm): how far the edges may lie off their faces.
        gap: f64,
    },
    /// A face a draft of 0° stood upright (scx PF5888).
    DraftStraightened {
        /// The face, by its index (from 0; the words count from 1, decision 98) in the drafted
        /// body's face order (`None` where it is not
        /// known).
        face: Option<usize>,
        /// The draft it had, radians, signed: positive where its outward normal leaned toward
        /// the pull.
        tilt: f64,
        /// Several faces were picked: the words name this one.
        named: bool,
    },
    /// A shell whose walls just meet, its cavity flat, a set of no volume (behaviour decision
    /// 32, scx PF6010: `ShellWallsMeet` on each face asked open, `CavityGone` on the solid region
    /// of a closed shell): the cavity is gone and the body stays solid.
    ShellWallsMeet {
        /// The wall asked, millimetres.
        wall: f64,
        /// The faces asked open that stay closed, by index (from 0; the words count from 1,
        /// decision 98) in the shelled body's face order,
        /// ascending: none for a closed shell.
        openings: Vec<usize>,
        /// A face asked open that stays closed has no index in the shelled body (scx named a
        /// face the body does not hold): the words then name no face, saying every face asked
        /// open stays closed, which the body returned as it was makes true.
        unnumbered: bool,
    },
    /// A shell whose whole cavity is thinner than the resolution at every point (behaviour
    /// decision 32, scx PF3289: `ShellCavityGone` on each face asked open, `CavityGone` on the
    /// deciding wall of a closed shell): the cavity is gone and the body stays solid.
    ShellCavityGone {
        /// The wall asked, millimetres.
        wall: f64,
        /// The faces asked open that stay closed, by index (from 0; the words count from 1,
        /// decision 98) in the shelled body's face order,
        /// ascending: none for a closed shell.
        openings: Vec<usize>,
        /// A face asked open that stays closed has no index in the shelled body (scx named a
        /// face the body does not hold): the words then name no face, saying every face asked
        /// open stays closed, which the body returned as it was makes true.
        unnumbered: bool,
    },
    /// The wall behind a face asked open that a shell left closed may be thinner than asked
    /// (behaviour decision 149, scx PF11994 `ThinBehindPick`).
    ShellWallThin {
        /// The face, by its index (from 0; the words count from 1) in the shelled body's face
        /// order. `None`: it has no number there.
        face: Option<usize>,
        /// How thick the wall is at least, millimetres (`None`: not known).
        at_least: Option<f64>,
        /// The wall asked for, millimetres.
        wall: f64,
    },
    /// What a mutual trim kept of a surface hangs on the side a piece leaves a cut on, which was
    /// read at places along the cut and not proved (behaviour decision 110).
    TrimSideUnproved {
        /// The surface's name in the model.
        body: String,
        /// The middle of each stretch of a cut it is not proved along.
        near: Vec<solidcraft_values::Vec3>,
        /// Where the cut went through a neck of the surface, and what lies past it on the same side
        /// was not kept.
        necks: Vec<solidcraft_values::Vec3>,
    },
    /// Walls that lean together meet before the end asked for, so the extrusion, or a piece of it,
    /// ends there (behaviour decision 152, scx PF7500 `EndedShort`).
    EndedShort {
        /// Where the walls meet: the point, or the middle of the ridge.
        at: solidcraft_values::Vec3,
        /// How far along they meet, millimetres from where the extrusion starts (`None`: not known).
        reached: Option<f64>,
        /// How far it was asked to go, millimetres.
        asked: f64,
        /// What of it ends there.
        what: EndedWhat,
    },
    /// Drafted walls meet before they reach a face the body had at their end: the face is gone and
    /// the body ends lower (behaviour decision 152, scx PF7500 `EndedShort` with a lost face).
    DraftEndedShort {
        /// Where the walls meet: the point, or the middle of the ridge.
        at: solidcraft_values::Vec3,
        /// How far from the neutral plane they meet, millimetres (`None`: not known).
        reached: Option<f64>,
        /// How far from it the face lay, millimetres.
        asked: f64,
        /// The face, by its index (from 0; the words count from 1) in the drafted body's face order.
        face: usize,
    },
    /// A draft moved the faces beside a face until they meet over it: the face is gone and the body
    /// ends where it did (behaviour decision 152, scx PF7500 `FaceUsedUp`).
    FaceUsedUp {
        /// Where the body closes over the face.
        at: solidcraft_values::Vec3,
        /// The face, by its index (from 0; the words count from 1) in the drafted body's face order.
        face: usize,
        /// How many more faces went with it.
        others: usize,
    },
    /// Offset Face left nothing of a face, such as a round whose wall was moved away: the body
    /// closes without it (behaviour decision 172, scx PF7500 `FaceUsedUp`, Brett's D163).
    OffsetUsedUp {
        /// Where the body closes over the face.
        at: solidcraft_values::Vec3,
        /// The face, by its index (from 0; the words count from 1) in the face order of the body
        /// the feature took. `None`: it has no number there.
        face: Option<usize>,
        /// How many more faces went with it.
        others: usize,
    },
    /// A loft's end asks an angle that its walls are held to at some places only, because its
    /// section has a curve that is neither a line nor a circular arc, or the walls would need too
    /// high a degree (behaviour decision 159, scx PF8131 `LeaveAngleOff`).
    LoftAngleOff {
        /// Whether it is the last section, not the first.
        last: bool,
        /// The largest angle the walls were seen off the one asked for, radians.
        by: f64,
        /// Where that was, on the section.
        at: solidcraft_values::Vec3,
    },
    /// A loft that could not be built as near its guide rails as asked for, and was built farther
    /// from them (behaviour decision 296).
    LoftOffRails {
        /// How far from its rails it was proved to stay within, millimetres.
        by: f64,
    },
}

/// What ends where the walls meet ([`FeatureNote::EndedShort`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndedWhat {
    /// All of the extrusion.
    Part,
    /// A piece of it, while the rest goes on.
    Arm,
    /// An opening in it, which closes there.
    Opening,
    /// An extrusion asked to run through everything, inside a body.
    Through,
}

impl FeatureNote {
    /// The faces the note names, by their indices in the face order of the body the operation
    /// took: the face a draft stood upright, the faces asked open a shell left closed.
    #[must_use]
    pub fn faces(&self) -> Vec<usize> {
        match self {
            Self::DraftStraightened { face, .. } | Self::OffsetUsedUp { face, .. } | Self::ShellWallThin { face, .. } => {
                face.iter().copied().collect()
            }
            Self::ShellWallsMeet { openings, .. } | Self::ShellCavityGone { openings, .. } => openings.clone(),
            Self::DraftEndedShort { face, .. } | Self::FaceUsedUp { face, .. } => vec![*face],
            Self::CheckFound { .. }
            | Self::CheckUndecided { .. }
            | Self::EdgesWide { .. }
            | Self::TrimSideUnproved { .. }
            | Self::EndedShort { .. }
            | Self::LoftAngleOff { .. }
            | Self::LoftOffRails { .. } => Vec::new(),
        }
    }

    /// The locale key the display says it with.
    #[must_use]
    pub fn key(&self) -> &'static str {
        match self {
            Self::CheckFound { folds: true, .. } => "diagnostic.check_found_fold",
            Self::CheckFound { .. } => "diagnostic.check_found",
            Self::CheckUndecided { .. } => "diagnostic.check_undecided",
            Self::EdgesWide { .. } => "diagnostic.edges_wide",
            Self::DraftStraightened { named: true, face: Some(_), .. } => "diagnostic.draft_straightened_face",
            Self::DraftStraightened { .. } => "diagnostic.draft_straightened",
            Self::ShellWallsMeet { unnumbered: true, .. } => "diagnostic.shell_walls_meet_open_unnumbered",
            Self::ShellCavityGone { unnumbered: true, .. } => "diagnostic.shell_cavity_gone_open_unnumbered",
            Self::ShellWallsMeet { openings, .. } => match openings.len() {
                0 => "diagnostic.shell_walls_meet",
                1 => "diagnostic.shell_walls_meet_open",
                _ => "diagnostic.shell_walls_meet_open_many",
            },
            Self::ShellCavityGone { openings, .. } => match openings.len() {
                0 => "diagnostic.shell_cavity_gone",
                1 => "diagnostic.shell_cavity_gone_open",
                _ => "diagnostic.shell_cavity_gone_open_many",
            },
            Self::ShellWallThin { face: Some(_), at_least: Some(_), .. } => "diagnostic.shell_wall_thin",
            Self::ShellWallThin { face: Some(_), .. } => "diagnostic.shell_wall_thin_unread",
            Self::ShellWallThin { at_least: Some(_), .. } => "diagnostic.shell_wall_thin_unnumbered",
            Self::ShellWallThin { .. } => "diagnostic.shell_wall_thin_unnumbered_unread",
            Self::TrimSideUnproved { necks, .. } if !necks.is_empty() => "diagnostic.trim_neck_lost",
            Self::TrimSideUnproved { .. } => "diagnostic.trim_side_unproved",
            Self::EndedShort { what: EndedWhat::Through, .. } => "diagnostic.ended_short_through",
            Self::EndedShort { reached: None, .. } => "diagnostic.ended_short_near",
            Self::EndedShort { what: EndedWhat::Part, .. } => "diagnostic.ended_short_part",
            Self::EndedShort { what: EndedWhat::Arm, .. } => "diagnostic.ended_short_arm",
            Self::EndedShort { what: EndedWhat::Opening, .. } => "diagnostic.ended_short_opening",
            Self::DraftEndedShort { reached: Some(_), .. } => "diagnostic.draft_ended_short",
            Self::DraftEndedShort { .. } | Self::FaceUsedUp { others: 0, .. } => "diagnostic.draft_face_used_up",
            Self::FaceUsedUp { .. } => "diagnostic.draft_faces_used_up",
            Self::OffsetUsedUp { face: None, .. } => "diagnostic.offset_used_up_unnumbered",
            Self::OffsetUsedUp { others: 0, .. } => "diagnostic.offset_face_used_up",
            Self::OffsetUsedUp { .. } => "diagnostic.offset_faces_used_up",
            Self::LoftAngleOff { last: false, .. } => "diagnostic.loft_angle_off_first",
            Self::LoftAngleOff { last: true, .. } => "diagnostic.loft_angle_off_last",
            Self::LoftOffRails { .. } => "diagnostic.loft_off_rails",
        }
    }

    /// The values of the key's placeholders, by name: numbers written as the English words
    /// write them (a tilt keeps its sign and enough digits, [`signed_degrees`]); a face by its
    /// number counted from 1 (behaviour decision 98), where the note's data keeps its index from 0.
    #[must_use]
    pub fn args(&self) -> Vec<(&'static str, String)> {
        match self {
            Self::CheckFound { body, folds, found } => {
                let mut out = vec![("body", body.clone())];
                if !folds {
                    out.push(("found", found.clone()));
                }
                out
            }
            Self::CheckUndecided { bodies } => vec![("bodies", bodies.join(", "))],
            Self::EdgesWide { bodies, gap } => vec![("bodies", bodies.join(", ")), ("gap", format!("{gap:.3}"))],
            &Self::DraftStraightened { face, tilt, named } => {
                let mut out = vec![("tilt", signed_degrees(tilt * (180.0 / std::f64::consts::PI)))];
                if let (true, Some(face)) = (named, face) {
                    out.push(("face", solidcraft_values::numbering::shown(face).to_string()));
                }
                out
            }
            Self::ShellWallsMeet { wall, openings, unnumbered } | Self::ShellCavityGone { wall, openings, unnumbered } => {
                let mut out = vec![("wall", crate::blend::trimmed_mm(*wall))];
                if !openings.is_empty() && !unnumbered {
                    let shown = openings.iter().map(|&i| solidcraft_values::numbering::shown(i).to_string());
                    out.push(("faces", shown.collect::<Vec<_>>().join(", ")));
                }
                out
            }
            // Rounded down, as the words say "at least".
            Self::ShellWallThin { face, at_least, wall } => {
                let mut out = vec![("wall", crate::blend::trimmed_mm(*wall))];
                out.extend(face.map(|f| ("face", solidcraft_values::numbering::shown(f).to_string())));
                out.extend(at_least.map(|t| ("least", crate::blend::trimmed_mm((t * 1e6).floor() / 1e6))));
                out
            }
            Self::TrimSideUnproved { body, near, necks } => {
                let list = |at: &[solidcraft_values::Vec3]| at.iter().map(|p| crate::text::point_text(*p)).collect::<Vec<_>>().join(", ");
                let mut out = vec![("body", body.clone()), ("places", list(near))];
                if !necks.is_empty() {
                    out.push(("necks", list(necks)));
                }
                out
            }
            Self::EndedShort { at, reached, asked, .. } => {
                let mut out = vec![("place", crate::text::point_text(*at)), ("asked", crate::blend::trimmed_mm(*asked))];
                out.extend(reached.map(|r| ("reached", crate::blend::trimmed_mm(r))));
                out
            }
            Self::DraftEndedShort { at, reached, asked, face } => {
                let face = solidcraft_values::numbering::shown(*face).to_string();
                let mut out = vec![("place", crate::text::point_text(*at)), ("asked", crate::blend::trimmed_mm(*asked)), ("face", face)];
                out.extend(reached.map(|r| ("reached", crate::blend::trimmed_mm(r))));
                out
            }
            Self::FaceUsedUp { at, face, others } => vec![
                ("place", crate::text::point_text(*at)),
                ("face", solidcraft_values::numbering::shown(*face).to_string()),
                ("others", others.to_string()),
            ],
            Self::OffsetUsedUp { at, face, others } => {
                let mut out = vec![("place", crate::text::point_text(*at))];
                if let Some(face) = face {
                    out.push(("face", solidcraft_values::numbering::shown(*face).to_string()));
                    out.push(("others", others.to_string()));
                }
                out
            }
            // Rounded up, as the words say "up to".
            Self::LoftAngleOff { by, .. } => {
                let tenths = (by * (180.0 / std::f64::consts::PI) * 10.0).ceil().max(1.0);
                vec![("angle", format!("{:.1}", tenths / 10.0))]
            }
            // Rounded up, as the words say "within".
            Self::LoftOffRails { by } => vec![("within", crate::blend::trimmed_mm((by * 1e3).ceil() / 1e3))],
        }
    }

    /// The note in plain English: the key's English text with its arguments.
    #[must_use]
    pub fn words(&self) -> String {
        let args = self.args();
        let arg = |name: &str| args.iter().find(|(n, _)| *n == name).map_or("", |(_, v)| v.as_str()).to_owned();
        match self.key() {
            "diagnostic.check_found_fold" => {
                format!("The kernel's check finds that a face of {} runs through itself, so later features may fail on it", arg("body"))
            }
            "diagnostic.check_found" => {
                format!("The kernel's check finds a fault in {}, so later features may fail on it: {}", arg("body"), arg("found"))
            }
            "diagnostic.check_undecided" => {
                format!("The kernel couldn't check everything on {}, so a fault there may go unnoticed", arg("bodies"))
            }
            "diagnostic.edges_wide" => format!(
                "Edges of {} lie up to {} mm off their faces, as those of the imported part do, so later features may fail there",
                arg("bodies"),
                arg("gap")
            ),
            "diagnostic.draft_straightened_face" => {
                format!("Face {} was drafted to 0°, so it now stands upright (it was {}°)", arg("face"), arg("tilt"))
            }
            "diagnostic.draft_straightened" => format!("The face was drafted to 0°, so it now stands upright (it was {}°)", arg("tilt")),
            "diagnostic.trim_side_unproved" => format!(
                "Which part of {} to keep was decided by checking a few places along the cut, not all of it. Check that the right part was kept near {}",
                arg("body"),
                arg("places")
            ),
            "diagnostic.trim_neck_lost" => format!(
                "Which part of {body} to keep was decided by checking a few places along the cut, not all of it. The cut goes through a neck of {body} near {}, and the part beyond it was not kept. Check that the right part was kept near {}",
                arg("necks"),
                arg("places"),
                body = arg("body"),
            ),
            "diagnostic.ended_short_part" => {
                format!("The walls meet {} mm along, near {}, so it ends there, short of the {} mm asked", arg("reached"), arg("place"), arg("asked"))
            }
            "diagnostic.ended_short_arm" => format!(
                "The walls of one piece meet {} mm along, near {}, so that piece ends there, short of the {} mm asked",
                arg("reached"),
                arg("place"),
                arg("asked")
            ),
            "diagnostic.ended_short_opening" => format!(
                "An opening closes {} mm along, near {}, short of the {} mm asked, so it does not go through",
                arg("reached"),
                arg("place"),
                arg("asked")
            ),
            "diagnostic.ended_short_near" => {
                format!("The walls meet near {}, so it ends there, short of the {} mm asked", arg("place"), arg("asked"))
            }
            "diagnostic.ended_short_through" => {
                format!("The walls meet inside the body, near {}, so it does not go all the way through", arg("place"))
            }
            "diagnostic.draft_ended_short" => format!(
                "The drafted walls meet {} mm from the neutral plane, near {}, before they reach face {}, {} mm from it: that face is gone and the body ends lower",
                arg("reached"),
                arg("place"),
                arg("face"),
                arg("asked")
            ),
            "diagnostic.draft_face_used_up" => {
                format!("The draft used up face {}: the faces beside it meet over it, near {}", arg("face"), arg("place"))
            }
            "diagnostic.draft_faces_used_up" => format!(
                "The draft used up face {} and {} more: the faces beside them meet over them, near {}",
                arg("face"),
                arg("others"),
                arg("place")
            ),
            "diagnostic.offset_face_used_up" => format!("The move used up face {}: nothing of it is left, near {}", arg("face"), arg("place")),
            "diagnostic.offset_faces_used_up" => {
                format!("The move used up face {} and {} more: nothing of them is left, near {}", arg("face"), arg("others"), arg("place"))
            }
            "diagnostic.offset_used_up_unnumbered" => format!("The move used up a face: nothing of it is left, near {}", arg("place")),
            "diagnostic.loft_angle_off_first" => format!("The angle at the first section is approximate: up to {}° off", arg("angle")),
            "diagnostic.loft_angle_off_last" => format!("The angle at the last section is approximate: up to {}° off", arg("angle")),
            "diagnostic.loft_off_rails" => {
                format!("The loft could not follow its guide rails closely everywhere: it stays within {} mm of them", arg("within"))
            }
            "diagnostic.shell_wall_thin" => format!(
                "The wall behind face {}, which stays closed, may be thinner than the {} mm asked: it is at least {} mm",
                arg("face"),
                arg("wall"),
                arg("least")
            ),
            "diagnostic.shell_wall_thin_unread" => format!(
                "The wall behind face {}, which stays closed, may be thinner than the {} mm asked, and how thin could not be told: check it there",
                arg("face"),
                arg("wall")
            ),
            "diagnostic.shell_wall_thin_unnumbered" => format!(
                "The wall behind a face asked open that stays closed may be thinner than the {} mm asked: it is at least {} mm",
                arg("wall"),
                arg("least")
            ),
            "diagnostic.shell_wall_thin_unnumbered_unread" => format!(
                "The wall behind a face asked open that stays closed may be thinner than the {} mm asked, and how thin could not be told: check it",
                arg("wall")
            ),
            "diagnostic.shell_walls_meet" => {
                format!("Walls of {} mm meet: the shell leaves no cavity, so the body stays solid", arg("wall"))
            }
            "diagnostic.shell_walls_meet_open" => format!(
                "Walls of {} mm meet: the shell leaves no cavity, so the body stays solid and face {} stays closed",
                arg("wall"),
                arg("faces")
            ),
            "diagnostic.shell_walls_meet_open_many" => format!(
                "Walls of {} mm meet: the shell leaves no cavity, so the body stays solid and faces {} stay closed",
                arg("wall"),
                arg("faces")
            ),
            "diagnostic.shell_walls_meet_open_unnumbered" => {
                format!("Walls of {} mm meet: the shell leaves no cavity, so the body stays solid and the faces asked open stay closed", arg("wall"))
            }
            "diagnostic.shell_cavity_gone_open_unnumbered" => format!(
                "Inside walls of {} mm the cavity would be thinner than the model's resolution everywhere: the shell leaves no cavity, so the body stays solid and the faces asked open stay closed",
                arg("wall")
            ),
            "diagnostic.shell_cavity_gone" => format!(
                "Inside walls of {} mm the cavity would be thinner than the model's resolution everywhere: the shell leaves no cavity, so the body stays solid",
                arg("wall")
            ),
            "diagnostic.shell_cavity_gone_open" => format!(
                "Inside walls of {} mm the cavity would be thinner than the model's resolution everywhere: the shell leaves no cavity, so the body stays solid and face {} stays closed",
                arg("wall"),
                arg("faces")
            ),
            _ => format!(
                "Inside walls of {} mm the cavity would be thinner than the model's resolution everywhere: the shell leaves no cavity, so the body stays solid and faces {} stay closed",
                arg("wall"),
                arg("faces")
            ),
        }
    }
}

/// `x` with three decimals, or with four significant digits where that takes more (a small
/// value, at most 12 decimals), the sign kept: 5.000, 0.5000, -0.0001000.
#[must_use]
pub fn signed_degrees(x: f64) -> String {
    let (mut zeros, mut s) = (0usize, x.abs());
    while s != 0.0 && s < 0.1 && zeros < 8 {
        s *= 10.0;
        zeros += 1;
    }
    let decimals = if x == 0.0 || x.abs() >= 1.0 { 3 } else { (zeros + 4).max(3) };
    format!("{x:.decimals$}")
}

thread_local! {
    /// The typed notes of the operations on this thread ([`take_feature_notes`]).
    static FEATURE_NOTES: RefCell<Vec<FeatureNote>> = const { RefCell::new(Vec::new()) };
}

/// A typed note for the feature running on this thread: queue it only once the operation's
/// result is made.
pub(crate) fn feature_note(n: FeatureNote) {
    FEATURE_NOTES.with(|v| v.borrow_mut().push(n));
}

/// A note that the check of body `name`, which the feature made itself, couldn't decide everything
/// ([`FeatureNote::CheckUndecided`]).
pub fn note_undecided(name: &str) {
    feature_note(FeatureNote::CheckUndecided { bodies: vec![name.to_owned()] });
}

/// [`feature_note`] of a note on `b`, the body the operation took, with the place of each face
/// it names ([`FeatureNote::faces`]) kept as the warning's place ([`warning_at`]): the face of
/// `b`, by its index and with its outline, so the application shows where the note is without
/// reading its words (decision 86).
pub(crate) fn feature_note_on(b: &crate::Body, n: FeatureNote) {
    for face in n.faces() {
        warning_at(crate::failure::location::Site { face: Some(face), body: Some(b.clone()), ..Default::default() });
    }
    feature_note(n);
}

/// Runs `build`, giving each typed note it queues to `say`, which gives the note the feature shows
/// or none: for a caller that knows what the operation's length was asked for.
pub fn with_feature_notes<T>(build: impl FnOnce() -> T, say: impl FnMut(FeatureNote) -> Option<FeatureNote>) -> T {
    let before = take_feature_notes();
    let built = build();
    let new = take_feature_notes().into_iter().filter_map(say);
    FEATURE_NOTES.with(|v| *v.borrow_mut() = before.into_iter().chain(new).collect());
    built
}

/// A tapered extrusion's `EndedShort` warnings (scx PF7500) as typed notes, heights from its start.
pub(crate) fn ended_short(warnings: &[scx_brep::op::Warning]) {
    use scx_brep::op::{Ended, WarningKind};
    for w in warnings {
        let WarningKind::EndedShort { at: [x, y, z], reached, asked, what, .. } = w.kind else { continue };
        let what = match what {
            Ended::Arm => EndedWhat::Arm,
            Ended::Opening => EndedWhat::Opening,
            _ => EndedWhat::Part,
        };
        let at = solidcraft_values::Vec3::new(x.mm(), y.mm(), z.mm());
        feature_note(FeatureNote::EndedShort { at, reached: reached.map(|r| r.mm()), asked: asked.mm(), what });
    }
}

/// A loft's `LeaveAngleOff` warnings (scx PF8131) as typed notes, each with its place kept as the
/// warning's ([`warning_at`]): call it once the loft is made. scx gives one for every such end; one
/// off by less than its own zero for angles (a straight spline's, say) is not said. A loft that
/// narrows to a point between its sections says so too (scx PF7206), and what else scx warns of a
/// loft is said with it ([`crate::scx::warned`]).
pub(crate) fn loft_warnings(warnings: &[scx_brep::op::Warning]) {
    crate::scx::pinched_notice(warnings, "the loft narrows to a single point");
    for w in warnings {
        let scx_brep::op::WarningKind::LeaveAngleOff { last, by, at: [x, y, z] } = w.kind else { continue };
        if by.rad() <= scx_num::math::EFF_ZERO_RAD {
            continue;
        }
        let at = solidcraft_values::Vec3::new(x.mm(), y.mm(), z.mm());
        warning_at(crate::failure::location::Site::point(at));
        feature_note(FeatureNote::LoftAngleOff { last, by: by.rad(), at });
    }
    crate::scx::warned::say("loft", None, warnings, |k| {
        matches!(k, scx_brep::op::WarningKind::LeaveAngleOff { .. } | scx_brep::op::WarningKind::Pinched { .. })
    });
}

/// The typed notes of the operations on this thread since the last call, taken: the feature that
/// ran them shows them. A feature clears them before it starts.
pub fn take_feature_notes() -> Vec<FeatureNote> {
    FEATURE_NOTES.with(|v| std::mem::take(&mut *v.borrow_mut()))
}

/// An operation built a valid body but not all of its ask: a pick no geometry honours
/// (decision 29, scx PF3114). The feature that ran it shows `why`.
pub(crate) fn notice(why: String) {
    log::info!("feature notice: {why}");
    NOTICES.with(|n| n.borrow_mut().push(why));
}

/// [`notice`] with the places it names ([`warning_at`]), unless this feature said the same words
/// already: a feature of several steps can meet one warning at each.
pub(crate) fn notice_once(why: String, sites: Vec<crate::failure::location::Site>) {
    if NOTICES.with(|n| n.borrow().contains(&why)) {
        return;
    }
    sites.into_iter().for_each(warning_at);
    notice(why);
}

/// The notices of the operations on this thread since the last call, taken: for the feature
/// that ran them to show (decision 29). A feature clears them before it starts.
pub fn take_feature_notices() -> Vec<String> {
    NOTICES.with(|n| std::mem::take(&mut *n.borrow_mut()))
}

/// Where a warning the feature running on this thread says is (decision 86): the place of the
/// words it appends to its warning, said alongside them, as data. The feature takes them with
/// [`take_warning_places`]; nothing is matched by words.
pub fn warning_at(at: impl Into<crate::failure::location::FailureLocation>) {
    let at = at.into();
    if !at.is_empty() {
        WARNING_PLACES.with(|p| p.borrow_mut().push(at));
    }
}

/// `words`, a warning (or part of one) that says a place, with that place kept for the feature
/// running on this thread ([`warning_at`]): what a warning that names a point is made with.
#[must_use]
pub fn warned_at(words: String, at: impl Into<crate::failure::location::FailureLocation>) -> String {
    warning_at(at);
    words
}

/// The places of the warnings said on this thread since the last call ([`warning_at`]), taken:
/// a feature clears them before it starts, and its result takes the first.
pub fn take_warning_places() -> Vec<crate::failure::location::FailureLocation> {
    WARNING_PLACES.with(|p| std::mem::take(&mut *p.borrow_mut()))
}

/// Everything this thread has noted for the feature running on it, in all its queues
/// ([`set_aside`]).
#[derive(Clone, Debug, Default)]
pub(crate) struct Queues {
    plain: FeatureNotes,
    typed: Vec<FeatureNote>,
    checks: Vec<String>,
}

impl Queues {
    /// This thread's, taken.
    fn take() -> Queues {
        Queues {
            plain: FeatureNotes { notices: take_feature_notices(), places: take_warning_places() },
            typed: take_feature_notes(),
            checks: take_check_warnings(),
        }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.plain.notices.is_empty() && self.plain.places.is_empty() && self.typed.is_empty() && self.checks.is_empty()
    }

    /// Made this thread's own, in place of what it has.
    fn put(self) {
        NOTICES.with(|q| *q.borrow_mut() = self.plain.notices);
        WARNING_PLACES.with(|q| *q.borrow_mut() = self.plain.places);
        FEATURE_NOTES.with(|q| *q.borrow_mut() = self.typed);
        WARNINGS.with(|q| *q.borrow_mut() = self.checks);
    }

    /// Noted again on this thread, each but once.
    pub(crate) fn give_back(self) {
        fn add<T: PartialEq>(queue: &RefCell<Vec<T>>, new: Vec<T>) {
            let mut queue = queue.borrow_mut();
            for n in new {
                if !queue.contains(&n) {
                    queue.push(n);
                }
            }
        }
        NOTICES.with(|q| add(q, self.plain.notices));
        WARNING_PLACES.with(|q| q.borrow_mut().extend(self.plain.places));
        FEATURE_NOTES.with(|q| add(q, self.typed));
        WARNINGS.with(|q| add(q, self.checks));
    }
}

/// `f` run with this thread's queues set aside, and what it noted, taken from them. What was noted
/// before is back after, as it was, also when `f` panics.
pub(crate) fn set_aside<R>(f: impl FnOnce() -> R) -> (R, Queues) {
    struct Before(Option<Queues>);
    impl Drop for Before {
        fn drop(&mut self) {
            if let Some(before) = self.0.take() {
                before.put();
            }
        }
    }
    let _before = Before(Some(Queues::take()));
    let made = f();
    (made, Queues::take())
}

/// What `f` notes on this thread ([`notice`], [`warning_at`]), taken from it and returned with
/// its result; what was noted before stays noted. For a feature that runs part of its work on
/// another thread ([`crate::map_on_threads`]): a notice there is noted on that thread, which the
/// feature never reads, so the part returns its notes and the feature notes them again
/// ([`renote`]) on its own.
pub fn noted<R>(f: impl FnOnce() -> R) -> (R, FeatureNotes) {
    let before = FeatureNotes { notices: take_feature_notices(), places: take_warning_places() };
    let r = f();
    let own = FeatureNotes { notices: take_feature_notices(), places: take_warning_places() };
    renote(before);
    (r, own)
}

/// Notices and warning places taken from a run ([`noted`]).
#[derive(Clone, Debug, Default)]
pub struct FeatureNotes {
    /// The notices' words ([`notice`]).
    pub notices: Vec<String>,
    /// The warnings' places ([`warning_at`]).
    pub places: Vec<crate::failure::location::FailureLocation>,
}

/// `notes` noted again on this thread, as said there, but words this thread has already only once
/// ([`notice_once`]): the bodies of one feature, each built on its own thread, can meet one warning.
pub fn renote(notes: FeatureNotes) {
    NOTICES.with(|n| {
        let mut said = n.borrow_mut();
        for why in notes.notices {
            if !said.contains(&why) {
                said.push(why);
            }
        }
    });
    WARNING_PLACES.with(|p| p.borrow_mut().extend(notes.places));
}

thread_local! {
    /// The `not certified` lines of the files the writers on this thread wrote since
    /// [`with_export_provenance`] began; `None` outside one, where nobody asked for them.
    static EXPORT_PROVENANCE: RefCell<Option<Vec<String>>> = const { RefCell::new(None) };
}

/// A writer wrote a file that holds geometry not certified (scx's `Provenance`, its
/// `not certified: ..` lines): told to the export that runs it ([`with_export_provenance`]), each line
/// once. A body written as a step of something else (a weld kept as STEP text) has no such export,
/// and its lines go nowhere: they are not the next file's.
pub fn note_export_provenance(lines: Vec<String>) {
    EXPORT_PROVENANCE.with(|p| {
        if let Some(said) = p.borrow_mut().as_mut() {
            for line in lines {
                if !said.contains(&line) {
                    said.push(line);
                }
            }
        }
    });
}

/// What `write` gives, with the `not certified` lines of the files written in it on this thread:
/// none when every body written was certified.
pub fn with_export_provenance<T>(write: impl FnOnce() -> T) -> (T, Vec<String>) {
    /// Puts back what an export around this one gathered, on a panic too.
    struct Around(Option<Vec<String>>);
    impl Drop for Around {
        fn drop(&mut self) {
            let before = self.0.take();
            EXPORT_PROVENANCE.with(|p| *p.borrow_mut() = before);
        }
    }
    let _around = Around(EXPORT_PROVENANCE.with(|p| p.borrow_mut().replace(Vec::new())));
    let made = write();
    let lines = EXPORT_PROVENANCE.with(|p| p.borrow_mut().take()).unwrap_or_default();
    (made, lines)
}

/// The words a step's refusal has when the check refuses its result.
const REFUSES_RESULT: &str = "the check refuses the result:";

/// Whether `err` is a step refusal caused solely by the check rejecting the result (the
/// operation itself succeeded).
pub fn is_result_only_check_refusal(err: &KernelError) -> bool {
    err.failed_words().is_some_and(|msg| msg.contains(REFUSES_RESULT))
}

/// The kernel's full check of a body a feature keeps, once a step of the feature left its check
/// to the end: an error with the check's reason unless it passes. A mesh body has nothing to
/// check.
pub fn check_kept(body: &Body) -> Result<()> {
    check_kept_since(body, None)
}

/// [`check_kept`] of `body`, which the feature made from `base` (its body of the same name before
/// the feature): the edge gaps are asked only of the edges the feature changed
/// ([`held_check_since`]). With no `base` (a body the feature made new) it is [`check_kept`].
pub fn check_kept_since(body: &Body, base: Option<&Body>) -> Result<()> {
    check_kept_decided(body, base, &[]).map(|_| ())
}

/// [`check_kept_since`], saying whether the check decided everything it asked: `false` where it
/// found nothing wrong but left a question open (behaviour decision 311).
///
/// `inputs` are the bodies the feature took: a corner at which a face of one of them has no normal
/// already refuses nothing, as the feature didn't make it (a split of an oloid's wall). Nor does an
/// edge or corner held too widely where an input brought one at least half as wide, as an imported part
/// whose edges lie off its faces does (#38224).
///
/// # Errors
///
/// As [`check_kept_since`]'s.
pub fn check_kept_decided(body: &Body, base: Option<&Body>, inputs: &[&Body]) -> Result<bool> {
    if body.is_mesh() {
        return Ok(true);
    }
    let base = base.filter(|b| !b.is_mesh());
    let mut checked = held_check_since(body, base);
    if let Ok(Verdict::Refused(detail, _)) = &checked
        && detail.lines().any(|l| ["FlatCorner", "WideEdge", "WideVertex"].iter().any(|kind| l.contains(kind)))
        && !inputs.is_empty()
    {
        let flat = InputCorners { at: Vec::new(), ..InputCorners::of_bodies(inputs.iter().copied()) };
        checked = without(body, base, &flat).map(|left| left.unwrap_or(Verdict::Valid));
    }
    let decided = !matches!(checked, Ok(Verdict::Undecided));
    verdict("check", checked).map(|()| decided)
}

/// The check of `body` again, without what only says what `input` has ([`crate::scx::bends`]); `None`
/// for a body scx doesn't hold.
fn without(body: &Body, base: Option<&Body>, input: &InputCorners) -> Result<Option<Verdict>> {
    fn scx_of(b: &Body) -> Option<&crate::scx::ScxBody> {
        b.held_body()?.as_any().downcast_ref()
    }
    let Some(held) = scx_of(body) else { return Ok(None) };
    let (left, site) =
        crate::guard("body check", || crate::scx::queries::check_without(held, base.and_then(scx_of), input).map_err(KernelError::from))?;
    Ok(Some(read(body, left, site)))
}

/// What [`fault_found`] finds of a body.
#[derive(Debug)]
pub enum KeptFound {
    /// Nothing wrong, or nothing to check.
    Passed,
    /// Nothing wrong, but the check couldn't decide everything.
    Undecided,
    /// A fault, as the feature's note.
    Fault(FeatureNote),
}

/// The check [`fault_found`] runs: [`held_check_since`], and where it finds what the feature's input
/// may have had already, what is left of its findings without that.
fn fault_since(body: &Body, base: Option<&Body>, input: &dyn Fn() -> InputCorners) -> Result<Verdict> {
    let found = held_check_since(body, base)?;
    let Verdict::Refused(detail, _) = &found else { return Ok(found) };
    let drawn = |l: &str| {
        l.starts_with("CurveShape") && (l.contains("Kink") || l.contains("Radius"))
            || l.starts_with("SurfaceFlaw") && (l.contains("Crease") || l.contains("FlatCorner"))
            || l.starts_with("VerticesWithinCoincidence")
            || l.starts_with("WideEdge")
            || l.starts_with("WideVertex")
    };
    if !detail.lines().any(drawn) {
        return Ok(found);
    }
    Ok(without(body, base, &input())?.unwrap_or(found))
}

/// The check [`check_kept_since`] runs, of body `name` of a feature whose steps left it none (most
/// surface steps, a split, an extrusion on its own): what it finds is a note, never a refusal
/// (behaviour decision 311). Where the fault is, is kept as the warning's place
/// ([`warning_at`]). A check that can't run leaves the body undecided. What the feature was built from
/// having too is no fault (`input` gives that; it is asked only where the check finds such a thing).
///
/// # Errors
///
/// The work was stopped.
pub fn fault_found(name: &str, body: &Body, base: Option<&Body>, input: &dyn Fn() -> InputCorners) -> Result<KeptFound> {
    if body.is_mesh() {
        return Ok(KeptFound::Passed);
    }
    match fault_since(body, base.filter(|b| !b.is_mesh()), input) {
        Ok(Verdict::Valid) => Ok(KeptFound::Passed),
        Ok(Verdict::Undecided) => Ok(KeptFound::Undecided),
        Ok(Verdict::Refused(detail, site)) => {
            log::warn!("check of {name}, kept with a warning: {detail}");
            if let Some(site) = site {
                warning_at(*site);
            }
            let folds = detail.lines().all(|l| l.starts_with("FaceFolds"));
            Ok(KeptFound::Fault(FeatureNote::CheckFound { body: name.to_owned(), folds, found: in_words(&detail).replace("; ", ", ") }))
        }
        Err(stopped @ KernelError::Stopped(_)) => Err(stopped),
        Err(why) => {
            log::warn!("the check of {name} could not run: {why}");
            Ok(KeptFound::Undecided)
        }
    }
}

/// How widely (mm) the widest edge or corner of `body` is held, where that is more than the check
/// allows a result of the kernel's own: how far an imported part's edges lie off its faces. `None`
/// within that, and for a mesh body.
#[must_use]
pub fn edges_wide(body: &Body) -> Option<f64> {
    if body.is_mesh() {
        return None;
    }
    let widest = crate::scx::bends::widest(body);
    (widest >= scx_num::consts::MAX_ACCURACY_RATIO * body.tolerance()).then_some(widest)
}

/// The check a feature runs at its end ([`check_kept_since`]), of `made`, which step `what` made from
/// `body`, run now.
pub(crate) fn check_made(what: &str, made: &Body, body: &Body) -> Result<()> {
    verdict(what, held_check_since(made, Some(body)))
}

/// What [`check_kept`] makes of the check of what step `what` made.
fn verdict(what: &str, check: Result<Verdict>) -> Result<()> {
    match check? {
        Verdict::Valid | Verdict::Undecided => Ok(()),
        // Where the check failed the body, as the refusal's place (decision 86).
        Verdict::Refused(detail, site) => {
            log::warn!("{what}: {REFUSES_RESULT} {detail}");
            let said = format!("{what}: {REFUSES_RESULT} {}", in_words(&detail));
            Err(match site {
                Some(site) => match site.point {
                    Some(p) => KernelError::Failed(format!("{said}, the first near {}", crate::text::point_text(p))).at(*site),
                    None => KernelError::Failed(said).at(*site),
                },
                None => KernelError::Failed(said),
            })
        }
    }
}

/// The findings of a check, one `Kind: detail` each a line, in a user's words: each sort of fault once,
/// in the order found. The kernel's own names and numbers go to the log.
fn in_words(findings: &str) -> String {
    let mut said: Vec<&str> = Vec::new();
    for line in findings.lines() {
        let words = match line.split([':', ' ', '{']).next().unwrap_or_default() {
            "FacesCross" => "two faces cross",
            "ShellsTouch" => "two parts of the boundary touch where no edge joins them",
            "LoopsCross" => "the edges round a face cross",
            "EdgesOverlap" | "EdgesWithinCoincidence" | "EdgeAlongChain" => "two edges lie on each other",
            "VerticesWithinCoincidence" => "two corners lie on each other",
            "FaceFolds" => "a face folds over itself",
            "FacePinched" => "a face is pinched to a point",
            "Slit" => "a face is cut open along an edge",
            "SurfaceFlaw" => "a face has a crease, a point or a cusp in it",
            "CurveShape" | "TrimShape" => "an edge has a kink in it",
            "EdgeOffFace" | "PcurveOffEdge" => "an edge doesn't lie on its face",
            "VertexOffEdge" => "an edge doesn't end at its corner",
            "DegenerateEdge" => "an edge is too short",
            "WideVertex" | "WideEdge" | "LooseEdge" | "TubeNotClear" => "an edge or corner doesn't fit closely enough",
            "NotSolid" | "InsideOut" | "ShellMisplaced" | "LoopNotNested" | "OddEuler" | "RadialOrder" => "its faces don't close into a solid",
            _ => "it isn't sound",
        };
        if !said.contains(&words) {
            said.push(words);
        }
    }
    said.join("; ")
}

#[cfg(test)]
mod words_tests {
    use super::in_words;

    /// A check's findings are said once each, without the kernel's names for them.
    #[test]
    fn findings_are_said_in_words_once_each() {
        let found = "SurfaceFlaw: SurfaceFlaw { face: FaceId(0), flaw: Crease { axis: U, knot: 1.0 } }\n\
                     CurveShape: CurveShape { edge: EdgeId(0), test: Kink, at: 1.0 }\n\
                     CurveShape: CurveShape { edge: EdgeId(1), test: Kink, at: 1.0 }";
        assert_eq!(in_words(found), "a face has a crease, a point or a cusp in it; an edge has a kink in it");
        assert_eq!(in_words("SomethingNew: SomethingNew { x: 1 }"), "it isn't sound");
    }
}

/// The sweeps among a feature's tools that fold through themselves at a bend of the path
/// ([`noted_folds`]), kept to say why an operation with them failed (main's #38767).
#[derive(Clone, Debug)]
pub struct NotedFolds {
    /// The first one's words and the place they name ([`crate::folded_sweep_said`]).
    folded: Option<(String, crate::failure::location::Placed)>,
}

impl NotedFolds {
    /// Why an operation with the tools failed, where one of them folds through itself
    /// ([`crate::folded_sweep_words`]); `None` where none does.
    #[must_use]
    pub fn refusal(&self) -> Option<KernelError> {
        self.folded.clone().map(|(why, at)| KernelError::Invalid(why).at(at))
    }
}

/// The sweeps of `bodies` that fold through themselves ([`Body::is_folded_sweep`]).
pub fn noted_folds<'a>(bodies: impl IntoIterator<Item = &'a Body>) -> NotedFolds {
    let words = |b: &Body| crate::folded_sweep_said(b).unwrap_or_else(|| (crate::FOLDED_SWEEP.into(), Default::default()));
    NotedFolds { folded: bodies.into_iter().find(|b| b.is_folded_sweep()).map(words) }
}

/// The largest distance between two points of `body` that should coincide (an edge's end and
/// its vertex, a use's curve and its edge), as the shared check measures it
/// (`scx_check::largest_gap`, from a fixed set of samples: a lower bound on the true largest gap);
/// `None` for a body with no edge.
///
/// # Errors
/// A mesh body, which has no exact edges.
pub fn largest_gap(body: &Body) -> std::result::Result<Option<f64>, String> {
    let brep = body.scx().map_err(|e| e.to_string())?;
    Ok(scx_check::largest_gap(brep).map(|g| g.gap))
}

/// What the kernel's check of a body found ([`failing_check`]): it passed, it failed, or it did
/// not run on the body. A check that did not run did not pass.
#[derive(Clone, Debug, PartialEq)]
pub enum Checked {
    /// The check ran and passed.
    Passed,
    /// The check ran and failed: what it found.
    Failed(CheckFailure),
    /// The check did not run on the body: why.
    NotChecked(NotChecked),
}

/// Why the kernel's check did not run on a body ([`Checked::NotChecked`]).
#[derive(Clone, Debug, PartialEq)]
pub enum NotChecked {
    /// A mesh body: the check is of a B-rep, and does not apply.
    Mesh,
    /// The kernel refuses to check the body outright: why, as it words it.
    Refused(String),
}

impl std::fmt::Display for NotChecked {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            NotChecked::Mesh => write!(f, "not applicable: a mesh body has no B-rep for the kernel's check"),
            NotChecked::Refused(why) => write!(f, "not checked: the kernel refuses the body ({why})"),
        }
    }
}

impl std::fmt::Display for Checked {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Checked::Passed => write!(f, "the kernel's check passes it"),
            Checked::Failed(failure) => write!(f, "the kernel's check fails it: {failure}"),
            Checked::NotChecked(why) => write!(f, "{why}"),
        }
    }
}

impl Checked {
    /// The check's failure, when it ran and failed.
    pub fn failure(&self) -> Option<&CheckFailure> {
        match self {
            Checked::Failed(failure) => Some(failure),
            Checked::Passed | Checked::NotChecked(_) => None,
        }
    }

    /// [`Checked::failure`], taken.
    pub fn into_failure(self) -> Option<CheckFailure> {
        match self {
            Checked::Failed(failure) => Some(failure),
            Checked::Passed | Checked::NotChecked(_) => None,
        }
    }

    /// Whether the check ran and passed. A check that did not run did not pass.
    pub fn passed(&self) -> bool {
        matches!(self, Checked::Passed)
    }

    /// The check as a step that keeps a result only once it passes reads it: `None` when it
    /// passed, the failure when it failed, and the error why when it did not run on a B-rep, so
    /// the step does not take an unchecked result as verified. A mesh body reads `None`: the
    /// check does not apply to it.
    ///
    /// # Errors
    /// [`KernelError::Failed`] when the check did not run on a B-rep.
    pub fn gate(self) -> Result<Option<CheckFailure>> {
        match self {
            Checked::Passed | Checked::NotChecked(NotChecked::Mesh) => Ok(None),
            Checked::Failed(failure) => Ok(Some(failure)),
            Checked::NotChecked(why @ NotChecked::Refused(_)) => Err(KernelError::Failed(format!("the kernel's check did not run: {why}"))),
        }
    }
}

/// The kernel's check of a body: [`Checked::Passed`], [`Checked::Failed`] with what it fails, or
/// [`Checked::NotChecked`] for a mesh body. A check that cannot run is the error why. The token
/// over this thread's work stops it.
pub fn failing_check(body: &Body) -> Result<Checked> {
    if body.is_mesh() {
        return Ok(Checked::NotChecked(NotChecked::Mesh));
    }
    Ok(match held_check(body)? {
        Verdict::Valid | Verdict::Undecided => Checked::Passed,
        Verdict::Refused(detail, _) => CheckFailure::of(&detail).map_or(Checked::Passed, Checked::Failed),
    })
}

/// What the check failed in a body: how many findings, and each kind of finding, with how many
/// times. Shown in a line ([`std::fmt::Display`]): `3 failed tests: FacesCross (×2); OpenEdge`,
/// in the order the check first reported them. Each finding's own values stay in the check's
/// text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CheckFailure {
    /// Findings, as the check counts them.
    pub failures: usize,
    /// The kinds of finding, each once, in the order the check first reported them.
    pub tests: Vec<FailedTest>,
}

/// One kind of finding the check made.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FailedTest {
    /// The finding's kind as the check names it (`FacesCross`).
    pub name: String,
    /// The test's number, when the check gives one (scx's does not).
    pub number: Option<u32>,
    /// The kinds of entity it failed on, when the check names them (scx's does not).
    pub owners: Vec<String>,
    /// How many times it was found.
    pub times: usize,
}

impl CheckFailure {
    /// The failure a check's text reports (`Kind: detail` per line), `None` when it has none.
    pub fn of(detail: &str) -> Option<CheckFailure> {
        let mut tests: Vec<FailedTest> = Vec::new();
        let mut failures = 0;
        for line in detail.lines().map(str::trim).filter(|l| !l.is_empty()) {
            failures += 1;
            let name = line.split_once(':').map_or(line, |(k, _)| k.trim());
            match tests.iter_mut().find(|t| t.name == name) {
                Some(t) => t.times += 1,
                None => tests.push(FailedTest { name: name.to_string(), number: None, owners: Vec::new(), times: 1 }),
            }
        }
        (failures > 0).then_some(CheckFailure { failures, tests })
    }
}

impl std::fmt::Display for CheckFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = if self.failures == 1 { "" } else { "s" };
        write!(f, "{} failed test{s}: ", self.failures)?;
        for (i, t) in self.tests.iter().enumerate() {
            let sep = if i == 0 { "" } else { "; " };
            if t.times > 1 { write!(f, "{sep}{} (×{})", t.name, t.times)? } else { write!(f, "{sep}{}", t.name)? }
        }
        Ok(())
    }
}

/// [`check_kept`] of a body, ready to run on another thread ([`detach_kept`]), under the token
/// of the work that detached it: stopping that work stops the check too.
pub struct KeptCheck(Option<Box<Body>>, Option<Box<Body>>, Option<crate::stop::Stop>);

/// [`check_kept`] of `body`, detached from it: a clone of the body (which shares the kernel's
/// body) is taken now, so the check can run on another thread beside the operations after it
/// ([`KeptCheck::run`]).
pub fn detach_kept(body: &Body) -> KeptCheck {
    detach_kept_since(body, None)
}

/// [`check_kept_since`] of `body` from `base`, detached as [`detach_kept`] detaches it: clones of
/// both (which share their kernel's bodies) are taken now.
pub fn detach_kept_since(body: &Body, base: Option<&Body>) -> KeptCheck {
    let stop = crate::stop::current();
    if body.is_mesh() {
        return KeptCheck(None, None, stop);
    }
    KeptCheck(Some(Box::new(body.clone())), base.map(|b| Box::new(b.clone())), stop)
}

impl KeptCheck {
    /// The check: [`check_kept`]'s result for the body it was detached from.
    pub fn run(self) -> Result<()> {
        self.run_decided(&[]).map(|_| ())
    }

    /// [`KeptCheck::run`], saying whether the check decided everything it asked
    /// ([`check_kept_decided`], which says what `inputs` are).
    ///
    /// # Errors
    ///
    /// As [`KeptCheck::run`]'s.
    pub fn run_decided(self, inputs: &[&Body]) -> Result<bool> {
        let KeptCheck(kept, base, stop) = self;
        crate::stop::scoped(stop, || kept.map_or(Ok(true), |body| check_kept_decided(&body, base.as_deref(), inputs)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_step_is_checked_only_under_each_step() {
        assert_eq!(step(), Step::Skip, "outside an evaluation a step does not check its result");
        assert_eq!(validating(Validation::EachStep, step), (Step::Check, false));
        assert_eq!(validating(Validation::EachFeature, step), (Step::Defer, true));
        assert_eq!(validating(Validation::Off, step), (Step::Skip, false));
        // The thread's own mode comes back, also after a nested scope.
        let ((inner, outer), deferred) = validating(Validation::Off, || (validating(Validation::EachStep, step).0, step()));
        assert!(inner == Step::Check && outer == Step::Skip && !deferred);
        assert_eq!(step(), Step::Skip);
    }

    /// A check detached under a token runs under it on whatever thread runs it (the feature
    /// check beside the evaluation): stopping the work stops the check.
    #[test]
    fn a_detached_check_stops_with_the_work_that_detached_it() {
        let body = crate::cylinder(solidcraft_values::Vec3::new(0.0, 0.0, 0.0), solidcraft_values::Vec3::Z, 3.0, 10.0).unwrap();
        let stop = crate::stop::Stop::new();
        let detached = stop.within(|| detach_kept(&body));
        stop.stop();
        let r = crate::par::kernel_thread("check").spawn(move || detached.run()).unwrap().join().unwrap();
        assert!(r.as_ref().is_err_and(|e| e.to_string().contains("ancel")), "{r:?}");
        let free = crate::stop::Stop::new();
        let detached = free.within(|| detach_kept(&body));
        assert!(detached.run().is_ok(), "a token never stopped changes nothing");
    }

    /// Two bodies of one feature, each built on its own, meet one warning: it is said once, and what
    /// only one of them said stays.
    #[test]
    fn a_warning_two_bodies_of_a_feature_meet_is_said_once() {
        let _ = take_feature_notices();
        let of = |own: &str| noted(|| ["both", own].into_iter().for_each(|why| notice_once(why.to_string(), Vec::new()))).1;
        let (first, second) = (of("first"), of("second"));
        renote(first);
        renote(second);
        assert_eq!(take_feature_notices(), ["both", "first", "second"]);
    }

    #[test]
    fn the_mode_reaches_the_kernels_worker_threads() {
        let items = [0, 1, 2, 3];
        let (on_threads, deferred) = validating(Validation::EachFeature, || crate::par::map_on_threads(&items, 4, |_| step()));
        assert_eq!(on_threads, vec![Some(Step::Defer); 4]);
        assert!(deferred);
    }

    /// Valid cylinders far from the origin and across small, typical and large diameters joined
    /// onto a box pass the check under both `EachStep` and `EachFeature` (inline and detached).
    #[test]
    fn valid_cylinders_pass_the_check() {
        use solidcraft_values::Vec3;
        let far_base = Vec3::new(0.0, -1.0e6, 2.0e5);
        for mode in [Validation::EachStep, Validation::EachFeature] {
            let (cyl, _) = validating(mode, || crate::cylinder(far_base, Vec3::Z, 6.0, 25.0));
            let cyl = cyl.unwrap_or_else(|e| panic!("far cylinder under {mode:?}: {e}"));
            if mode == Validation::EachFeature {
                check_kept(&cyl).unwrap_or_else(|e| panic!("far cylinder check_kept: {e}"));
                detach_kept(&cyl).run().unwrap_or_else(|e| panic!("far cylinder detach_kept: {e}"));
            }
        }
        let plate = crate::box_solid(Vec3::ZERO, Vec3::new(80.0, 50.0, 10.0)).unwrap();
        for diameter in [0.2_f64, 20.0, 5000.0] {
            let radius = diameter / 2.0;
            for mode in [Validation::EachStep, Validation::EachFeature] {
                let (joined, _) = validating(mode, || {
                    let pin = crate::cylinder(Vec3::new(40.0, 25.0, 10.0), Vec3::Z, radius, 20.0)?;
                    crate::boolean(&plate, &pin, crate::BoolOp::Union)
                });
                let joined = joined.unwrap_or_else(|e| panic!("diameter {diameter} under {mode:?}: {e}")).expect("non-empty join");
                if mode == Validation::EachFeature {
                    check_kept(&joined).unwrap_or_else(|e| panic!("diameter {diameter} check_kept: {e}"));
                }
            }
        }
    }

    /// Valid spheres far from the origin across small, typical and large diameters pass the
    /// check under both `EachStep` and `EachFeature` (inline and detached).
    #[test]
    fn valid_spheres_pass_the_check() {
        use solidcraft_values::Vec3;
        let center = Vec3::new(0.0, 0.0, 6000.0);
        for diameter in [0.2_f64, 20.0, 5000.0] {
            let radius = diameter / 2.0;
            for mode in [Validation::EachStep, Validation::EachFeature] {
                let (ball, _) = validating(mode, || crate::sphere(center, radius));
                let ball = ball.unwrap_or_else(|e| panic!("sphere diameter {diameter} under {mode:?}: {e}"));
                if mode == Validation::EachFeature {
                    check_kept(&ball).unwrap_or_else(|e| panic!("sphere diameter {diameter} check_kept: {e}"));
                    detach_kept(&ball).run().unwrap_or_else(|e| panic!("sphere diameter {diameter} detach_kept: {e}"));
                }
            }
        }
    }

    /// A feature's result checked against the body it started from (`scx_check::check_edit`):
    /// a pin joined onto a plate passes, inline and detached; a body checked against itself
    /// (nothing changed) passes; and a detached check from its base still stops with its work.
    #[test]
    fn a_result_checked_against_its_start_passes_and_stops_with_its_work() {
        use solidcraft_values::Vec3;
        let plate = crate::box_solid(Vec3::ZERO, Vec3::new(80.0, 50.0, 10.0)).unwrap();
        let pin = crate::cylinder(Vec3::new(40.0, 25.0, 10.0), Vec3::Z, 6.0, 20.0).unwrap();
        let joined = crate::boolean(&plate, &pin, crate::BoolOp::Union).unwrap().unwrap();
        check_kept_since(&joined, Some(&plate)).unwrap_or_else(|e| panic!("join against its plate: {e}"));
        detach_kept_since(&joined, Some(&plate)).run().unwrap_or_else(|e| panic!("detached: {e}"));
        check_kept_since(&joined, Some(&joined)).unwrap_or_else(|e| panic!("unchanged: {e}"));
        let stop = crate::stop::Stop::new();
        let detached = stop.within(|| detach_kept_since(&joined, Some(&plate)));
        stop.stop();
        let r = detached.run();
        assert!(r.as_ref().is_err_and(|e| e.to_string().contains("ancel")), "{r:?}");
    }

    /// The sheet over a net of two by two points: a flat one with its corner at the first point in the
    /// middle of a straight side, so that it has no normal there, as its input has; and with a second
    /// sheet through its middle. The corner is the input's, so both pass the check of a feature. That
    /// the two cross only the full check sees: it has to say so, corner or no corner.
    #[test]
    fn a_full_check_beside_a_corner_of_the_input_still_finds_a_crossing() {
        let sheet = |points: [[[f64; 3]; 2]; 2]| {
            let net = crate::nets::NetInput { degree: [1, 1], knots: None, points: points.map(Vec::from).into(), weights: None };
            let surface = crate::nets::net_surface(&net).unwrap();
            crate::scx::ScxBody::hold(crate::scx::with_cx(|cx| scx_make::nurbs_sheet(surface, None, cx)).unwrap().body).as_body()
        };
        let input = sheet([[[0.0, 0.0, 0.0], [-10.0, 0.0, 0.0]], [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0]]]);
        let through = sheet([[[0.0, 2.0, -5.0], [0.0, 2.0, 5.0]], [[0.0, 6.0, -5.0], [0.0, 6.0, 5.0]]]);
        let (both, _) = scx_brep::compound(&[input.scx().unwrap(), through.scx().unwrap()], &scx_brep::Document::default()).unwrap();
        let both = crate::scx::ScxBody::hold(both).as_body();
        let alone = check_kept_decided(&input, None, &[]).unwrap_err().to_string();
        assert!(alone.contains("a crease, a point or a cusp"), "the corner is found where no input has it: {alone}");
        for body in [&input, &both] {
            check_kept_decided(body, None, &[&input]).unwrap_or_else(|e| panic!("the corner is the input's: {e}"));
        }
        with_full_check(|| {
            check_kept_decided(&input, None, &[&input]).unwrap_or_else(|e| panic!("nothing else is wrong with the input: {e}"));
            for base in [None, Some(&input)] {
                let said = check_kept_decided(&both, base, &[&input]).unwrap_err().to_string();
                assert!(said.contains("two faces cross") && !said.contains("a cusp"), "{said}");
            }
        });
    }

    /// What a writer says is kept for the export that runs it and for no other: not from before it,
    /// not from an export inside it, and nothing is left after it, or after one that panics.
    #[test]
    fn the_lines_of_a_file_go_to_its_own_export_alone() {
        let line = |n: usize| vec![format!("not certified: unbounded {n}")];
        note_export_provenance(line(1));
        let ((), said) = with_export_provenance(|| {
            note_export_provenance(line(2));
            note_export_provenance(line(2));
            let ((), inner) = with_export_provenance(|| note_export_provenance(line(3)));
            assert_eq!(inner, line(3));
            note_export_provenance(line(4));
        });
        assert_eq!(said, [line(2), line(4)].concat());
        let stopped = std::panic::catch_unwind(|| {
            with_export_provenance(|| {
                note_export_provenance(line(5));
                std::panic::resume_unwind(Box::new("stop"))
            })
        });
        assert!(stopped.is_err());
        note_export_provenance(line(6));
        assert_eq!(with_export_provenance(|| ()).1, Vec::<String>::new());
    }

    #[test]
    fn modes_are_named_as_they_are_saved() {
        for v in Validation::ALL {
            assert_eq!(Validation::parse(v.id()), Some(v));
            assert_eq!(serde_json::to_value(v).ok(), Some(serde_json::json!(v.id())));
        }
        assert_eq!(Validation::parse("each step"), None);
        assert_eq!(Validation::default(), Validation::EachFeature);
    }

    #[test]
    fn a_failure_names_each_kind_once_with_its_count() {
        let f = CheckFailure::of("FacesCross: a\nOpenEdge: b\nFacesCross: c").unwrap();
        assert_eq!(f.failures, 3);
        assert_eq!(f.to_string(), "3 failed tests: FacesCross (×2); OpenEdge");
        assert!(CheckFailure::of("").is_none());
        let refusal = verdict("boolean", Ok(Verdict::Refused("FacesCross: a".into(), None))).unwrap_err();
        assert!(is_result_only_check_refusal(&refusal), "{refusal}");
        assert!(!is_result_only_check_refusal(&KernelError::Failed("boolean: operation failed".into())));
    }

    /// Two flat rectangles 60 mm high share one side when the stitch spans their gap, and two squares
    /// that meet at a corner alone stay two sheets. The feature's check gives the same verdict inline and
    /// detached (#38599), and a detached check heard a stop. (Main also edits solidcore's record and has
    /// it checked; a body of scx's is checked as it was built.)
    ///
    /// Test change: main's kernel joins the two squares into one shell at their corner. scx's ruling: a
    /// stitch joins edges, not lone corners, so there are two shells. The shape is the same: each square
    /// keeps its four edges, all eight open.
    #[test]
    fn a_detached_check_keeps_the_stitchs_verdict_on_a_flat_gap() {
        use crate::surfaces::{patch_region, stitch_at_requested_tolerance};
        use solidcraft_values::{Loop2, Plane, Region2, Vec2};
        let flat = |x0, y0, x1, y1| {
            let outer = Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]);
            patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap()
        };
        let sewn = |a: &Body, b: &Body, tol: f64| {
            let sewn = validating(Validation::EachFeature, || stitch_at_requested_tolerance(&[a, b], tol)).0.unwrap();
            check_kept(&sewn).unwrap();
            detach_kept(&sewn).run().unwrap();
            (sewn.face_count(), sewn.shell_count(), sewn.edge_count(), sewn.open_edge_count().unwrap())
        };
        for (gap, tol, joined) in [(0.02, 0.005, false), (0.0001, 0.0, true), (0.02, 0.05, true), (0.02, 0.1, true), (0.001, 0.0, false)] {
            let counts = sewn(&flat(0.0, 0.0, 100.0, 60.0), &flat(100.0 + gap, 0.0, 200.0, 60.0), tol);
            assert_eq!(counts, if joined { (2, 1, 7, 6) } else { (2, 2, 8, 8) }, "gap {gap}, tolerance {tol}");
        }
        for tol in [0.001, 0.05] {
            assert_eq!(sewn(&flat(0.0, 0.0, 20.0, 20.0), &flat(-20.0, -20.0, -4e-5, 0.0), tol), (2, 2, 8, 8), "corners, tolerance {tol}");
        }
    }
}
