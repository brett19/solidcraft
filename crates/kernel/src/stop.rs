//! Stopping the kernel calls of work nobody waits for any more: the jobs of a design that closed,
//! a feature whose dialog was cancelled (#10577). Work runs [`Stop::within`] its token; once the
//! token is stopped, each scx call under it stops (its stop flag is set through
//! [`Stop::on_stop`], `crate::scx::call_stop`).
//!
//! Tokens nest: work entered under one token while another is over it runs under a token of its
//! own that stops when either does. A design's job a dialog started stops when the dialog is
//! cancelled and when the design closes.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, Weak};

thread_local! {
    static CURRENT: RefCell<Option<Stop>> = const { RefCell::new(None) };
}

/// Stops the kernel work running under it, on every thread it reached.
#[derive(Clone, Debug, Default)]
pub struct Stop(Arc<Token>);

/// What a token runs when it stops (scx's stop flag, say). Held weakly: a hook its owner dropped
/// goes.
pub type StopHook = Arc<dyn Fn() + Send + Sync>;

#[derive(Default)]
struct Token {
    stopped: AtomicBool,
    /// The work this token allows, in scx's units, when it limits it ([`within_polls`]).
    work: Option<u64>,
    /// Checks made of a token that counts them, and the check from which it is stopped.
    polls: Option<(AtomicU64, u64)>,
    /// The tokens of work entered under this one while another was over it: they stop with it.
    linked: Mutex<Vec<Weak<Token>>>,
    /// Run when the token stops.
    hooks: Mutex<Vec<Weak<dyn Fn() + Send + Sync>>>,
}

impl std::fmt::Debug for Token {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Token").field("stopped", &self.stopped.load(Ordering::SeqCst)).finish_non_exhaustive()
    }
}

impl Token {
    fn stop(&self) {
        if self.stopped.swap(true, Ordering::SeqCst) {
            return;
        }
        let linked = self.linked.lock().map(|l| l.iter().filter_map(Weak::upgrade).collect::<Vec<_>>()).unwrap_or_default();
        for token in linked {
            token.stop();
        }
        let hooks = self.hooks.lock().map(|h| h.iter().filter_map(Weak::upgrade).collect::<Vec<_>>()).unwrap_or_default();
        for hook in hooks {
            hook();
        }
    }

    fn link(&self, token: &Arc<Token>) {
        if let Ok(mut linked) = self.linked.lock() {
            linked.retain(|t| t.strong_count() > 0);
            linked.push(Arc::downgrade(token));
        }
    }

    /// The token's work limit is spent: counted as every check made, and stopped.
    fn spend(&self) {
        if let Some((made, limit)) = &self.polls {
            made.fetch_max(*limit, Ordering::SeqCst);
        }
        self.stop();
    }

    fn is_stopped(&self) -> bool {
        if let Some((made, limit)) = &self.polls {
            let seen = made.fetch_add(1, Ordering::SeqCst).saturating_add(1);
            if seen >= *limit {
                self.stop();
            }
        }
        self.stopped.load(Ordering::SeqCst)
    }
}

impl Stop {
    pub fn new() -> Stop {
        Stop::default()
    }

    /// Stop the work under this token, now and from now on, and the work entered under it
    /// beneath another token.
    pub fn stop(&self) {
        self.0.stop();
    }

    pub fn is_stopped(&self) -> bool {
        self.0.is_stopped()
    }

    /// Run `hook` when this token stops, or now if it has: how scx's stop flag stops with this
    /// work. The token holds `hook` weakly; keep it while the work runs.
    pub fn on_stop(&self, hook: &StopHook) {
        if let Ok(mut hooks) = self.0.hooks.lock() {
            hooks.retain(|h| h.strong_count() > 0);
            hooks.push(Arc::downgrade(hook));
        }
        if self.is_stopped() {
            hook();
        }
    }

    /// The work one scx call under this token may do, when [`within_polls`] limits it.
    pub fn work_limit(&self) -> Option<u64> {
        self.0.work
    }

    /// An scx call under this token ran out of the work it allows ([`Stop::work_limit`]): the
    /// limit is spent, and the token stops as [`within_polls`]'s checks would stop it. A token
    /// with no work limit is left alone.
    pub(crate) fn work_spent(&self) {
        if self.0.work.is_some() {
            self.0.spend();
        }
    }

    /// The token over this thread's work ([`current`]).
    pub fn current() -> Option<Stop> {
        current()
    }

    /// Run `f` with this token over the kernel work it does on this thread. Under another token
    /// already, `f` runs under one that stops when either does.
    pub fn within<R>(&self, f: impl FnOnce() -> R) -> R {
        let over = current().filter(|over| !Arc::ptr_eq(&over.0, &self.0));
        let stop = match over {
            Some(over) => Stop::either(&over, self),
            None => self.clone(),
        };
        scoped(Some(stop), f)
    }

    /// A token that stops when `a` or `b` does: linked first, then checked, so a stop between
    /// the two is not missed. It keeps the tighter work limit of the two.
    fn either(a: &Stop, b: &Stop) -> Stop {
        let work = match (a.0.work, b.0.work) {
            (Some(x), Some(y)) => Some(x.min(y)),
            (x, y) => x.or(y),
        };
        let both = Stop(Arc::new(Token { work, ..Token::default() }));
        a.0.link(&both.0);
        b.0.link(&both.0);
        if a.is_stopped() || b.is_stopped() {
            both.stop();
        }
        both
    }
}

/// Run `f` with a limit on its kernel work: `polls` checks of its stop, and as much work for each
/// scx call under it ([`Stop::work_limit`]), counts of work, not of time, so the limit is the same
/// on every machine. An scx call that runs out of that work spends the limit
/// (`crate::scx::with_cx`, `crate::scx::budget`): the token stops, and the work under it is
/// cancelled as by a stop. Under another token already, that one stops `f` too. Returns `f`'s answer and
/// whether the limit, rather than that token, stopped it.
pub fn within_polls<R>(polls: u64, f: impl FnOnce() -> R) -> (R, bool) {
    let limit = polls.max(1);
    let mine = Stop(Arc::new(Token { work: Some(limit), polls: Some((AtomicU64::new(0), limit)), ..Token::default() }));
    let over = current();
    if let Some(over) = &over {
        over.0.link(&mine.0);
        if over.is_stopped() {
            mine.stop();
        }
    }
    let answer = scoped(Some(mine.clone()), f);
    let over_stopped = over.as_ref().is_some_and(Stop::is_stopped);
    let spent = !over_stopped && mine.0.polls.as_ref().is_some_and(|(made, limit)| made.load(Ordering::SeqCst) >= *limit);
    (answer, spent)
}

/// The token over this thread's work, to hand to the worker threads it starts.
pub fn current() -> Option<Stop> {
    CURRENT.with(|c| c.borrow().clone())
}

/// Run `f` under `stop` (`None`: under none), as [`current`] was on the thread that started it.
pub fn scoped<R>(stop: Option<Stop>, f: impl FnOnce() -> R) -> R {
    let previous = CURRENT.with(|c| c.replace(stop));
    struct Restore(Option<Option<Stop>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            if let Some(previous) = self.0.take() {
                CURRENT.with(|c| *c.borrow_mut() = previous);
            }
        }
    }
    let _restore = Restore(Some(previous));
    f()
}

/// Run `f` so that no token stops it: for what fills a cell every later user of a body reads,
/// which must not keep a stopped job's error.
pub fn unstoppable<R>(f: impl FnOnce() -> R) -> R {
    scoped(None, f)
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    /// One unit of work is too little for a boolean: scx runs out of it, which spends the limit,
    /// and the boolean is cancelled as by a stop.
    #[test]
    fn a_boolean_past_its_work_limit_is_cancelled() {
        let v = solidcraft_values::Vec3::new;
        let a = crate::box_solid(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0)).unwrap();
        let b = crate::box_solid(v(5.0, 5.0, 5.0), v(15.0, 15.0, 15.0)).unwrap();
        let (made, spent) = within_polls(1, || crate::boolean(&a, &b, crate::BoolOp::Union));
        assert!(spent, "the limit stopped the boolean");
        let why = made.unwrap_err().to_string();
        assert!(why.contains("cancelled"), "{why}");
    }

    /// A stopped token sets the stop flag of an scx call made under it.
    #[test]
    fn a_stopped_token_stops_scx() {
        let stop = Stop::new();
        stop.within(|| {
            let flag = crate::scx::call_stop();
            assert!(!flag.is_set());
            stop.stop();
            assert!(flag.is_set());
        });
    }
}
