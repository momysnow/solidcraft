//! #4444: the progress of one generation, read live by another thread.
//! A caller that runs a generation on its own thread installs a shared
//! [`Progress`] for that thread with [`Scope::install`]. Each cancel point
//! ([`crate::cancel::check`]) counts one step. A generator that knows how
//! many steps it will take says so with [`expect`], and the reading then
//! has a percentage.
//!
//! Provenance: our own design; shared atomic counters from the standard
//! library, the same per-thread scope as `cancel.rs`. No vendor material
//! consulted.
//!
//! The sink is per thread, so a generator signature does not change and a
//! thread with no scope (the CLI, a test, MCP) reports nowhere. A report
//! only counts: it never changes the output.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::Arc;

thread_local! {
    static SINK: RefCell<Option<Arc<Progress>>> = const { RefCell::new(None) };
}

/// The live counters of one generation. Shared between the worker that
/// counts and the thread that reads.
#[derive(Debug, Default)]
pub struct Progress {
    steps: AtomicU64,
    total: AtomicU64,
    /// The cancel points of the job's own wrapper (`run_job`): they count
    /// as steps and as total, but they do not make a percentage by
    /// themselves, so a job whose generator announced nothing never reads
    /// "nearly done".
    job: AtomicU64,
    /// The highest percentage a reading gave, so a reading never goes
    /// back when a later pass adds to the total.
    shown: AtomicU8,
    complete: AtomicBool,
}

/// One reading of a [`Progress`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reading {
    /// Steps done so far.
    pub steps: u64,
    /// Steps announced so far, the job's own included.
    pub total: u64,
    /// The job's own cancel points, which are part of `steps` and `total`.
    pub job: u64,
    /// 0..=100 when a generator announced a count or the work is
    /// complete, else `None` (show the step count, or just "working").
    /// Below 100 until [`Progress::complete`].
    pub percent: Option<u8>,
    /// The work ended with a result.
    pub complete: bool,
}

impl Progress {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Count `n` steps done.
    pub fn add_steps(&self, n: u64) {
        self.steps.fetch_add(n, Ordering::Relaxed);
    }

    /// Announce `n` more steps to come.
    pub fn add_total(&self, n: u64) {
        self.total.fetch_add(n, Ordering::Relaxed);
    }

    /// Announce `n` cancel points of the job's own wrapper. They add to the
    /// total but alone give no percentage.
    pub fn add_job(&self, n: u64) {
        self.job.fetch_add(n, Ordering::Relaxed);
    }

    /// The work ended with a result: the reading is 100 %.
    pub fn complete(&self) {
        self.complete.store(true, Ordering::Relaxed);
    }

    /// The current reading. The percentage never decreases between two
    /// readings of the same [`Progress`].
    #[must_use]
    pub fn reading(&self) -> Reading {
        let steps = self.steps.load(Ordering::Relaxed);
        let announced = self.total.load(Ordering::Relaxed);
        let job = self.job.load(Ordering::Relaxed);
        let total = announced.saturating_add(job);
        let complete = self.complete.load(Ordering::Relaxed);
        let percent = if complete {
            self.shown.fetch_max(100, Ordering::Relaxed);
            Some(100)
        } else if announced > 0 {
            // Integer math, clamped: 99 is the most an unfinished job shows.
            let raw = steps.saturating_mul(100).checked_div(total).unwrap_or(0).min(99);
            let raw = u8::try_from(raw).unwrap_or(99);
            let before = self.shown.fetch_max(raw, Ordering::Relaxed);
            Some(before.max(raw))
        } else {
            None
        };
        Reading { steps, total, job, percent, complete }
    }
}

/// The progress sink of this thread while the scope lives. Drop restores
/// the sink that was there before.
#[must_use = "the sink is uninstalled when the scope drops"]
pub struct Scope {
    prev: Option<Arc<Progress>>,
}

impl Scope {
    /// Install `sink` as this thread's progress sink.
    pub fn install(sink: Arc<Progress>) -> Self {
        let prev = SINK.with(|s| s.borrow_mut().replace(sink));
        Self { prev }
    }
}

impl Drop for Scope {
    fn drop(&mut self) {
        let prev = self.prev.take();
        SINK.with(|s| *s.borrow_mut() = prev);
    }
}

/// Count one step on this thread's sink, if it has one.
pub fn step() {
    SINK.with(|s| {
        if let Some(p) = s.borrow().as_ref() {
            p.add_steps(1);
        }
    });
}

/// Announce the job's own `n` cancel points on this thread's sink, if it
/// has one. They give no percentage without a generator's count.
pub fn expect_job(n: usize) {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    SINK.with(|s| {
        if let Some(p) = s.borrow().as_ref() {
            p.add_job(n);
        }
    });
}

/// Announce `n` more steps on this thread's sink, if it has one.
pub fn expect(n: usize) {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    SINK.with(|s| {
        if let Some(p) = s.borrow().as_ref() {
            p.add_total(n);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_thread_without_a_scope_reports_nowhere() {
        step();
        expect(3);
        let p = Arc::new(Progress::new());
        assert_eq!(p.reading(), Reading::default());
    }

    #[test]
    fn steps_without_a_total_give_a_count_and_no_percent() {
        let p = Arc::new(Progress::new());
        let _s = Scope::install(Arc::clone(&p));
        step();
        step();
        let r = p.reading();
        assert_eq!((r.steps, r.total, r.percent), (2, 0, None));
    }

    #[test]
    fn a_total_gives_a_percent_below_100_until_complete() {
        let p = Arc::new(Progress::new());
        let _s = Scope::install(Arc::clone(&p));
        expect(4);
        step();
        assert_eq!(p.reading().percent, Some(25));
        for _ in 0..10 {
            step();
        }
        assert_eq!(p.reading().percent, Some(99), "more steps than announced stay below 100");
        p.complete();
        assert_eq!(p.reading().percent, Some(100));
    }

    #[test]
    fn the_percent_never_goes_back_when_the_total_grows() {
        let p = Arc::new(Progress::new());
        let _s = Scope::install(Arc::clone(&p));
        expect(2);
        step();
        assert_eq!(p.reading().percent, Some(50));
        expect(8); // a second pass announces more work: raw 10 %
        assert_eq!(p.reading().percent, Some(50));
    }

    #[test]
    fn the_jobs_own_steps_alone_give_no_percent_and_a_generator_count_does() {
        let p = Arc::new(Progress::new());
        let _s = Scope::install(Arc::clone(&p));
        expect_job(2);
        step();
        step();
        let r = p.reading();
        assert_eq!((r.steps, r.total, r.job, r.percent), (2, 2, 2, None), "a 2D job never reads nearly done");
        expect(8);
        step();
        let r = p.reading();
        assert_eq!((r.steps, r.total), (3, 10));
        assert_eq!(r.percent, Some(30));
    }

    #[test]
    fn the_scope_drop_uninstalls_the_sink() {
        let p = Arc::new(Progress::new());
        {
            let _s = Scope::install(Arc::clone(&p));
            step();
        }
        step();
        assert_eq!(p.reading().steps, 1);
    }
}
