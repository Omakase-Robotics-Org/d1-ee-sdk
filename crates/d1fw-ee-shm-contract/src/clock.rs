//! The clock every `mono_ns` field and every deadline of the contract is
//! read from.
//!
//! `CLOCK_MONOTONIC` is one clock for every process of a host, so the daemon
//! and a provider can compare each other's stamps: the age of a heartbeat,
//! whether a command's start deadline has passed. It is never stepped by NTP
//! or by an operator, which the wall clock is.

/// Nanoseconds on this host's `CLOCK_MONOTONIC`.
#[must_use]
pub fn monotonic_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    let secs = u64::try_from(now.tv_sec).unwrap_or(0);
    let nanos = u64::try_from(now.tv_nsec).unwrap_or(0);
    secs.saturating_mul(1_000_000_000).saturating_add(nanos)
}

/// Microseconds since the Unix epoch on this host's wall clock: the clock a
/// `joints` command's `timestamp_us` and a tick's `timestamp_us` are in.
#[must_use]
pub fn wall_clock_us() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |elapsed| {
            u64::try_from(elapsed.as_micros()).unwrap_or(u64::MAX)
        })
}

/// Where a [`Clock`] reads the contract's monotonic time from, when it is
/// not `CLOCK_MONOTONIC`.
pub trait TimeSource: Send + Sync + std::fmt::Debug {
    /// Nanoseconds on this source's monotonic clock.
    fn monotonic_ns(&self) -> u64;
}

/// The clock a component stamps `mono_ns` with and judges the contract's
/// windows on: the age of a heartbeat or a tx frame, a command's start
/// deadline, a wait for the relay. [`Clock::real`] (the default) is
/// `CLOCK_MONOTONIC`, what every component on a robot uses. A test injects
/// another ([`ManualClock`]) into the daemon's side and the provider's side
/// alike, so both stamp and judge on one clock that moves only when the test
/// says, and a busy host cannot run a window out. Waits keep sleeping in
/// real time; only whether a deadline has passed is read from the clock.
#[derive(Clone, Default)]
pub struct Clock(Option<std::sync::Arc<dyn TimeSource>>);

impl Clock {
    /// `CLOCK_MONOTONIC`.
    #[must_use]
    pub const fn real() -> Self {
        Self(None)
    }

    /// The clock `source` keeps.
    #[must_use]
    pub fn from_source(source: std::sync::Arc<dyn TimeSource>) -> Self {
        Self(Some(source))
    }

    /// Whether this is `CLOCK_MONOTONIC`.
    #[must_use]
    pub const fn is_real(&self) -> bool {
        self.0.is_none()
    }

    /// Nanoseconds on this clock.
    #[must_use]
    pub fn monotonic_ns(&self) -> u64 {
        self.0
            .as_ref()
            .map_or_else(monotonic_ns, |source| source.monotonic_ns())
    }

    /// How long ago `then_ns` (on this clock) was; zero for a time ahead.
    #[must_use]
    pub fn since(&self, then_ns: u64) -> std::time::Duration {
        std::time::Duration::from_nanos(self.monotonic_ns().saturating_sub(then_ns))
    }

    /// The deadline `timeout` from now, on this clock.
    #[must_use]
    pub fn deadline(&self, timeout: std::time::Duration) -> u64 {
        self.monotonic_ns()
            .saturating_add(u64::try_from(timeout.as_nanos()).unwrap_or(u64::MAX))
    }

    /// How long to sleep (in real time) before looking at `deadline_ns`
    /// again: what is left of it on the real clock, at most
    /// [`INJECTED_SLICE`] on an injected one (which may not move while the
    /// caller sleeps); `None` once it has passed.
    #[must_use]
    pub fn left(&self, deadline_ns: u64) -> Option<std::time::Duration> {
        let now = self.monotonic_ns();
        (now < deadline_ns).then(|| {
            let left = std::time::Duration::from_nanos(deadline_ns - now);
            if self.is_real() {
                left
            } else {
                left.min(INJECTED_SLICE)
            }
        })
    }
}

/// How long a wait on an injected clock sleeps between looks at it.
pub const INJECTED_SLICE: std::time::Duration = std::time::Duration::from_millis(2);

impl std::fmt::Debug for Clock {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.0 {
            None => formatter.write_str("Clock::real"),
            Some(source) => write!(formatter, "Clock({source:?})"),
        }
    }
}

impl PartialEq for Clock {
    fn eq(&self, other: &Self) -> bool {
        match (&self.0, &other.0) {
            (None, None) => true,
            (Some(a), Some(b)) => std::sync::Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}

/// A monotonic clock that moves only when it is set or advanced: a test's
/// clock. Clones share the time.
#[derive(Clone, Debug)]
pub struct ManualClock(std::sync::Arc<std::sync::atomic::AtomicU64>);

impl ManualClock {
    /// A clock at `start_ns` (not zero: a zero stamp reads as "none" in
    /// places).
    #[must_use]
    pub fn new(start_ns: u64) -> Self {
        Self(std::sync::Arc::new(std::sync::atomic::AtomicU64::new(
            start_ns.max(1),
        )))
    }

    /// Nanoseconds on this clock.
    #[must_use]
    pub fn now_ns(&self) -> u64 {
        self.0.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// Move the clock to `ns`; never back.
    pub fn set_ns(&self, ns: u64) {
        self.0.fetch_max(ns, std::sync::atomic::Ordering::SeqCst);
    }

    /// Move the clock on by `by`.
    pub fn advance(&self, by: std::time::Duration) {
        self.0.fetch_add(
            u64::try_from(by.as_nanos()).unwrap_or(u64::MAX),
            std::sync::atomic::Ordering::SeqCst,
        );
    }

    /// This clock as a [`Clock`] to inject.
    #[must_use]
    pub fn clock(&self) -> Clock {
        Clock::from_source(std::sync::Arc::new(self.clone()))
    }
}

impl Default for ManualClock {
    /// A clock at one second.
    fn default() -> Self {
        Self::new(1_000_000_000)
    }
}

impl TimeSource for ManualClock {
    fn monotonic_ns(&self) -> u64 {
        self.now_ns()
    }
}

#[cfg(test)]
mod tests {
    use super::monotonic_ns;

    #[test]
    fn the_monotonic_clock_does_not_go_back() {
        let first = monotonic_ns();
        let second = monotonic_ns();
        assert!(first > 0);
        assert!(second >= first);
    }

    #[test]
    fn a_manual_clock_moves_only_when_told_and_a_deadline_follows_it() {
        let manual = super::ManualClock::new(5_000);
        let clock = manual.clock();
        assert!(!clock.is_real());
        assert_eq!(clock.monotonic_ns(), 5_000);
        let deadline = clock.deadline(std::time::Duration::from_millis(100));
        assert_eq!(clock.left(deadline), Some(super::INJECTED_SLICE));
        manual.advance(std::time::Duration::from_millis(99));
        assert!(clock.left(deadline).is_some());
        manual.advance(std::time::Duration::from_millis(1));
        assert_eq!(clock.left(deadline), None);
        manual.set_ns(0);
        assert_eq!(clock.monotonic_ns(), 100_005_000, "a clock never goes back");
        assert_eq!(clock, clock.clone());
        assert_ne!(clock, super::Clock::real());
    }
}
