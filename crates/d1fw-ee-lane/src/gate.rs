//! The provider's rules (`spec/end_effector_lane.shm/1.md` §5), on an
//! injected clock.
//!
//! [`Gate`] is everything a provider decides about a lane datagram: whether
//! the grant it names is the live one, whether the daemon's soft-kill latch
//! or a stop forbids it, whether its targets fit the declaration, whether it
//! is fresh and newer than the last, when the command ceiling lets it
//! through, and when the writer has gone silent for longer than it promised.
//! It owns no socket and no port and reads no clock: every input carries the
//! `CLOCK_MONOTONIC` nanoseconds it is judged at, so a test drives it through
//! every rule deterministically. The SDK's runtime feeds it the daemon's
//! `lane_control`, every datagram, every stop, and a poll per wake-up.

use crate::{
    FUTURE_TOLERANCE_MS, MAX_AGE_MS, MIN_KEEPALIVE_MS, Mode,
    frame::{Command, FrameError},
};

/// The daemon's authority over one side's lane, as its newest
/// `lane_control` sample states it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Authority {
    /// The daemon instance that published it.
    pub daemon_instance_id: u64,
    /// The grant generation: rises on every grant, release and revocation.
    pub generation: u64,
    /// The end-effector soft-kill latch.
    pub kill_latched: bool,
    /// The live grant, or `None` while nobody holds the lane.
    pub grant: Option<Grant>,
    /// The side's stop generation (`end_effector.shm/1` `control`).
    pub stop_generation: u64,
}

/// One grant of a lane.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Grant {
    /// The token every command of the grant carries; never zero.
    pub lane_token: u64,
    /// The provider instance whose offer the grant was made against.
    pub target_instance_id: u64,
    /// What the lane carries.
    pub mode: Mode,
    /// The holder's self-declared name.
    pub holder: String,
}

/// What a provider declares the lane's commands against.
#[derive(Debug, Clone, PartialEq)]
pub struct Limits {
    /// Each declared joint's `[min, max]`, in command order.
    pub joints: Vec<(f64, f64)>,
    /// The descriptor's `max_command_hz`, `None` for no ceiling.
    pub max_command_hz: Option<u32>,
    /// The longest keep-alive the provider's offer admits, milliseconds.
    pub max_keepalive_ms: u32,
}

/// What became of one datagram, or of the lane: the `verdict` of an echo.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Verdict {
    /// Delivered to the provider's device.
    Accepted,
    /// Held for the command ceiling and replaced by a newer command before
    /// its slot (newest wins).
    Superseded,
    /// Not a command of this version (§3).
    Malformed,
    /// No `lane_control` within [`crate::CONTROL_ABSENT_MS`].
    ControlAbsent,
    /// The daemon's soft-kill latch stands.
    KillLatched,
    /// Nobody holds the lane.
    NotGranted,
    /// The grant was made against another provider instance.
    OtherInstance,
    /// The command names another grant generation than the live one.
    StaleGeneration,
    /// The command's token is not the grant's.
    BadToken,
    /// A stop was executed under this grant generation.
    Spent,
    /// The command's mode is not the grant's.
    Mode,
    /// The command's joint count is not the declaration's.
    Count,
    /// A target is not finite or lies outside its joint's limits.
    Limits,
    /// The command is older than [`crate::MAX_AGE_MS`].
    Stale,
    /// The command's `mono_ns` lies ahead of the provider's clock.
    Future,
    /// The command's `timestamp_us` is not newer than the newest of its
    /// generation.
    NotNewer,
    /// The command's keep-alive is outside what the offer admits.
    Keepalive,
    /// The writer named no command within its keep-alive: the provider
    /// stopped (an event, not a datagram's verdict).
    Lapsed,
    /// Held for the command ceiling when the grant stopped being live.
    Revoked,
}

impl Verdict {
    /// Every verdict, in code order.
    pub const ALL: [Self; 19] = [
        Self::Accepted,
        Self::Superseded,
        Self::Malformed,
        Self::ControlAbsent,
        Self::KillLatched,
        Self::NotGranted,
        Self::OtherInstance,
        Self::StaleGeneration,
        Self::BadToken,
        Self::Spent,
        Self::Mode,
        Self::Count,
        Self::Limits,
        Self::Stale,
        Self::Future,
        Self::NotNewer,
        Self::Keepalive,
        Self::Lapsed,
        Self::Revoked,
    ];

    /// The verdict's code in an echo.
    #[must_use]
    pub fn code(self) -> u32 {
        let index = Self::ALL
            .iter()
            .position(|verdict| *verdict == self)
            .unwrap_or(0);
        u32::try_from(index).unwrap_or(0)
    }

    /// The verdict a code names.
    #[must_use]
    pub fn from_code(code: u32) -> Option<Self> {
        Self::ALL.get(usize::try_from(code).ok()?).copied()
    }

    /// The verdict's name, as logs and the daemon's API spell it.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Accepted => "accepted",
            Self::Superseded => "superseded",
            Self::Malformed => "malformed",
            Self::ControlAbsent => "control_absent",
            Self::KillLatched => "kill_latched",
            Self::NotGranted => "not_granted",
            Self::OtherInstance => "other_instance",
            Self::StaleGeneration => "stale_generation",
            Self::BadToken => "bad_token",
            Self::Spent => "spent",
            Self::Mode => "mode",
            Self::Count => "count",
            Self::Limits => "limits",
            Self::Stale => "stale",
            Self::Future => "future",
            Self::NotNewer => "not_newer",
            Self::Keepalive => "keepalive",
            Self::Lapsed => "lapsed",
            Self::Revoked => "revoked",
        }
    }
}

/// What the gate decided, for the runtime to act on.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// Hand these targets to the device now and echo them as accepted.
    Deliver(Command),
    /// Echo this refusal; `None` for a datagram that did not decode.
    Refused(Option<Command>, Verdict, Option<FrameError>),
    /// The writer went silent past its keep-alive: stop the device (as a
    /// stop: take the authority away, never open) and echo it.
    Lapsed(Command),
}

/// The lane being followed: the newest delivered command and when the
/// writer promised the next one by.
#[derive(Debug, Clone, PartialEq)]
struct Active {
    last: Command,
    deadline_ns: u64,
}

/// The provider's judgement of one side's lane.
#[derive(Debug, Clone)]
pub struct Gate {
    instance_id: u64,
    limits: Limits,
    /// The newest authority and when it was received.
    authority: Option<(Authority, u64)>,
    /// The stop generation acted on per daemon instance (the first sample
    /// of an instance is its baseline).
    stop_baseline: Option<(u64, u64)>,
    /// The highest grant generation a stop was executed under.
    spent: Option<u64>,
    /// The newest accepted-for-delivery `(generation, timestamp_us)`.
    newest: Option<(u64, u64)>,
    held: Option<Command>,
    next_slot_ns: u64,
    active: Option<Active>,
}

const MS: u64 = 1_000_000;

impl Gate {
    /// The gate of provider instance `instance_id`, declaring `limits`.
    #[must_use]
    pub const fn new(instance_id: u64, limits: Limits) -> Self {
        Self {
            instance_id,
            limits,
            authority: None,
            stop_baseline: None,
            spent: None,
            newest: None,
            held: None,
            next_slot_ns: 0,
            active: None,
        }
    }

    /// The limits commands are judged against.
    #[must_use]
    pub const fn limits(&self) -> &Limits {
        &self.limits
    }

    /// The newest authority, fresh or not.
    #[must_use]
    pub fn authority(&self) -> Option<&Authority> {
        self.authority.as_ref().map(|(authority, _)| authority)
    }

    /// The live grant for this provider: the daemon's authority is fresh,
    /// its latch clear, and it grants the lane against this instance. While
    /// one stands, the provider refuses the daemon's own `set` and `joints`
    /// (the two command paths are exclusive).
    #[must_use]
    pub fn granted(&self, now_ns: u64) -> Option<&Grant> {
        let (authority, received) = self.authority.as_ref()?;
        if now_ns.saturating_sub(*received) > crate::CONTROL_ABSENT_MS * MS
            || authority.kill_latched
        {
            return None;
        }
        authority
            .grant
            .as_ref()
            .filter(|grant| grant.target_instance_id == self.instance_id)
    }

    /// Whether a delivered command's keep-alive is still running.
    #[must_use]
    pub const fn following(&self) -> bool {
        self.active.is_some()
    }

    /// Take a `lane_control` sample received at `now_ns`.
    ///
    /// A new daemon instance starts afresh: its stop generation is a
    /// baseline, nothing it did before is a stop to act on, and nothing is
    /// carried over. A rise of the stop generation is a stop
    /// ([`Self::stop`]). A change of grant generation, a latch, or a grant
    /// withdrawn drops a command held for the ceiling and ends the lane
    /// being followed (without a lapse: the writer did not fall silent, its
    /// grant ended).
    pub fn take_authority(&mut self, authority: Authority, now_ns: u64) -> Vec<Event> {
        let mut events = Vec::new();
        let previous = self
            .authority
            .as_ref()
            .map(|(previous, _)| previous.clone());
        let same_daemon = previous
            .as_ref()
            .is_some_and(|previous| previous.daemon_instance_id == authority.daemon_instance_id);
        if !same_daemon {
            self.spent = None;
            self.newest = None;
            self.active = None;
            self.drop_held(&mut events, Verdict::Revoked);
            self.stop_baseline = Some((authority.daemon_instance_id, authority.stop_generation));
        } else if let Some((daemon, baseline)) = self.stop_baseline
            && daemon == authority.daemon_instance_id
            && authority.stop_generation > baseline
        {
            self.stop_baseline = Some((daemon, authority.stop_generation));
            // The stop spends the generation that was live when it was
            // issued; the sample carrying it may already name the next one.
            let spend = previous.as_ref().map_or(authority.generation, |previous| {
                previous.generation.max(authority.generation)
            });
            self.spend(spend, &mut events);
        }
        let generation_changed = previous
            .as_ref()
            .is_none_or(|previous| previous.generation != authority.generation);
        if generation_changed || authority.kill_latched || authority.grant.is_none() {
            self.drop_held(&mut events, Verdict::Revoked);
            if generation_changed {
                self.active = None;
                self.newest = None;
            }
        }
        if authority.kill_latched {
            self.active = None;
        }
        self.authority = Some((authority, now_ns));
        events
    }

    /// A stop was executed on the device (the daemon's `stop` request, or a
    /// rise of its stop generation): the live grant generation is spent, so
    /// no command of it moves the device again, and a held command is
    /// dropped. Idempotent.
    pub fn stop(&mut self) -> Vec<Event> {
        let mut events = Vec::new();
        let generation = self
            .authority
            .as_ref()
            .map_or(0, |(authority, _)| authority.generation);
        self.spend(generation, &mut events);
        events
    }

    fn spend(&mut self, generation: u64, events: &mut Vec<Event>) {
        self.spent = Some(self.spent.map_or(generation, |spent| spent.max(generation)));
        self.active = None;
        self.drop_held(events, Verdict::Revoked);
    }

    fn drop_held(&mut self, events: &mut Vec<Event>, verdict: Verdict) {
        if let Some(held) = self.held.take() {
            events.push(Event::Refused(Some(held), verdict, None));
        }
    }

    /// Judge one datagram received at `now_ns`.
    pub fn receive(&mut self, bytes: &[u8], now_ns: u64) -> Vec<Event> {
        let mut events = Vec::new();
        let command = match Command::decode(bytes) {
            Ok(command) => command,
            Err(error) => {
                events.push(Event::Refused(None, Verdict::Malformed, Some(error)));
                return events;
            }
        };
        if let Some(verdict) = self.judge(&command, now_ns) {
            events.push(Event::Refused(Some(command), verdict, None));
            return events;
        }
        self.newest = Some((command.generation, command.timestamp_us));
        self.drop_held(&mut events, Verdict::Superseded);
        if now_ns >= self.next_slot_ns {
            self.deliver(command, now_ns, &mut events);
        } else {
            self.held = Some(command);
        }
        events
    }

    /// Release a held command whose slot has opened (judged again against
    /// the authority as it now stands), and end a lane whose writer has gone
    /// silent past its keep-alive.
    pub fn poll(&mut self, now_ns: u64) -> Vec<Event> {
        let mut events = Vec::new();
        if self.held.is_some() && now_ns >= self.next_slot_ns {
            let held = self.held.take().expect("checked above");
            match self.judge_authority(&held, now_ns) {
                Some(verdict) => events.push(Event::Refused(Some(held), verdict, None)),
                None => self.deliver(held, now_ns, &mut events),
            }
        }
        if let Some(active) = &self.active
            && now_ns > active.deadline_ns
        {
            let last = active.last;
            self.active = None;
            events.push(Event::Lapsed(last));
        }
        events
    }

    fn deliver(&mut self, command: Command, now_ns: u64, events: &mut Vec<Event>) {
        self.next_slot_ns = match self.limits.max_command_hz {
            Some(hz) if hz > 0 => now_ns.saturating_add(1_000_000_000 / u64::from(hz)),
            _ => now_ns,
        };
        self.active = Some(Active {
            last: command,
            deadline_ns: now_ns.saturating_add(u64::from(command.keepalive_ms) * MS),
        });
        events.push(Event::Deliver(command));
    }

    /// The rules that depend on the daemon's authority (§5 rules 1 to 7).
    fn judge_authority(&self, command: &Command, now_ns: u64) -> Option<Verdict> {
        let Some((authority, received)) = &self.authority else {
            return Some(Verdict::ControlAbsent);
        };
        if now_ns.saturating_sub(*received) > crate::CONTROL_ABSENT_MS * MS {
            return Some(Verdict::ControlAbsent);
        }
        if authority.kill_latched {
            return Some(Verdict::KillLatched);
        }
        let Some(grant) = &authority.grant else {
            return Some(Verdict::NotGranted);
        };
        if grant.target_instance_id != self.instance_id {
            return Some(Verdict::OtherInstance);
        }
        if command.generation != authority.generation {
            return Some(Verdict::StaleGeneration);
        }
        if command.lane_token != grant.lane_token {
            return Some(Verdict::BadToken);
        }
        if self.spent.is_some_and(|spent| command.generation <= spent) {
            return Some(Verdict::Spent);
        }
        if Mode::from_code(command.mode) != Some(grant.mode) {
            return Some(Verdict::Mode);
        }
        None
    }

    /// Every rule of §5 a received command must pass.
    fn judge(&self, command: &Command, now_ns: u64) -> Option<Verdict> {
        if let Some(verdict) = self.judge_authority(command, now_ns) {
            return Some(verdict);
        }
        let targets = command.targets();
        if targets.len() != self.limits.joints.len() {
            return Some(Verdict::Count);
        }
        if targets
            .iter()
            .zip(&self.limits.joints)
            .any(|(target, (min, max))| !target.is_finite() || target < min || target > max)
        {
            return Some(Verdict::Limits);
        }
        if command.mono_ns > now_ns.saturating_add(FUTURE_TOLERANCE_MS * MS) {
            return Some(Verdict::Future);
        }
        if now_ns.saturating_sub(command.mono_ns) > MAX_AGE_MS * MS {
            return Some(Verdict::Stale);
        }
        if self.newest.is_some_and(|(generation, timestamp)| {
            generation == command.generation && command.timestamp_us <= timestamp
        }) {
            return Some(Verdict::NotNewer);
        }
        if command.keepalive_ms < MIN_KEEPALIVE_MS
            || command.keepalive_ms > self.limits.max_keepalive_ms
        {
            return Some(Verdict::Keepalive);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROVIDER: u64 = 0xabc;
    const DAEMON: u64 = 0xd1;
    const TOKEN: u64 = 0x5eed;

    fn limits() -> Limits {
        Limits {
            joints: vec![(0.0, 1.0), (-1.0, 1.0)],
            max_command_hz: Some(100),
            max_keepalive_ms: 1000,
        }
    }

    fn granted(generation: u64) -> Authority {
        Authority {
            daemon_instance_id: DAEMON,
            generation,
            kill_latched: false,
            grant: Some(Grant {
                lane_token: TOKEN,
                target_instance_id: PROVIDER,
                mode: Mode::Joints,
                holder: "tss".to_owned(),
            }),
            stop_generation: 0,
        }
    }

    struct Writer {
        seq: u64,
        timestamp: u64,
    }

    impl Writer {
        const fn new() -> Self {
            Self {
                seq: 0,
                timestamp: 1_000,
            }
        }

        fn command(&mut self, now: u64, generation: u64, targets: &[f64]) -> Command {
            self.seq += 1;
            self.timestamp += 10;
            Command::joints(
                9,
                self.seq,
                now,
                generation,
                TOKEN,
                self.timestamp,
                200,
                targets,
            )
        }
    }

    fn at(ms: u64) -> u64 {
        1_000_000_000 + ms * MS
    }

    fn verdicts(events: &[Event]) -> Vec<Verdict> {
        events
            .iter()
            .map(|event| match event {
                Event::Deliver(_) => Verdict::Accepted,
                Event::Refused(_, verdict, _) => *verdict,
                Event::Lapsed(_) => Verdict::Lapsed,
            })
            .collect()
    }

    fn gate_granted(generation: u64) -> Gate {
        let mut gate = Gate::new(PROVIDER, limits());
        assert!(gate.take_authority(granted(generation), at(0)).is_empty());
        gate
    }

    #[test]
    fn a_granted_command_is_delivered() {
        let mut gate = gate_granted(3);
        let mut writer = Writer::new();
        let events = gate.receive(&writer.command(at(1), 3, &[0.5, 0.0]).encode(), at(1));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
        assert!(gate.granted(at(1)).is_some());
        assert!(gate.following());
    }

    #[test]
    fn without_control_nothing_moves() {
        let mut gate = Gate::new(PROVIDER, limits());
        let mut writer = Writer::new();
        let events = gate.receive(&writer.command(at(1), 1, &[0.5, 0.0]).encode(), at(1));
        assert_eq!(verdicts(&events), vec![Verdict::ControlAbsent]);
        let mut gate = gate_granted(1);
        let events = gate.receive(&writer.command(at(501), 1, &[0.5, 0.0]).encode(), at(501));
        assert_eq!(verdicts(&events), vec![Verdict::ControlAbsent]);
        assert!(gate.granted(at(501)).is_none());
    }

    #[test]
    fn the_latch_refuses_and_ends_the_lane() {
        let mut gate = gate_granted(1);
        let mut writer = Writer::new();
        gate.receive(&writer.command(at(1), 1, &[0.5, 0.0]).encode(), at(1));
        let mut latched = granted(1);
        latched.kill_latched = true;
        gate.take_authority(latched, at(2));
        assert!(!gate.following());
        assert!(gate.granted(at(2)).is_none());
        let events = gate.receive(&writer.command(at(20), 1, &[0.5, 0.0]).encode(), at(20));
        assert_eq!(verdicts(&events), vec![Verdict::KillLatched]);
        // No lapse is reported for a lane the latch ended.
        assert!(gate.poll(at(900)).is_empty());
    }

    #[test]
    fn every_authority_rule_refuses_by_name() {
        let mut writer = Writer::new();
        let mut gate = Gate::new(PROVIDER, limits());
        let mut none = granted(4);
        none.grant = None;
        gate.take_authority(none, at(0));
        let events = gate.receive(&writer.command(at(1), 4, &[0.5, 0.0]).encode(), at(1));
        assert_eq!(verdicts(&events), vec![Verdict::NotGranted]);

        let mut other = granted(5);
        other.grant.as_mut().unwrap().target_instance_id = 1;
        gate.take_authority(other, at(2));
        let events = gate.receive(&writer.command(at(3), 5, &[0.5, 0.0]).encode(), at(3));
        assert_eq!(verdicts(&events), vec![Verdict::OtherInstance]);

        gate.take_authority(granted(6), at(4));
        let events = gate.receive(&writer.command(at(5), 5, &[0.5, 0.0]).encode(), at(5));
        assert_eq!(verdicts(&events), vec![Verdict::StaleGeneration]);

        let mut bad = writer.command(at(6), 6, &[0.5, 0.0]);
        bad.lane_token = TOKEN + 1;
        let events = gate.receive(&bad.encode(), at(6));
        assert_eq!(verdicts(&events), vec![Verdict::BadToken]);
    }

    #[test]
    fn every_command_rule_refuses_by_name() {
        let mut gate = gate_granted(1);
        let mut writer = Writer::new();
        let cases: Vec<(Command, Verdict)> = vec![
            (writer.command(at(1), 1, &[0.5]), Verdict::Count),
            (writer.command(at(1), 1, &[1.5, 0.0]), Verdict::Limits),
            (writer.command(at(1), 1, &[f64::NAN, 0.0]), Verdict::Limits),
            (writer.command(at(10), 1, &[0.5, 0.0]), Verdict::Future),
        ];
        for (command, verdict) in cases {
            assert_eq!(
                verdicts(&gate.receive(&command.encode(), at(1))),
                vec![verdict]
            );
        }
        let old = writer.command(at(0), 1, &[0.5, 0.0]);
        assert_eq!(
            verdicts(&gate.receive(&old.encode(), at(201))),
            vec![Verdict::Stale]
        );
        let mut slow = writer.command(at(1), 1, &[0.5, 0.0]);
        slow.keepalive_ms = 1001;
        assert_eq!(
            verdicts(&gate.receive(&slow.encode(), at(1))),
            vec![Verdict::Keepalive]
        );
        slow.keepalive_ms = MIN_KEEPALIVE_MS - 1;
        assert_eq!(
            verdicts(&gate.receive(&slow.encode(), at(1))),
            vec![Verdict::Keepalive]
        );
        let first = writer.command(at(1), 1, &[0.5, 0.0]);
        assert_eq!(
            verdicts(&gate.receive(&first.encode(), at(1))),
            vec![Verdict::Accepted]
        );
        let mut again = writer.command(at(30), 1, &[0.5, 0.0]);
        again.timestamp_us = first.timestamp_us;
        assert_eq!(
            verdicts(&gate.receive(&again.encode(), at(30))),
            vec![Verdict::NotNewer]
        );
        assert_eq!(
            verdicts(&gate.receive(&[0_u8; 10], at(30))),
            vec![Verdict::Malformed]
        );
    }

    #[test]
    fn a_stop_spends_the_grant_until_a_new_generation() {
        let mut gate = gate_granted(7);
        let mut writer = Writer::new();
        gate.receive(&writer.command(at(1), 7, &[0.5, 0.0]).encode(), at(1));
        assert!(gate.stop().is_empty());
        assert!(!gate.following());
        let events = gate.receive(&writer.command(at(20), 7, &[0.5, 0.0]).encode(), at(20));
        assert_eq!(verdicts(&events), vec![Verdict::Spent]);
        gate.take_authority(granted(8), at(21));
        let events = gate.receive(&writer.command(at(22), 8, &[0.5, 0.0]).encode(), at(22));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
    }

    #[test]
    fn a_stop_generation_rise_is_a_stop_and_the_first_is_a_baseline() {
        let mut gate = Gate::new(PROVIDER, limits());
        let mut first = granted(2);
        first.stop_generation = 40;
        gate.take_authority(first, at(0));
        let mut writer = Writer::new();
        let events = gate.receive(&writer.command(at(1), 2, &[0.5, 0.0]).encode(), at(1));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
        let mut stopped = granted(2);
        stopped.stop_generation = 41;
        gate.take_authority(stopped, at(30));
        let events = gate.receive(&writer.command(at(31), 2, &[0.5, 0.0]).encode(), at(31));
        assert_eq!(verdicts(&events), vec![Verdict::Spent]);
        // A restarted daemon's stop generation is a new baseline.
        let mut restarted = granted(1);
        restarted.daemon_instance_id = DAEMON + 1;
        restarted.stop_generation = 3;
        gate.take_authority(restarted, at(40));
        let events = gate.receive(&writer.command(at(41), 1, &[0.5, 0.0]).encode(), at(41));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
    }

    #[test]
    fn a_stop_published_with_the_next_generation_still_spends_the_old_one() {
        let mut gate = gate_granted(2);
        let mut writer = Writer::new();
        gate.receive(&writer.command(at(1), 2, &[0.5, 0.0]).encode(), at(1));
        let mut revoked = granted(3);
        revoked.grant = None;
        revoked.stop_generation = 1;
        gate.take_authority(revoked, at(5));
        gate.take_authority(granted(3), at(6));
        let events = gate.receive(&writer.command(at(7), 3, &[0.5, 0.0]).encode(), at(7));
        assert_eq!(verdicts(&events), vec![Verdict::Spent]);
        gate.take_authority(granted(4), at(20));
        let events = gate.receive(&writer.command(at(21), 4, &[0.5, 0.0]).encode(), at(21));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
    }

    #[test]
    fn the_ceiling_holds_the_newest_and_supersedes_the_rest() {
        let mut gate = gate_granted(1);
        let mut writer = Writer::new();
        assert_eq!(
            verdicts(&gate.receive(&writer.command(at(0), 1, &[0.1, 0.0]).encode(), at(0))),
            vec![Verdict::Accepted]
        );
        // 100 Hz: the next slot opens 10 ms later.
        assert!(
            gate.receive(&writer.command(at(2), 1, &[0.2, 0.0]).encode(), at(2))
                .is_empty()
        );
        assert_eq!(
            verdicts(&gate.receive(&writer.command(at(4), 1, &[0.3, 0.0]).encode(), at(4))),
            vec![Verdict::Superseded]
        );
        assert!(gate.poll(at(9)).is_empty());
        let events = gate.poll(at(10));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
        let Event::Deliver(delivered) = &events[0] else {
            panic!("{events:?}");
        };
        assert_eq!(delivered.targets(), &[0.3, 0.0]);
    }

    #[test]
    fn a_held_command_is_dropped_when_the_grant_ends() {
        let mut gate = gate_granted(1);
        let mut writer = Writer::new();
        gate.receive(&writer.command(at(0), 1, &[0.1, 0.0]).encode(), at(0));
        gate.receive(&writer.command(at(2), 1, &[0.2, 0.0]).encode(), at(2));
        let mut released = granted(2);
        released.grant = None;
        let events = gate.take_authority(released, at(3));
        assert_eq!(verdicts(&events), vec![Verdict::Revoked]);
        assert!(gate.poll(at(20)).is_empty());
    }

    #[test]
    fn a_silent_writer_lapses_once() {
        let mut gate = gate_granted(1);
        let mut writer = Writer::new();
        gate.receive(&writer.command(at(0), 1, &[0.1, 0.0]).encode(), at(0));
        assert!(gate.poll(at(200)).is_empty());
        let events = gate.poll(at(201));
        assert_eq!(verdicts(&events), vec![Verdict::Lapsed]);
        assert!(!gate.following());
        assert!(gate.poll(at(500)).is_empty());
        // A writer that comes back is followed again.
        gate.take_authority(granted(1), at(500));
        let events = gate.receive(&writer.command(at(501), 1, &[0.1, 0.0]).encode(), at(501));
        assert_eq!(verdicts(&events), vec![Verdict::Accepted]);
    }

    #[test]
    fn verdict_codes_round_trip() {
        for verdict in Verdict::ALL {
            assert_eq!(Verdict::from_code(verdict.code()), Some(verdict));
        }
        assert_eq!(Verdict::Accepted.code(), 0);
        assert_eq!(Verdict::Revoked.code(), 18);
        assert_eq!(Verdict::from_code(19), None);
    }
}
