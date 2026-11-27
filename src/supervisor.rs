//! Hardware-independent task lease / heartbeat supervisor.
//!
//! # Model
//!
//! * A [`TaskTable<N>`] is a fixed-size, `static`-friendly table of `N` slots
//!   (`1 <= N <= 32`).
//! * A task calls [`TaskTable::register`] to obtain a [`TaskHandle`] with a
//!   deadline in ticks, then calls [`TaskHandle::checkin`] at least once per
//!   deadline. A task is *overdue* when more than `deadline` ticks have passed
//!   since its last check-in (exactly `deadline` ticks is still on time).
//! * A [`Supervisor`] owns a [`WatchdogBackend`] and is driven by
//!   [`Supervisor::poll`] (synchronous) or [`Supervisor::run`] (async). It
//!   reloads the hardware watchdog **only** if no *active* task is overdue.
//!   Paused and unregistered slots never cause a timeout.
//!
//! # Concurrency
//!
//! `checkin` is a single atomic store: wait-free and safe from any context
//! (task, interrupt, other core). Registration and resume use a short
//! [`critical_section`]. `poll` only performs atomic loads. All state is
//! fixed-size; nothing allocates.
//!
//! # Timing budget
//!
//! Ticks are `u32` and compared with wrapping arithmetic, so any monotonic
//! free-running counter works (e.g. the 1 MHz RP2350 timer's low word).
//! Deadlines must be below 2^31 ticks. To guarantee the stall record is
//! written before the hardware resets the chip, choose
//! `hardware_timeout > max_task_deadline + poll_period`.

use core::convert::Infallible;
use core::future::Future;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use crate::{ResetReason, ScratchIndex};

/// Operations the supervisor needs from the watchdog hardware.
///
/// Implemented by [`crate::hal::Watchdog`]; tests use an in-memory mock.
pub trait WatchdogBackend {
    /// Reloads the hardware watchdog counter.
    fn feed(&mut self);
    /// Reads a scratch register (persists across watchdog resets).
    fn read_scratch(&self, idx: ScratchIndex) -> u32;
    /// Writes a scratch register (persists across watchdog resets).
    fn write_scratch(&mut self, idx: ScratchIndex, val: u32);
}

// ---------------------------------------------------------------------------
// Task table
// ---------------------------------------------------------------------------

const FREE: u8 = 0;
const PAUSED: u8 = 1;
const ACTIVE: u8 = 2;

/// Wrapping elapsed values at or above this are "timestamp is in the future".
const HALF_RANGE: u32 = 0x8000_0000;

struct Slot {
    state: AtomicU8,
    deadline: AtomicU32,
    last: AtomicU32,
}

impl Slot {
    const fn new() -> Self {
        Self {
            state: AtomicU8::new(FREE),
            deadline: AtomicU32::new(0),
            last: AtomicU32::new(0),
        }
    }
}

/// Why [`TaskTable::register`] failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegisterError {
    /// All `N` slots are in use.
    Full,
    /// The deadline is 0 or not below 2^31 ticks.
    InvalidDeadline,
}

/// Fixed-size table of task leases, shared between tasks and the supervisor.
///
/// Create it in a `static`: `static TASKS: TaskTable<4> = TaskTable::new();`.
pub struct TaskTable<const N: usize> {
    slots: [Slot; N],
}

impl<const N: usize> TaskTable<N> {
    const SIZE_OK: () = assert!(N >= 1 && N <= 32, "TaskTable supports 1..=32 tasks");

    /// Creates an empty table. Usable in `static` initialisers.
    pub const fn new() -> Self {
        let () = Self::SIZE_OK;
        #[allow(clippy::declare_interior_mutable_const)]
        const EMPTY: Slot = Slot::new();
        Self { slots: [EMPTY; N] }
    }

    /// Registers a task and starts its first deadline window at `now`.
    ///
    /// The returned handle's [`id`](TaskHandle::id) is the slot index
    /// (`0..N`) and is the bit position reported in a [`StalledSet`].
    /// Dropping the handle deregisters the task.
    pub fn register(
        &self,
        deadline_ticks: u32,
        now: u32,
    ) -> Result<TaskHandle<'_>, RegisterError> {
        if deadline_ticks == 0 || deadline_ticks >= HALF_RANGE {
            return Err(RegisterError::InvalidDeadline);
        }
        critical_section::with(|_| {
            for (i, slot) in self.slots.iter().enumerate() {
                if slot.state.load(Ordering::Relaxed) == FREE {
                    slot.deadline.store(deadline_ticks, Ordering::Relaxed);
                    slot.last.store(now, Ordering::Relaxed);
                    // Publish the fully initialised slot to `poll`.
                    slot.state.store(ACTIVE, Ordering::Release);
                    return Ok(TaskHandle { slot, id: i as u8 });
                }
            }
            Err(RegisterError::Full)
        })
    }

    /// Number of slots currently registered (active or paused).
    pub fn registered(&self) -> usize {
        self.slots
            .iter()
            .filter(|s| s.state.load(Ordering::Relaxed) != FREE)
            .count()
    }

    /// Bitmask of overdue active tasks at time `now`.
    fn overdue_mask(&self, now: u32) -> u32 {
        let mut mask = 0u32;
        for (i, slot) in self.slots.iter().enumerate() {
            if slot.state.load(Ordering::Acquire) != ACTIVE {
                continue;
            }
            let last = slot.last.load(Ordering::Acquire);
            let deadline = slot.deadline.load(Ordering::Relaxed);
            let elapsed = now.wrapping_sub(last);
            // `elapsed >= HALF_RANGE` means the check-in happened after `now`
            // was sampled (race with a task); that is never a timeout.
            if elapsed < HALF_RANGE && elapsed > deadline {
                mask |= 1 << i;
            }
        }
        mask
    }
}

impl<const N: usize> Default for TaskTable<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// A registered task's lease. Call [`checkin`](Self::checkin) before the
/// deadline expires.
pub struct TaskHandle<'a> {
    slot: &'a Slot,
    id: u8,
}

impl<'a> TaskHandle<'a> {
    /// Slot index of this task; also its bit in [`StalledSet::mask`].
    pub fn id(&self) -> u8 {
        self.id
    }

    /// Returns the configured deadline in ticks.
    pub fn deadline(&self) -> u32 {
        self.slot.deadline.load(Ordering::Relaxed)
    }

    /// Reports liveness at time `now` (wait-free, interrupt-safe).
    #[inline]
    pub fn checkin(&self, now: u32) {
        self.slot.last.store(now, Ordering::Release);
    }

    /// Alias for [`checkin`](Self::checkin).
    #[inline]
    pub fn feed(&self, now: u32) {
        self.checkin(now);
    }

    /// Suspends monitoring (e.g. before a long, expected blocking operation).
    /// A paused task never causes a timeout.
    pub fn pause(&self) {
        self.slot.state.store(PAUSED, Ordering::Release);
    }

    /// Resumes monitoring with a fresh deadline window starting at `now`.
    pub fn resume(&self, now: u32) {
        critical_section::with(|_| {
            self.slot.last.store(now, Ordering::Relaxed);
            self.slot.state.store(ACTIVE, Ordering::Release);
        });
    }

    /// Returns `true` if the task is currently monitored.
    pub fn is_active(&self) -> bool {
        self.slot.state.load(Ordering::Acquire) == ACTIVE
    }

    /// Deregisters the task, freeing its slot. Equivalent to dropping.
    pub fn deregister(self) {}
}

impl Drop for TaskHandle<'_> {
    fn drop(&mut self) {
        self.slot.state.store(FREE, Ordering::Release);
    }
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

/// Marker stored in `SCRATCH0` when a stall record is valid ("WDG1").
pub const STALL_MAGIC: u32 = 0x5744_4731;
/// Scratch register holding [`STALL_MAGIC`] (written last, so it commits the record).
pub const SCRATCH_MAGIC: ScratchIndex = ScratchIndex::S0;
/// Scratch register holding the stalled-task bitmask.
pub const SCRATCH_MASK: ScratchIndex = ScratchIndex::S1;
/// Scratch register holding the tick count at which the stall was detected.
pub const SCRATCH_TICKS: ScratchIndex = ScratchIndex::S2;

/// Set of stalled task IDs as a bitmask (bit `i` = task slot `i`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StalledSet(u32);

impl StalledSet {
    /// Raw bitmask.
    pub const fn mask(self) -> u32 {
        self.0
    }
    /// Whether task `id` is in the set.
    pub const fn contains(self, id: u8) -> bool {
        id < 32 && self.0 & (1 << id) != 0
    }
    /// Lowest stalled task ID, if any.
    pub const fn first(self) -> Option<u8> {
        if self.0 == 0 {
            None
        } else {
            Some(self.0.trailing_zeros() as u8)
        }
    }
}

/// Outcome of one [`Supervisor::poll`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Health {
    /// Every active task is on time; the hardware watchdog was reloaded.
    Healthy,
    /// At least one active task is overdue; the hardware was **not** reloaded.
    Stalled(StalledSet),
}

/// Stall information recovered from the scratch registers after a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StallRecord {
    /// Bitmask of tasks that were overdue when the stall was recorded.
    pub mask: u32,
    /// Tick count (supervisor time base) at detection.
    pub at_ticks: u32,
}

impl StallRecord {
    /// Lowest stalled task ID.
    pub const fn first_task(&self) -> Option<u8> {
        StalledSet(self.mask).first()
    }
}

/// Reads a valid stall record from the scratch registers, if present.
pub fn read_stall_record<B: WatchdogBackend>(backend: &B) -> Option<StallRecord> {
    if backend.read_scratch(SCRATCH_MAGIC) != STALL_MAGIC {
        return None;
    }
    let mask = backend.read_scratch(SCRATCH_MASK);
    if mask == 0 {
        return None;
    }
    Some(StallRecord { mask, at_ticks: backend.read_scratch(SCRATCH_TICKS) })
}

/// Invalidates any stall record. Call after consuming it at boot.
pub fn clear_stall_record<B: WatchdogBackend>(backend: &mut B) {
    backend.write_scratch(SCRATCH_MAGIC, 0);
}

fn write_stall_record<B: WatchdogBackend>(backend: &mut B, mask: u32, now: u32) {
    // Magic is written last so a half-written record is never trusted.
    backend.write_scratch(SCRATCH_MASK, mask);
    backend.write_scratch(SCRATCH_TICKS, now);
    backend.write_scratch(SCRATCH_MAGIC, STALL_MAGIC);
}

/// Combined boot-time diagnosis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootReport {
    /// Why the chip reset.
    pub reason: ResetReason,
    /// Present only if the reset was a watchdog timeout *and* a valid record exists.
    pub stall: Option<StallRecord>,
}

/// Builds a [`BootReport`]. Stale scratch contents are ignored unless the
/// reset really was a watchdog timeout.
pub fn boot_report<B: WatchdogBackend>(backend: &B, reason: ResetReason) -> BootReport {
    let stall = if reason == ResetReason::WatchdogTimeout {
        read_stall_record(backend)
    } else {
        None
    };
    BootReport { reason, stall }
}

// ---------------------------------------------------------------------------
// Supervisor
// ---------------------------------------------------------------------------

/// Monotonic tick source plus delay future, for [`Supervisor::run`].
///
/// Implement this on top of any executor timer (for example a
/// `hazard3-executor` timer queue) or a hand-written future.
pub trait AsyncTimer {
    /// Future that completes after the requested delay.
    type Delay: Future<Output = ()>;
    /// Current tick count (wrapping `u32`, same base as task check-ins).
    fn now_ticks(&self) -> u32;
    /// Returns a future that resolves after `ticks` ticks.
    fn delay_ticks(&self, ticks: u32) -> Self::Delay;
}

/// Evaluates task leases and conditionally feeds the hardware watchdog.
pub struct Supervisor<'a, B: WatchdogBackend, const N: usize> {
    table: &'a TaskTable<N>,
    backend: B,
    recorded: Option<u32>,
}

impl<'a, B: WatchdogBackend, const N: usize> Supervisor<'a, B, N> {
    /// Creates a supervisor over `table` using `backend`.
    ///
    /// Existing scratch contents (e.g. a record from the previous boot) are
    /// left untouched until a poll finds all tasks healthy after a stall.
    pub fn new(table: &'a TaskTable<N>, backend: B) -> Self {
        Self { table, backend, recorded: None }
    }

    /// Evaluates all active tasks at `now`.
    ///
    /// * All on time → reloads the hardware watchdog, clears any stall record
    ///   this supervisor wrote earlier, returns [`Health::Healthy`].
    /// * Any overdue → does **not** reload, records the stalled mask and
    ///   `now` in the scratch registers (once per distinct mask), returns
    ///   [`Health::Stalled`]. The hardware watchdog will then expire.
    ///
    /// Call this from a lower-priority context than the tasks it watches
    /// (main loop or an async task), never as a blind feed in a timer ISR.
    pub fn poll(&mut self, now: u32) -> Health {
        let mask = self.table.overdue_mask(now);
        if mask == 0 {
            if self.recorded.take().is_some() {
                clear_stall_record(&mut self.backend);
            }
            self.backend.feed();
            Health::Healthy
        } else {
            if self.recorded != Some(mask) {
                write_stall_record(&mut self.backend, mask, now);
                self.recorded = Some(mask);
            }
            Health::Stalled(StalledSet(mask))
        }
    }

    /// Async supervision loop: polls every `period_ticks` forever.
    ///
    /// Spawn it as a dedicated low-priority task. It never feeds the hardware
    /// other than through [`poll`](Self::poll)'s health check.
    pub async fn run<T: AsyncTimer>(&mut self, timer: &T, period_ticks: u32) -> Infallible {
        loop {
            self.poll(timer.now_ticks());
            timer.delay_ticks(period_ticks).await;
        }
    }

    /// Shared access to the backend.
    pub fn backend(&self) -> &B {
        &self.backend
    }

    /// Exclusive access to the backend (e.g. to read scratch registers).
    pub fn backend_mut(&mut self) -> &mut B {
        &mut self.backend
    }

    /// Consumes the supervisor and returns the backend.
    pub fn into_backend(self) -> B {
        self.backend
    }

    /// The task table this supervisor watches.
    pub fn table(&self) -> &'a TaskTable<N> {
        self.table
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};
    use std::pin::{pin, Pin};
    use std::rc::Rc;
    use std::sync::Arc;
    use std::task::{Context, Poll, Wake, Waker};

    #[derive(Clone, Default)]
    struct Mock {
        feeds: Rc<Cell<u32>>,
        scratch: Rc<RefCell<[u32; 8]>>,
    }

    impl WatchdogBackend for Mock {
        fn feed(&mut self) {
            self.feeds.set(self.feeds.get() + 1);
        }
        fn read_scratch(&self, i: ScratchIndex) -> u32 {
            self.scratch.borrow()[i.get()]
        }
        fn write_scratch(&mut self, i: ScratchIndex, v: u32) {
            self.scratch.borrow_mut()[i.get()] = v;
        }
    }

    #[test]
    fn healthy_multi_task_checkins_keep_feeding() {
        let table = TaskTable::<4>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(100, 0).unwrap();
        let b = table.register(200, 0).unwrap();
        let c = table.register(300, 0).unwrap();
        let mut polls = 0;
        for t in (0..=2000u32).step_by(50) {
            a.checkin(t);
            b.checkin(t);
            c.checkin(t);
            assert_eq!(sup.poll(t), Health::Healthy);
            polls += 1;
        }
        assert_eq!(mock.feeds.get(), polls);
        assert!(read_stall_record(&mock).is_none());
    }

    #[test]
    fn stalled_task_blocks_feed_and_is_recorded() {
        let table = TaskTable::<4>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(100, 0).unwrap();
        let b = table.register(100, 0).unwrap();
        let c = table.register(300, 0).unwrap();
        assert_eq!(c.id(), 2);

        // `c` last checks in at t=100, then stalls.
        for t in (0..=100u32).step_by(10) {
            a.checkin(t);
            b.checkin(t);
            c.checkin(t);
            assert_eq!(sup.poll(t), Health::Healthy);
        }
        let feeds_before = mock.feeds.get();

        let mut first_stall = None;
        for t in (110..=800u32).step_by(10) {
            a.checkin(t);
            b.checkin(t);
            if let Health::Stalled(set) = sup.poll(t) {
                first_stall.get_or_insert((t, set));
            }
        }
        // overdue once elapsed > 300, i.e. t = 410 (elapsed 310 at the 10-tick grid).
        let (t, set) = first_stall.expect("stall must be detected");
        assert_eq!(t, 410);
        assert_eq!(set.mask(), 1 << 2);
        assert_eq!(set.first(), Some(2));
        assert!(set.contains(2) && !set.contains(0));

        // Feeds only happened while healthy: t=110..=400 -> 30 polls.
        assert_eq!(mock.feeds.get(), feeds_before + 30);

        let rec = read_stall_record(&mock).expect("record present");
        assert_eq!(rec.mask, 1 << 2);
        assert_eq!(rec.at_ticks, 410);
        assert_eq!(rec.first_task(), Some(2));

        // Next boot after the hardware reset:
        let rep = boot_report(&mock, ResetReason::WatchdogTimeout);
        assert_eq!(rep.stall, Some(rec));
    }

    #[test]
    fn stale_scratch_is_ignored_for_non_watchdog_resets() {
        let mut mock = Mock::default();
        write_stall_record(&mut mock, 0b10, 5);
        assert!(boot_report(&mock, ResetReason::PowerOn).stall.is_none());
        assert!(boot_report(&mock, ResetReason::ForcedReset).stall.is_none());
        assert!(boot_report(&mock, ResetReason::WatchdogTimeout).stall.is_some());
        clear_stall_record(&mut mock);
        assert!(boot_report(&mock, ResetReason::WatchdogTimeout).stall.is_none());
    }

    #[test]
    fn record_is_not_rewritten_and_updates_when_mask_grows() {
        let table = TaskTable::<2>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(10, 0).unwrap();
        let b = table.register(50, 0).unwrap();
        a.checkin(0);
        b.checkin(0);
        assert_eq!(sup.poll(11), Health::Stalled(StalledSet(0b01)));
        assert_eq!(read_stall_record(&mock).unwrap().at_ticks, 11);
        assert_eq!(sup.poll(20), Health::Stalled(StalledSet(0b01)));
        assert_eq!(read_stall_record(&mock).unwrap().at_ticks, 11); // unchanged
        assert_eq!(sup.poll(51), Health::Stalled(StalledSet(0b11)));
        let r = read_stall_record(&mock).unwrap();
        assert_eq!((r.mask, r.at_ticks), (0b11, 51));
        assert_eq!(mock.feeds.get(), 0);
    }

    #[test]
    fn recovery_resumes_feeding_and_clears_record() {
        let table = TaskTable::<1>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(10, 0).unwrap();
        assert!(matches!(sup.poll(20), Health::Stalled(_)));
        assert!(read_stall_record(&mock).is_some());
        a.checkin(25);
        assert_eq!(sup.poll(26), Health::Healthy);
        assert!(read_stall_record(&mock).is_none());
        assert_eq!(mock.feeds.get(), 1);
    }

    #[test]
    fn previous_boot_record_survives_until_stall_cycle_completes() {
        let table = TaskTable::<1>::new();
        let mut mock = Mock::default();
        write_stall_record(&mut mock, 0b1, 99);
        let mut sup = Supervisor::new(&table, mock.clone());
        let _a = table.register(10, 0).unwrap();
        assert_eq!(sup.poll(1), Health::Healthy);
        // Boot code can still read the old record after the first healthy poll.
        assert!(read_stall_record(&mock).is_some());
    }

    #[test]
    fn unregistered_and_empty_table_never_time_out() {
        let table = TaskTable::<8>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        assert_eq!(table.registered(), 0);
        for t in [0u32, 1_000, 1_000_000, u32::MAX] {
            assert_eq!(sup.poll(t), Health::Healthy);
        }
        assert_eq!(mock.feeds.get(), 4);
        assert!(read_stall_record(&mock).is_none());
    }

    #[test]
    fn paused_task_does_not_trigger_and_resume_restarts_window() {
        let table = TaskTable::<2>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(100, 0).unwrap();
        let b = table.register(100, 0).unwrap();
        a.pause();
        assert!(!a.is_active());
        for t in (0..=10_000u32).step_by(50) {
            b.checkin(t);
            assert_eq!(sup.poll(t), Health::Healthy);
        }
        // Resuming must not instantly time out on the stale timestamp.
        a.resume(10_000);
        assert!(a.is_active());
        assert_eq!(sup.poll(10_100), Health::Healthy); // 100 elapsed: on time
        b.checkin(10_100);
        assert_eq!(sup.poll(10_101), Health::Stalled(StalledSet(0b01)));
    }

    #[test]
    fn dropped_handle_frees_slot_without_false_timeout() {
        let table = TaskTable::<1>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let a = table.register(10, 0).unwrap();
        assert_eq!(table.register(10, 0).err(), Some(RegisterError::Full));
        a.deregister();
        assert_eq!(table.registered(), 0);
        assert_eq!(sup.poll(1_000), Health::Healthy);
        let again = table.register(10, 1_000).unwrap();
        assert_eq!(again.id(), 0);
    }

    #[test]
    fn deadline_boundary_and_validation() {
        let table = TaskTable::<1>::new();
        let mut sup = Supervisor::new(&table, Mock::default());
        assert_eq!(table.register(0, 0).err(), Some(RegisterError::InvalidDeadline));
        assert_eq!(
            table.register(0x8000_0000, 0).err(),
            Some(RegisterError::InvalidDeadline)
        );
        let _a = table.register(100, 1_000).unwrap();
        assert_eq!(sup.poll(1_100), Health::Healthy); // exactly the deadline
        assert!(matches!(sup.poll(1_101), Health::Stalled(_)));
    }

    #[test]
    fn tick_wraparound_and_future_timestamps() {
        let table = TaskTable::<1>::new();
        let mut sup = Supervisor::new(&table, Mock::default());
        let a = table.register(100, u32::MAX - 20).unwrap();
        assert_eq!(sup.poll(30), Health::Healthy); // elapsed = 51 across the wrap
        a.checkin(30);
        assert_eq!(sup.poll(120), Health::Healthy);
        assert!(matches!(sup.poll(131), Health::Stalled(_)));
        // A task checking in just after the supervisor sampled `now`.
        a.checkin(500);
        assert_eq!(sup.poll(499), Health::Healthy);
    }

    struct Noop;
    impl Wake for Noop {
        fn wake(self: Arc<Self>) {}
    }

    struct MockTimer(Rc<Cell<u32>>);
    struct MockDelay {
        now: Rc<Cell<u32>>,
        target: u32,
    }
    impl Future for MockDelay {
        type Output = ();
        fn poll(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<()> {
            if (self.now.get().wrapping_sub(self.target) as i32) >= 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        }
    }
    impl AsyncTimer for MockTimer {
        type Delay = MockDelay;
        fn now_ticks(&self) -> u32 {
            self.0.get()
        }
        fn delay_ticks(&self, ticks: u32) -> MockDelay {
            MockDelay { now: self.0.clone(), target: self.0.get().wrapping_add(ticks) }
        }
    }

    #[test]
    fn async_loop_feeds_only_while_healthy() {
        let table = TaskTable::<2>::new();
        let mock = Mock::default();
        let mut sup = Supervisor::new(&table, mock.clone());
        let task = table.register(100, 0).unwrap();

        let clock = Rc::new(Cell::new(0u32));
        let timer = MockTimer(clock.clone());
        let waker = Waker::from(Arc::new(Noop));
        let mut cx = Context::from_waker(&waker);
        let mut fut = pin!(sup.run(&timer, 10));

        for i in 0..30u32 {
            clock.set(10 * i);
            if i < 10 {
                task.checkin(10 * i); // last check-in at t=90, then stalls
            }
            assert!(fut.as_mut().poll(&mut cx).is_pending());
        }
        // Polls at t=0..=190 are healthy (elapsed <= 100), t=200.. are stalled.
        assert_eq!(mock.feeds.get(), 20);
        let rec = read_stall_record(&mock).unwrap();
        assert_eq!((rec.mask, rec.at_ticks), (1, 200));
    }
}
