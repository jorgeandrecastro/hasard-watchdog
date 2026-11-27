//! # hazard3-watchdog
//!
//! A `#![no_std]`, allocation-free watchdog toolkit for the RP2350 running on
//! its Hazard3 RISC-V cores.
//!
//! The crate has two deliberately separate layers:
//!
//! * [`hal`] – a thin volatile-MMIO driver for the RP2350 `WATCHDOG` block
//!   (plus the `TICKS` watchdog tick generator and the `PSM` reset-select
//!   register it depends on).
//! * [`supervisor`] – a hardware-independent *task lease* monitor. Each task
//!   registers a deadline and must check in before it expires. The hardware
//!   watchdog is reloaded **only** when every active task is healthy.
//!
//! The two layers meet at the [`supervisor::WatchdogBackend`] trait, which is
//! implemented by [`hal::Watchdog`] and by mocks in the unit tests.
//!
//! ## Feeding policy
//!
//! There is intentionally no "feed unconditionally" path in the supervisor.
//! The only place the hardware is reloaded is [`supervisor::Supervisor::poll`]
//! (or the async loop built on it), and only when no active task is overdue.
//! A stalled task therefore lets the hardware watchdog expire, after its ID
//! has been written to the `SCRATCH` registers for post-mortem inspection.
//!
//! ## Reset diagnostics
//!
//! At boot, call [`hal::Watchdog::reset_reason`] and
//! [`supervisor::boot_report`] to learn *why* the chip restarted and, after a
//! watchdog timeout, which task(s) were stalled.
#![no_std]
#![deny(missing_docs)]
#![deny(unsafe_op_in_unsafe_fn)]

#[cfg(test)]
extern crate std;

pub mod hal;
pub mod supervisor;

pub use hal::{ConfigError, Watchdog, WatchdogConfig};
pub use supervisor::{
    boot_report, clear_stall_record, read_stall_record, AsyncTimer, BootReport, Health,
    RegisterError, StallRecord, StalledSet, Supervisor, TaskHandle, TaskTable, WatchdogBackend,
};

/// Why the chip was last reset, decoded from the watchdog `REASON` register.
///
/// Note that the RP2350 only latches two causes in `REASON`. Any reset that
/// sets neither bit (power-on, `RUN` pin, brown-out, debugger warm reset, …)
/// is reported as [`ResetReason::PowerOn`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetReason {
    /// Neither watchdog bit is set: power-on or any other non-watchdog reset.
    PowerOn,
    /// The watchdog counter reached zero (`REASON.TIMER`).
    WatchdogTimeout,
    /// Software forced the reset via `CTRL.TRIGGER` (`REASON.FORCE`).
    ForcedReset,
}

impl ResetReason {
    /// Decodes a raw `WATCHDOG.REASON` value.
    ///
    /// If both bits are set the timeout takes precedence, because it is the
    /// more severe condition.
    pub const fn from_reason_bits(bits: u32) -> Self {
        if bits & hal::REASON_TIMER != 0 {
            ResetReason::WatchdogTimeout
        } else if bits & hal::REASON_FORCE != 0 {
            ResetReason::ForcedReset
        } else {
            ResetReason::PowerOn
        }
    }
}

/// Index of one of the eight `WATCHDOG.SCRATCH` registers.
///
/// The index is valid by construction, so scratch accessors are infallible.
///
/// **Bootrom note:** the RP2350 bootrom uses `SCRATCH4..=SCRATCH7` for its
/// watchdog-reboot protocol. Application data belongs in `SCRATCH0..=SCRATCH3`;
/// this crate's diagnostics use only `SCRATCH0..=SCRATCH2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScratchIndex(u8);

impl ScratchIndex {
    /// Number of scratch registers in the watchdog block.
    pub const COUNT: usize = 8;
    /// `SCRATCH0`.
    pub const S0: Self = Self(0);
    /// `SCRATCH1`.
    pub const S1: Self = Self(1);
    /// `SCRATCH2`.
    pub const S2: Self = Self(2);
    /// `SCRATCH3`.
    pub const S3: Self = Self(3);
    /// `SCRATCH4` (used by the bootrom).
    pub const S4: Self = Self(4);
    /// `SCRATCH5` (used by the bootrom).
    pub const S5: Self = Self(5);
    /// `SCRATCH6` (used by the bootrom).
    pub const S6: Self = Self(6);
    /// `SCRATCH7` (used by the bootrom).
    pub const S7: Self = Self(7);

    /// Creates an index, returning `None` if `i >= 8`.
    pub const fn new(i: usize) -> Option<Self> {
        if i < Self::COUNT {
            Some(Self(i as u8))
        } else {
            None
        }
    }

    /// Returns the numeric index (`0..=7`).
    pub const fn get(self) -> usize {
        self.0 as usize
    }
}
