//! Direct MMIO driver for the RP2350 hardware watchdog.
//!
//! Register offsets and bit positions were cross-checked against the
//! `rp235x-pac` 0.1.0 SVD-generated definitions:
//!
//! | Block      | Base          | Registers used                                   |
//! |------------|---------------|--------------------------------------------------|
//! | `WATCHDOG` | `0x400d_8000` | `CTRL` 0x00, `LOAD` 0x04, `REASON` 0x08, `SCRATCH0..7` 0x0c..0x28 |
//! | `TICKS`    | `0x4010_8000` | `WATCHDOG_CTRL` 0x30, `WATCHDOG_CYCLES` 0x34, `WATCHDOG_COUNT` 0x38 |
//! | `PSM`      | `0x4001_8000` | `WDSEL` 0x08                                     |
//!
//! Unlike the RP2040, the RP2350 watchdog has no `TICK` register of its own
//! (the tick generator lives in the `TICKS` block) and the counter decrements
//! by one per tick, so `LOAD` is a plain microsecond count (max `0xff_ffff`,
//! about 16.7 s with a 1 MHz tick).

use core::ptr::{read_volatile, write_volatile};

use crate::{ResetReason, ScratchIndex};

// ---------------------------------------------------------------------------
// Addresses and layout
// ---------------------------------------------------------------------------

/// Base address of the `WATCHDOG` peripheral.
pub const WATCHDOG_BASE: usize = 0x400d_8000;
/// Base address of the `TICKS` peripheral.
pub const TICKS_BASE: usize = 0x4010_8000;
/// Base address of the `PSM` (power-on state machine) peripheral.
pub const PSM_BASE: usize = 0x4001_8000;

/// Byte offset of `WATCHDOG.CTRL`.
pub const CTRL_OFFSET: usize = 0x00;
/// Byte offset of `WATCHDOG.LOAD`.
pub const LOAD_OFFSET: usize = 0x04;
/// Byte offset of `WATCHDOG.REASON`.
pub const REASON_OFFSET: usize = 0x08;
/// Byte offset of `WATCHDOG.SCRATCH0`; the others follow every 4 bytes.
pub const SCRATCH0_OFFSET: usize = 0x0c;

/// `CTRL.TIME` (bits 23:0, read-only): microseconds left before reset.
pub const CTRL_TIME_MASK: u32 = 0x00ff_ffff;
/// `CTRL.PAUSE_JTAG`: pause the counter while JTAG is active.
pub const CTRL_PAUSE_JTAG: u32 = 1 << 24;
/// `CTRL.PAUSE_DBG0`: pause the counter while processor 0 is in debug.
pub const CTRL_PAUSE_DBG0: u32 = 1 << 25;
/// `CTRL.PAUSE_DBG1`: pause the counter while processor 1 is in debug.
pub const CTRL_PAUSE_DBG1: u32 = 1 << 26;
/// `CTRL.ENABLE`: the watchdog counts down and resets the chip at zero.
pub const CTRL_ENABLE: u32 = 1 << 30;
/// `CTRL.TRIGGER`: write 1 to force an immediate watchdog reset.
pub const CTRL_TRIGGER: u32 = 1 << 31;

/// Largest value accepted by `LOAD` (24 bits).
pub const LOAD_MAX: u32 = 0x00ff_ffff;

/// `REASON.TIMER`: the last reset was a watchdog timeout.
pub const REASON_TIMER: u32 = 1 << 0;
/// `REASON.FORCE`: the last reset was forced through `CTRL.TRIGGER`.
pub const REASON_FORCE: u32 = 1 << 1;

/// Byte offset of `TICKS.WATCHDOG_CTRL`.
pub const TICKS_WATCHDOG_CTRL_OFFSET: usize = 0x30;
/// Byte offset of `TICKS.WATCHDOG_CYCLES`.
pub const TICKS_WATCHDOG_CYCLES_OFFSET: usize = 0x34;
/// Byte offset of `TICKS.WATCHDOG_COUNT`.
pub const TICKS_WATCHDOG_COUNT_OFFSET: usize = 0x38;
/// `TICKS.WATCHDOG_CTRL.ENABLE`.
pub const TICKS_ENABLE: u32 = 1 << 0;
/// `TICKS.WATCHDOG_CTRL.RUNNING` (read-only).
pub const TICKS_RUNNING: u32 = 1 << 1;
/// `TICKS.WATCHDOG_CYCLES` is a 9-bit field.
pub const TICKS_CYCLES_MAX: u16 = 0x1ff;

/// Byte offset of `PSM.WDSEL`.
pub const PSM_WDSEL_OFFSET: usize = 0x08;
/// `PSM.WDSEL` bit for the ROSC.
pub const PSM_WDSEL_ROSC: u32 = 1 << 2;
/// `PSM.WDSEL` bit for the XOSC.
pub const PSM_WDSEL_XOSC: u32 = 1 << 3;
/// All 25 defined `PSM.WDSEL` bits (`PROC_COLD` bit 0 … `PROC1` bit 24).
pub const PSM_WDSEL_ALL: u32 = (1 << 25) - 1;
/// Every `PSM.WDSEL` bit except the two oscillators.
pub const PSM_WDSEL_ALL_BUT_OSC: u32 = PSM_WDSEL_ALL & !(PSM_WDSEL_ROSC | PSM_WDSEL_XOSC);

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// Parameters for [`Watchdog::start`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatchdogConfig {
    /// Timeout in microseconds, `1..=`[`LOAD_MAX`].
    pub timeout_us: u32,
    /// Reference-clock cycles per 1 µs watchdog tick, `1..=511`.
    /// Use the `clk_ref` frequency in MHz (e.g. `12` for a 12 MHz crystal).
    pub tick_cycles: u16,
    /// Freeze the counter while a debugger halts the cores or JTAG is active.
    pub pause_in_debug: bool,
}

/// Invalid [`WatchdogConfig`] value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigError {
    /// `timeout_us` is 0 or larger than [`LOAD_MAX`].
    TimeoutOutOfRange,
    /// `tick_cycles` is 0 or larger than 511.
    TickCyclesOutOfRange,
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// Handle to the RP2350 hardware watchdog.
///
/// This is a zero-allocation wrapper around three raw register blocks. Methods
/// take `&self`/`&mut self` but the hardware is a global resource: create at
/// most one instance per chip.
///
/// **Warning:** [`Watchdog::feed`] reloads the counter unconditionally. Do not
/// call it directly from timer interrupts; let
/// [`Supervisor::poll`](crate::supervisor::Supervisor::poll) decide.
pub struct Watchdog {
    wd: *mut u32,
    ticks: *mut u32,
    psm: *mut u32,
    timeout_us: u32,
}

// SAFETY: the struct only holds MMIO pointers; moving it between harts/threads
// does not invalidate them. Exclusive use is the caller's responsibility
// (see the `unsafe` constructors).
unsafe impl Send for Watchdog {}

impl Watchdog {
    /// Creates a handle on the real RP2350 register blocks.
    ///
    /// # Safety
    ///
    /// Must run on an RP2350, and the caller must guarantee that nothing else
    /// (another `Watchdog`, a HAL, the PAC) concurrently drives the `WATCHDOG`
    /// block, `TICKS.WATCHDOG_*` or `PSM.WDSEL`.
    pub unsafe fn steal() -> Self {
        // SAFETY: forwarded to the caller.
        unsafe {
            Self::new_at(
                WATCHDOG_BASE as *mut u32,
                TICKS_BASE as *mut u32,
                PSM_BASE as *mut u32,
            )
        }
    }

    /// Creates a handle on arbitrary register blocks (used for host tests).
    ///
    /// # Safety
    ///
    /// Each pointer must be valid for volatile 32-bit reads and writes over the
    /// whole block (`wd`: 11 words, `ticks`: 15 words, `psm`: 3 words), and
    /// must not be used concurrently by anything else.
    pub unsafe fn new_at(wd: *mut u32, ticks: *mut u32, psm: *mut u32) -> Self {
        Self { wd, ticks, psm, timeout_us: 0 }
    }

    #[inline(always)]
    fn rd(base: *mut u32, byte_off: usize) -> u32 {
        // SAFETY: `base` is valid for the block by the constructor contract and
        // every offset used in this module lies inside the block.
        unsafe { read_volatile(base.add(byte_off / 4)) }
    }

    #[inline(always)]
    fn wr(base: *mut u32, byte_off: usize, val: u32) {
        // SAFETY: see `rd`.
        unsafe { write_volatile(base.add(byte_off / 4), val) }
    }

    /// Configures the tick generator and starts the watchdog.
    ///
    /// Sequence: tick generator on → counter disabled with pause bits set →
    /// `LOAD` → `ENABLE`. The reset-select mask in `PSM.WDSEL` is left
    /// untouched; see [`Watchdog::set_reset_select`].
    pub fn start(&mut self, cfg: &WatchdogConfig) -> Result<(), ConfigError> {
        if cfg.timeout_us == 0 || cfg.timeout_us > LOAD_MAX {
            return Err(ConfigError::TimeoutOutOfRange);
        }
        if cfg.tick_cycles == 0 || cfg.tick_cycles > TICKS_CYCLES_MAX {
            return Err(ConfigError::TickCyclesOutOfRange);
        }
        let pause = if cfg.pause_in_debug {
            CTRL_PAUSE_JTAG | CTRL_PAUSE_DBG0 | CTRL_PAUSE_DBG1
        } else {
            0
        };
        Self::wr(self.ticks, TICKS_WATCHDOG_CTRL_OFFSET, 0);
        Self::wr(self.ticks, TICKS_WATCHDOG_CYCLES_OFFSET, cfg.tick_cycles as u32);
        Self::wr(self.ticks, TICKS_WATCHDOG_CTRL_OFFSET, TICKS_ENABLE);

        Self::wr(self.wd, CTRL_OFFSET, pause);
        Self::wr(self.wd, LOAD_OFFSET, cfg.timeout_us);
        Self::wr(self.wd, CTRL_OFFSET, pause | CTRL_ENABLE);
        self.timeout_us = cfg.timeout_us;
        Ok(())
    }

    /// Reloads the counter with the configured timeout.
    ///
    /// Does nothing before [`Watchdog::start`] succeeded. This is the raw
    /// hardware feed; see the type-level warning.
    #[inline]
    pub fn feed(&mut self) {
        if self.timeout_us != 0 {
            Self::wr(self.wd, LOAD_OFFSET, self.timeout_us);
        }
    }

    /// Returns `true` if `CTRL.ENABLE` is set.
    pub fn is_enabled(&self) -> bool {
        Self::rd(self.wd, CTRL_OFFSET) & CTRL_ENABLE != 0
    }

    /// Returns the microseconds left before the watchdog fires (`CTRL.TIME`).
    pub fn remaining_us(&self) -> u32 {
        Self::rd(self.wd, CTRL_OFFSET) & CTRL_TIME_MASK
    }

    /// Returns the configured timeout in microseconds (0 before `start`).
    pub fn timeout_us(&self) -> u32 {
        self.timeout_us
    }

    /// Reads the raw `REASON` register.
    pub fn raw_reason(&self) -> u32 {
        Self::rd(self.wd, REASON_OFFSET)
    }

    /// Decodes why the chip was last reset.
    pub fn reset_reason(&self) -> ResetReason {
        ResetReason::from_reason_bits(self.raw_reason())
    }

    /// Selects which subsystems a watchdog reset affects (`PSM.WDSEL`).
    ///
    /// Bits outside [`PSM_WDSEL_ALL`] are masked off. Use
    /// [`PSM_WDSEL_ALL_BUT_OSC`] to reset everything while keeping the
    /// oscillators running, or [`PSM_WDSEL_ALL`] for a full reset.
    pub fn set_reset_select(&mut self, mask: u32) {
        Self::wr(self.psm, PSM_WDSEL_OFFSET, mask & PSM_WDSEL_ALL);
    }

    /// Reads back `PSM.WDSEL`.
    pub fn reset_select(&self) -> u32 {
        Self::rd(self.psm, PSM_WDSEL_OFFSET)
    }

    /// Reads a scratch register. Contents survive watchdog resets.
    pub fn read_scratch(&self, idx: ScratchIndex) -> u32 {
        Self::rd(self.wd, SCRATCH0_OFFSET + 4 * idx.get())
    }

    /// Writes a scratch register. Contents survive watchdog resets.
    pub fn write_scratch(&mut self, idx: ScratchIndex, val: u32) {
        Self::wr(self.wd, SCRATCH0_OFFSET + 4 * idx.get(), val);
    }

    /// Forces an immediate watchdog reset (`CTRL.TRIGGER`); the next boot
    /// reports [`ResetReason::ForcedReset`]. Never returns.
    pub fn trigger_reset(&mut self) -> ! {
        let cur = Self::rd(self.wd, CTRL_OFFSET) & !CTRL_TIME_MASK;
        Self::wr(self.wd, CTRL_OFFSET, cur | CTRL_TRIGGER);
        loop {
            core::hint::spin_loop();
        }
    }
}

impl crate::supervisor::WatchdogBackend for Watchdog {
    #[inline]
    fn feed(&mut self) {
        Watchdog::feed(self)
    }
    fn read_scratch(&self, idx: ScratchIndex) -> u32 {
        Watchdog::read_scratch(self, idx)
    }
    fn write_scratch(&mut self, idx: ScratchIndex, val: u32) {
        Watchdog::write_scratch(self, idx, val)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake {
        wd: [u32; 11],
        ticks: [u32; 15],
        psm: [u32; 4],
    }

    fn fake() -> Fake {
        Fake { wd: [0; 11], ticks: [0; 15], psm: [0; 4] }
    }

    fn hw(f: &mut Fake) -> Watchdog {
        // SAFETY: the arrays are large enough and exclusively borrowed.
        unsafe { Watchdog::new_at(f.wd.as_mut_ptr(), f.ticks.as_mut_ptr(), f.psm.as_mut_ptr()) }
    }

    #[test]
    fn register_layout_matches_pac() {
        assert_eq!(SCRATCH0_OFFSET + 4 * 7, 0x28);
        assert_eq!(CTRL_ENABLE, 0x4000_0000);
        assert_eq!(CTRL_TRIGGER, 0x8000_0000);
        assert_eq!(PSM_WDSEL_ALL, 0x01ff_ffff);
    }

    #[test]
    fn reset_reason_decoding() {
        let mut f = fake();
        let w = hw(&mut f);
        assert_eq!(w.reset_reason(), ResetReason::PowerOn);
        drop(w);
        f.wd[2] = REASON_TIMER;
        assert_eq!(hw(&mut f).reset_reason(), ResetReason::WatchdogTimeout);
        f.wd[2] = REASON_FORCE;
        assert_eq!(hw(&mut f).reset_reason(), ResetReason::ForcedReset);
        f.wd[2] = REASON_FORCE | REASON_TIMER;
        assert_eq!(hw(&mut f).reset_reason(), ResetReason::WatchdogTimeout);
    }

    #[test]
    fn scratch_roundtrip_all_eight() {
        let mut f = fake();
        let mut w = hw(&mut f);
        for i in 0..ScratchIndex::COUNT {
            let idx = ScratchIndex::new(i).unwrap();
            w.write_scratch(idx, 0xA5A5_0000 | i as u32);
        }
        for i in 0..ScratchIndex::COUNT {
            let idx = ScratchIndex::new(i).unwrap();
            assert_eq!(w.read_scratch(idx), 0xA5A5_0000 | i as u32);
        }
        assert!(ScratchIndex::new(8).is_none());
        drop(w);
        assert_eq!(f.wd[3], 0xA5A5_0000);
        assert_eq!(f.wd[10], 0xA5A5_0007);
    }

    #[test]
    fn start_programs_registers_and_feed_reloads() {
        let mut f = fake();
        let mut w = hw(&mut f);
        w.feed(); // before start: no effect
        let cfg = WatchdogConfig { timeout_us: 500_000, tick_cycles: 12, pause_in_debug: true };
        w.start(&cfg).unwrap();
        assert!(w.is_enabled());
        assert_eq!(w.timeout_us(), 500_000);
        w.write_scratch(ScratchIndex::S0, 1);
        drop(w);
        assert_eq!(f.ticks[0x34 / 4], 12);
        assert_eq!(f.ticks[0x30 / 4], TICKS_ENABLE);
        assert_eq!(f.wd[1], 500_000);
        assert_eq!(
            f.wd[0],
            CTRL_ENABLE | CTRL_PAUSE_JTAG | CTRL_PAUSE_DBG0 | CTRL_PAUSE_DBG1
        );
        f.wd[1] = 7;
        hw_with_timeout(&mut f, 500_000).feed();
        assert_eq!(f.wd[1], 500_000);
    }

    fn hw_with_timeout(f: &mut Fake, t: u32) -> Watchdog {
        let mut w = hw(f);
        w.timeout_us = t;
        w
    }

    #[test]
    fn invalid_config_rejected() {
        let mut f = fake();
        let mut w = hw(&mut f);
        let ok = WatchdogConfig { timeout_us: 1000, tick_cycles: 12, pause_in_debug: false };
        assert_eq!(
            w.start(&WatchdogConfig { timeout_us: 0, ..ok }),
            Err(ConfigError::TimeoutOutOfRange)
        );
        assert_eq!(
            w.start(&WatchdogConfig { timeout_us: LOAD_MAX + 1, ..ok }),
            Err(ConfigError::TimeoutOutOfRange)
        );
        assert_eq!(
            w.start(&WatchdogConfig { tick_cycles: 0, ..ok }),
            Err(ConfigError::TickCyclesOutOfRange)
        );
        assert_eq!(
            w.start(&WatchdogConfig { tick_cycles: 512, ..ok }),
            Err(ConfigError::TickCyclesOutOfRange)
        );
        assert!(!w.is_enabled());
    }

    #[test]
    fn reset_select_is_masked() {
        let mut f = fake();
        let mut w = hw(&mut f);
        w.set_reset_select(u32::MAX);
        assert_eq!(w.reset_select(), PSM_WDSEL_ALL);
        w.set_reset_select(PSM_WDSEL_ALL_BUT_OSC);
        assert_eq!(w.reset_select() & (PSM_WDSEL_ROSC | PSM_WDSEL_XOSC), 0);
    }
}
