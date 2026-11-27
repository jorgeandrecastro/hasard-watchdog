# hazard3-watchdog

A `#![no_std]`, allocation-free watchdog toolkit for the **RP2350** running on its
**Hazard3 RISC-V** cores (`riscv32imac-unknown-none-elf`).

Licensed under **MIT OR Apache-2.0**.

## Architecture

```
 tasks / ISRs                supervisor (hardware independent)            hal (RP2350 MMIO)
┌────────────┐  checkin()  ┌───────────────────────────────┐  feed()   ┌──────────────────┐
│ TaskHandle ├────────────►│ TaskTable<N>  ──►  Supervisor ├──────────►│ Watchdog         │
└────────────┘  (atomic)   │ poll(now) / run(timer, period)│ scratch   │ CTRL LOAD REASON │
                           └───────────────────────────────┘ r/w       │ SCRATCH0..7      │
                                   WatchdogBackend trait ◄────────────┤ TICKS, PSM.WDSEL │
                                                                      └──────────────────┘
```

* **`hal`** – volatile register access only. Offsets/bitfields were checked
  against `rp235x-pac` 0.1.0: `WATCHDOG` @ `0x400d_8000` (`CTRL` 0x00, `LOAD` 0x04,
  `REASON` 0x08, `SCRATCH0..7` 0x0c–0x28), `TICKS.WATCHDOG_*` @ `0x4010_8000 + 0x30`
  and `PSM.WDSEL` @ `0x4001_8000 + 0x08`. On RP2350 the watchdog has no `TICK`
  register of its own and no ÷2 quirk: `LOAD` is plain microseconds (max `0xff_ffff`,
  ≈16.7 s at a 1 µs tick).
* **`supervisor`** – up to `N` (1..=32) leased tasks. Each calls
  `TaskHandle::checkin(now)` within its deadline. `Supervisor::poll(now)` (sync) or
  `Supervisor::run(&timer, period)` (async) evaluates them.
* The only coupling is the three-method `WatchdogBackend` trait, so the supervisor
  logic is unit-tested on the host with a mock.

## Safety and policy guarantees

* **Conditional feeding only.** The hardware `LOAD` is reloaded exclusively inside
  `poll`, and only when no *active* task is overdue. The supervisor has no
  unconditional feed path. Do not call `hal::Watchdog::feed` yourself from a timer ISR.
* **Stall diagnostics.** On a stall the supervisor writes the stalled-task bitmask
  (`SCRATCH1`), detection time (`SCRATCH2`) and a commit marker (`SCRATCH0`, written
  last) *before* the hardware expires. If tasks recover, the record is cleared.
* **No false timeouts.** Free slots and paused tasks are ignored; `resume(now)`
  starts a fresh window; check-ins that appear "from the future" (race with the
  sampling of `now`) and `u32` tick wrap-around are handled.
* **Deterministic.** Fixed-size state, no heap, `checkin` is a single atomic store,
  `poll` is `O(N)` atomic loads. Registration/resume use a short `critical-section`.
* **Empty or all-paused table counts as healthy** and keeps the watchdog fed; it only
  proves that `poll` itself is still being scheduled.
* **Timing budget:** choose `hardware_timeout > max_deadline + poll_period`, otherwise
  the chip may reset before the stall is recorded.
* **Scratch registers:** the RP2350 bootrom uses `SCRATCH4..7` for its reboot
  protocol. This crate uses only `SCRATCH0..2`; keep your own data in `SCRATCH3`.
* `critical-section` needs an implementation in your final binary. The RP2350 has
  two harts, so use a multicore-safe one (e.g. the spinlock-based implementation in
  `rp235x-hal`), not `critical-section-single-hart`.
* `PSM.WDSEL` is **not** modified by `start`. If you need to choose which blocks a
  watchdog reset hits, call `Watchdog::set_reset_select` (see `PSM_WDSEL_*`).

## Usage

```rust,ignore
use hazard3_watchdog::{boot_report, ResetReason, Supervisor, TaskTable, Watchdog, WatchdogConfig};

static TASKS: TaskTable<4> = TaskTable::new();

fn main() -> ! {
    // SAFETY: we are the only user of the watchdog, TICKS.WATCHDOG and PSM.WDSEL.
    let mut wd = unsafe { Watchdog::steal() };

    // 1. Diagnose the previous reset.
    let report = boot_report(&wd, wd.reset_reason());
    match (report.reason, report.stall) {
        (ResetReason::WatchdogTimeout, Some(s)) => { /* log s.first_task(), s.mask */ }
        (ResetReason::WatchdogTimeout, None)    => { /* timeout, supervisor itself stalled */ }
        (ResetReason::ForcedReset, _) | (ResetReason::PowerOn, _) => {}
    }
    hazard3_watchdog::clear_stall_record(&mut wd);

    // 2. Start the hardware: 1 s timeout, 12 MHz clk_ref -> 12 cycles per µs tick.
    wd.start(&WatchdogConfig { timeout_us: 1_000_000, tick_cycles: 12, pause_in_debug: true }).unwrap();

    // 3. Register tasks (deadline in your tick unit, here µs) and hand out handles.
    let now = timer_now_us();
    let sensor = TASKS.register(200_000, now).unwrap();   // id 0
    let comms  = TASKS.register(500_000, now).unwrap();   // id 1
    // move `sensor` / `comms` into their tasks; each calls `.checkin(timer_now_us())`.

    // 4a. Synchronous supervision from a low-priority loop (poll period 100 ms):
    let mut sup = Supervisor::new(&TASKS, wd);
    loop {
        sup.poll(timer_now_us());
        wait_100ms();
    }

    // 4b. ...or async: implement `AsyncTimer` for your executor's timer
    //     (e.g. a hazard3-executor timer) and spawn `sup.run(&timer, 100_000)`.
}
```

`timer_now_us()` is typically the low word of the RP2350 1 MHz `TIMER0` counter.

## Testing

```sh
cargo test --lib                                     # host tests with mock backend
cargo build --release --target riscv32imac-unknown-none-elf   # firmware target
```

Host tests cover: healthy multi-task feeding, single-task stall (feed withheld,
ID recorded and recovered via `boot_report`), unregistered/paused tasks, resume,
deadline boundaries, tick wrap-around, the async loop, and the HAL register
sequences against a fake register file.

## Status / limitations

* The `hal` module has been validated against the PAC definitions and a fake register
  file, but not yet on physical RP2350 silicon.
* No `hazard3-executor` dependency is taken; async integration goes through the small
  `AsyncTimer` trait so any executor or hand-written timer future works.

## License

Dual-licensed under either of [Apache License 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
