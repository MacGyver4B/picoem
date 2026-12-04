//! `EmulatorBuilder::peripheral_quantum`: the clocked bus peripherals
//! tick every N cycles with the accumulated count, while cores, PIO and
//! GPIO stay on `step_quantum`. Rates must not change; latency of a
//! peripheral event grows by at most N cycles.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const RESETS: u32 = 0x4002_0000;
const TICKS: u32 = 0x4010_8000;
const TICKS_TIMER0_CTRL: u32 = TICKS + 0x18;
const TICKS_TIMER0_CYCLES: u32 = TICKS + 0x1C;
const TIMER0: u32 = 0x400B_0000;
const ALARM0: u32 = TIMER0 + 0x10;
const TIMERAWL: u32 = TIMER0 + 0x28;
const INTR: u32 = TIMER0 + 0x3C;

/// Cores halted, all blocks out of reset, TIMER0 ticking at 1 MHz from
/// the 12 MHz clk_ref (system clock 150 MHz).
fn timer_emu(peripheral_quantum: u32) -> Emulator {
    let mut e = EmulatorBuilder::new(Config::default())
        .step_quantum(8)
        .peripheral_quantum(peripheral_quantum)
        .build()
        .unwrap();
    for c in 0..2 {
        e.core_mut(c).halt();
    }
    e.bus.write32(RESETS, 0, 0);
    e.bus.write32(TICKS_TIMER0_CYCLES, 12, 0);
    e.bus.write32(TICKS_TIMER0_CTRL, 1, 0);
    e
}

#[test]
fn timer_rate_is_unchanged() {
    let mut a = timer_emu(0);
    let mut b = timer_emu(64);
    for _ in 0..200 {
        a.run(6400).unwrap();
        b.run(6400).unwrap();
        // both at a multiple of 64 cycles: the batch is fully drained
        assert_eq!(a.cycles(), b.cycles());
        assert_eq!(a.bus.read32(TIMERAWL, 0), b.bus.read32(TIMERAWL, 0));
    }
    assert!(a.bus.read32(TIMERAWL, 0) >= 8000, "timer runs at ~1 MHz");
}

#[test]
fn alarm_latency_bounded_by_peripheral_quantum() {
    let fire_cycle = |pq: u32| {
        let mut e = timer_emu(pq);
        e.bus.write32(ALARM0, 50, 0); // 50 µs
        loop {
            e.run(8).unwrap();
            if e.bus.read32(INTR, 0) & 1 != 0 {
                return e.cycles();
            }
            assert!(e.cycles() < 1_000_000, "alarm never fired (pq {pq})");
        }
    };
    let exact = fire_cycle(0);
    let batched = fire_cycle(64);
    assert!(exact >= 50 * 150, "alarm at 50 µs, got cycle {exact}");
    assert!(
        batched >= exact && batched - exact <= 64,
        "batched alarm at {batched}, exact at {exact}"
    );
}

#[test]
fn default_and_small_values_tick_every_quantum() {
    // peripheral_quantum below step_quantum behaves like every quantum
    let mut a = timer_emu(0);
    let mut b = timer_emu(4);
    for _ in 0..50 {
        a.run(8).unwrap();
        b.run(8).unwrap();
        assert_eq!(a.bus.read32(TIMERAWL, 0), b.bus.read32(TIMERAWL, 0));
    }
}
