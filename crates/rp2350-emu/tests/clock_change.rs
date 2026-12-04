//! Runtime clock changes through the pico-sdk, booted via the A4 bootrom.
//! `roms/rp2350/sdk_clock.bin` (source in `roms/rp2350/sdk_clock/`) runs
//! three phases — 150 MHz after boot, `set_sys_clock_khz(48000)`, then
//! `set_sys_clock_khz(133000)` — and in each reports `clock_get_hz`, the
//! FC0 frequency counter and the TIMER0 delta across `busy_wait_us(1000)`
//! through the watchdog scratch registers, then `sleep_us(100)`.
//!
//! What has to be right (December 2026):
//! - TICKS count clk_ref (12 MHz), so TIMER0 is 1 MHz at every sys_clk
//! - CLOCKS: aux/ref dividers stored, FC0 measures the selected source
//! - FPU: `vpush {d8}` / `vpop {d8}` (coprocessor 11) in the alarm ISR
//! - `ldmia.w sp!, {.., pc}` returning from the ISR unstacks from the
//!   written-back SP
//! - WFE wakes on the alarm IRQ (`sleep_us`)

use rp2350_emu::{BOOTROM_A4, Config, Emulator, EmulatorBuilder};

const WATCHDOG_SCRATCH0: u32 = 0x400D_800C;

fn scratch(emu: &mut Emulator, n: u32) -> u32 {
    emu.bus.read32(WATCHDOG_SCRATCH0 + 4 * n, 0)
}

#[test]
fn sdk_clock_changes_keep_timer_at_1mhz() {
    let fw = std::fs::read(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../roms/rp2350/sdk_clock.bin"),
    )
    .unwrap();
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(8)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(&fw);
    emu.reset();

    let expect_hz = [150_000_000u32, 48_000_000, 133_000_000];
    let mut last = 0;
    let mut start = 0u64;
    let mut done = 0;
    while emu.cycles() < 2_000_000 && done < 3 {
        emu.run(8).unwrap();
        let p = scratch(&mut emu, 0);
        if p == last {
            continue;
        }
        last = p;
        let n = (p & 0x7F) as usize;
        assert!((1..=3).contains(&n), "phase {p:#x}");
        let hz = expect_hz[n - 1];
        if p & 0x80 == 0 {
            start = emu.cycles();
            assert_eq!(scratch(&mut emu, 7), 0, "set_sys_clock_khz failed");
            assert_eq!(scratch(&mut emu, 1), hz, "phase {n}: clock_get_hz");
            assert_eq!(scratch(&mut emu, 2), hz / 1000, "phase {n}: FC0 kHz");
            assert_eq!(emu.bus.sys_clk_hz(), hz, "phase {n}: emulator sys_clk");
        } else {
            let us = scratch(&mut emu, 4).wrapping_sub(scratch(&mut emu, 3));
            assert!((1000..=1002).contains(&us), "phase {n}: TIMER0 {us} µs");
            // cycles from the phase marker to the done marker cover the
            // busy wait plus a few register writes
            let emu_us = (emu.cycles() - start) as f64 * 1e6 / hz as f64;
            assert!(
                (999.0..1010.0).contains(&emu_us),
                "phase {n}: {emu_us:.1} µs of emulated time for 1000 µs"
            );
            done += 1;
        }
    }
    assert_eq!(
        done,
        3,
        "stopped at phase {last:#x}, pc {:08x}",
        emu.core(0).regs.pc()
    );
}
