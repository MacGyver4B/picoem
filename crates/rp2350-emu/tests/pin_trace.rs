//! Pin capture (logic analyser) with a pico-sdk image booted via the A4
//! bootrom. `roms/rp2350/sdk_pins.bin` (source in `roms/rp2350/sdk_pins/`):
//! PIO0 SM1 drives a 4-cycle-high / 4-cycle-low square wave on GPIO 2,
//! the CPU toggles GPIO 3 through SIO six times, the test drives GPIO 4.
//! Quanta are 64 cycles, so the PIO edges must come at PIO-cycle
//! resolution; and capturing must not change the run.

use std::sync::atomic::Ordering;

use rp2350_emu::debug::{PinCause, PinChange};
use rp2350_emu::{BOOTROM_A4, Config, Emulator, EmulatorBuilder};

const SCRATCH0: u32 = 0x400D_800C;
const MASK: u64 = (1 << 2) | (1 << 3) | (1 << 4);

/// Boot, optionally trace, run the scenario; returns the emulator and
/// the cycle at which GPIO 4 was driven high.
fn scenario(pad_model: bool, trace: bool) -> (Emulator, u64) {
    let mut emu = EmulatorBuilder::new(Config::default())
        .pad_model(pad_model)
        .step_quantum(64)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../roms/rp2350/sdk_pins.bin"),
        )
        .unwrap(),
    );
    emu.reset();
    emu.bus.gpio_external_mask = 1 << 4;
    while emu.bus.read32(SCRATCH0, 0) != 1 {
        assert!(emu.cycles() < 30_000_000, "PIO not started");
        emu.run(256).unwrap();
    }
    if trace {
        emu.debug_pin_trace(MASK);
    }
    emu.run(2_000).unwrap();
    let ext_at = emu.cycles();
    emu.bus.gpio_external_in.store(1 << 4, Ordering::Relaxed);
    emu.run(2_000).unwrap();
    emu.bus.gpio_external_in.store(0, Ordering::Relaxed);
    while emu.bus.read32(SCRATCH0, 0) != 2 {
        assert!(emu.cycles() < 40_000_000, "SIO part not done");
        emu.run(256).unwrap();
    }
    emu.run(1_000).unwrap();
    (emu, ext_at)
}

fn fingerprint(emu: &mut Emulator) -> Vec<u64> {
    let mut v = vec![emu.cycles(), emu.gpio_read_all()];
    let mut ctx = emu.debug_ctx();
    for c in 0..2 {
        v.push(ctx.core_cycles(c));
        for r in 0..16 {
            v.push(ctx.reg(c, r) as u64);
        }
    }
    for a in (0x2000_0000u32..0x2000_2000).step_by(4) {
        v.push(ctx.read32(0, a).unwrap() as u64);
    }
    v
}

fn check(pad_model: bool) {
    let ctx = format!("pad model {pad_model}");
    let (mut emu, ext_at) = scenario(pad_model, true);
    let changes: Vec<PinChange> = emu.debug_take_pin_changes();
    let of = |pin: u32| -> Vec<&PinChange> {
        changes
            .iter()
            .filter(|c| c.pins & (1 << pin) != 0)
            .collect()
    };

    // PIO square wave: every edge from PIO0 SM1, exactly 4 cycles apart
    let pio = of(2);
    assert!(pio.len() > 100, "{ctx}: {} PIO edges", pio.len());
    for c in &pio {
        assert_eq!(c.cause, PinCause::Pio { block: 0, sm: 1 }, "{ctx}: {c:?}");
        assert_eq!(c.after & (1 << 2) != 0, c.before & (1 << 2) == 0);
    }
    for w in pio.windows(2) {
        assert_eq!(w[1].cycle - w[0].cycle, 4, "{ctx}: PIO edge spacing");
    }
    // edges fall inside 64-cycle quanta, not only on their boundaries
    assert!(pio.iter().any(|c| c.cycle % 64 != 0), "{ctx}");

    // SIO: six toggles of GPIO 3
    let sio = of(3);
    assert_eq!(sio.len(), 6, "{ctx}: {sio:?}");
    assert!(
        sio.iter().all(|c| c.cause == PinCause::Sio),
        "{ctx}: {sio:?}"
    );

    // external: high at the cycle the test set it, then low again
    let ext = of(4);
    assert_eq!(ext.len(), 2, "{ctx}: {ext:?}");
    assert!(ext.iter().all(|c| c.cause == PinCause::External));
    assert_eq!(ext[0].cycle, ext_at, "{ctx}");
    assert!(ext[0].after & (1 << 4) != 0 && ext[1].after & (1 << 4) == 0);

    // cycles are non-decreasing across all causes
    assert!(
        changes.windows(2).all(|w| w[0].cycle <= w[1].cycle),
        "{ctx}"
    );

    // capturing changes nothing
    let (mut plain, _) = scenario(pad_model, false);
    assert_eq!(
        fingerprint(&mut emu),
        fingerprint(&mut plain),
        "{ctx}: trace changed the run"
    );
}

#[test]
fn pin_trace_pio_sio_external() {
    check(false);
}

#[test]
fn pin_trace_with_pad_model() {
    check(true);
}
