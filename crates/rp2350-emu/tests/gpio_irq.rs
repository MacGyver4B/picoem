//! GPIO interrupts (IO_BANK0 INTR/INTE/INTS → IO_IRQ_BANK0) through the
//! pico-sdk GPIO IRQ API, booted via the A4 bootrom.
//! `roms/rp2350/sdk_gpio_irq.bin` (source in `roms/rp2350/sdk_gpio_irq/`)
//! sleeps in WFI; the test drives GPIO 5 (edge callbacks) and GPIO 29
//! (one-shot level-high callback) from outside.

use std::sync::atomic::Ordering;

use rp2350_emu::{BOOTROM_A4, Config, Emulator, EmulatorBuilder};

const SCRATCH0: u32 = 0x400D_800C;

fn scratch(e: &mut Emulator, n: u32) -> u32 {
    e.bus.read32(SCRATCH0 + 4 * n, 0)
}

fn drive(e: &mut Emulator, pins: u32) {
    e.bus.gpio_external_mask = (1 << 5) | (1 << 29);
    e.bus.gpio_external_in.store(pins, Ordering::Relaxed);
    e.run(20_000).unwrap();
}

fn run(pad_model: bool) {
    let mut emu = EmulatorBuilder::new(Config::default())
        .pad_model(pad_model)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../roms/rp2350/sdk_gpio_irq.bin"),
        )
        .unwrap(),
    );
    emu.reset();
    while scratch(&mut emu, 0) != 0x1290_EAD1 {
        assert!(emu.cycles() < 20_000_000, "main() not reached");
        emu.run(256).unwrap();
    }
    drive(&mut emu, 0);
    let ctx = format!("pad model {pad_model}");
    assert_eq!(scratch(&mut emu, 1), 0, "{ctx}: no rise yet");
    for n in 1..=3 {
        drive(&mut emu, 1 << 5);
        assert_eq!(scratch(&mut emu, 1), n, "{ctx}: rises on GPIO 5");
        drive(&mut emu, 0);
        assert_eq!(scratch(&mut emu, 2), n, "{ctx}: falls on GPIO 5");
    }
    assert_eq!(scratch(&mut emu, 3), 0);
    drive(&mut emu, 1 << 29);
    drive(&mut emu, 0);
    drive(&mut emu, 1 << 29);
    assert_eq!(
        scratch(&mut emu, 3),
        1,
        "{ctx}: level high, disabled in the callback"
    );
    assert!(
        scratch(&mut emu, 4) >= 7,
        "{ctx}: WFI woke for each interrupt"
    );
}

#[test]
fn sdk_gpio_irq_callbacks() {
    run(false);
}

#[test]
fn sdk_gpio_irq_callbacks_with_pad_model() {
    run(true);
}
