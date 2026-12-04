//! Flash boot through the real RP2350 A4 bootrom, without any shortcut:
//! no SP/PC/VTOR/FAULTMASK set by hand. `roms/rp2350/sdk_boot.bin` is a
//! plain pico-sdk 2.1.1 image (source in `roms/rp2350/sdk_boot/`) whose
//! picobin block loop closes beyond the first 16 KB of flash.
//!
//! What had to be right for this to pass (December 2026):
//! - TRNG: `TRNG_SW_RESET` reads back 0, `RNG_ISR.EHR_VALID` after a
//!   collection (bootrom step 3/5 RCP checks on its TRNG→SHA loop)
//! - RCP: one sequence counter per core, hardened booleans
//!   (`0xA500A500`/`0x00C300C3`), the full assertion set
//! - XIP: `0x14..`/`0x1C..` reach flash through the low 24 bits; XIP SRAM
//!   at `0x13FF_C000`
//!
//! Also: the XIP window reads and the TT-family decode, at bus level.

use rp2350_emu::{Config, Emulator, EmulatorBuilder, Package, BOOTROM_A4};

const WATCHDOG_SCRATCH0: u32 = 0x400D_800C;
const SDK_BOOT_MAGIC: u32 = 0x600D_B007;

fn rom(name: &str) -> Vec<u8> {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../roms/rp2350")
        .join(name);
    std::fs::read(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

fn booted_emulator(package: Package) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .package(package)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(&rom("sdk_boot.bin"));
    emu.reset();
    emu
}

fn scratch(emu: &mut Emulator, n: u32) -> u32 {
    emu.bus.read32(WATCHDOG_SCRATCH0 + 4 * n, 0)
}

/// Runs until main() has written its report, checking on the way that
/// the bootrom hands over the way silicon does.
fn boot_to_main(emu: &mut Emulator) {
    let mut handed_over = false;
    let limit = 40_000_000u64;
    while emu.cycles() < limit {
        emu.run(64).unwrap();
        let c = emu.core(0);
        assert_ne!(
            c.regs.ipsr(),
            2,
            "NMI (RCP assertion) at {:#010x}",
            c.regs.pc()
        );
        assert_ne!(c.regs.ipsr(), 3, "HardFault at {:#010x}", c.regs.pc());
        if !handed_over && (0x1000_0000..0x1100_0000).contains(&c.regs.pc()) {
            handed_over = true;
            // the bootrom's launch: VTOR on the image, exceptions open
            assert_eq!(c.ppb.vtor, 0x1000_0000, "VTOR at handover");
            assert_eq!(c.regs.faultmask, 0, "FAULTMASK at handover");
            assert_eq!(c.regs.primask, 0, "PRIMASK at handover");
        }
        if scratch(emu, 3) == SDK_BOOT_MAGIC {
            assert!(handed_over);
            return;
        }
    }
    panic!(
        "main() not reached after {limit} cycles, core 0 at {:#010x}",
        emu.core(0).regs.pc()
    );
}

#[test]
fn bootrom_constant_is_the_rom_file() {
    assert_eq!(BOOTROM_A4.len(), 32 * 1024);
    assert_eq!(BOOTROM_A4, &rom("bootrom-combined.bin")[..]);
    // "Mu", chip 2 (RP2350), version 4 (A4)
    assert_eq!(&BOOTROM_A4[0x10..0x14], &[b'M', b'u', 2, 4]);
}

#[test]
fn reset_state_matches_silicon() {
    let emu = booted_emulator(Package::Qfn80);
    for core in 0..2 {
        let c = emu.core(core);
        assert_eq!(c.regs.faultmask, 0, "core {core} FAULTMASK");
        assert_eq!(c.regs.primask, 0, "core {core} PRIMASK");
        assert_eq!(c.regs.basepri, 0, "core {core} BASEPRI");
        assert_eq!(c.ppb.vtor, 0, "core {core} VTOR");
        assert_eq!(
            c.regs.pc(),
            0x0000_00a0,
            "core {core} enters the A4 bootrom"
        );
    }
}

#[test]
fn bootrom_boots_sdk_image_from_flash() {
    for package in [Package::Qfn60, Package::Qfn80] {
        let mut emu = booted_emulator(package);
        boot_to_main(&mut emu);
        assert_eq!(scratch(&mut emu, 0), 0, "{package:?}: FAULTMASK in main()");
        assert_eq!(scratch(&mut emu, 1), 0, "{package:?}: PRIMASK in main()");
        // pico-sdk copies the vector table to the start of SRAM
        assert_eq!(
            scratch(&mut emu, 2),
            0x2000_0000,
            "{package:?}: VTOR in main()"
        );
        let led = |e: &Emulator| e.bus.sio.gpio_out & e.bus.sio.gpio_oe & (1 << 25) != 0;
        for _ in 0..1000 {
            emu.run(64).unwrap();
            if led(&emu) {
                break;
            }
        }
        assert!(led(&emu), "{package:?}: GPIO 25 driven high through SIO");
        // core 1 waits in the bootrom for multicore_launch
        assert!(
            emu.core(1).regs.pc() < 0x8000,
            "core 1 stays in the bootrom"
        );
    }
}

/// With the pad model the SDK's `gpio_init` sequence (pad IE, FUNCSEL =
/// SIO, clear ISO) is what makes GPIO 25 appear on the pin; an untouched
/// pin stays isolated with IE = 0.
#[test]
fn pad_model_follows_sdk_gpio_init() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .package(Package::Qfn80)
        .pad_model(true)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(&rom("sdk_boot.bin"));
    emu.reset();
    assert_eq!(emu.gpio_read_all(), 0, "reset: no pin driven");
    boot_to_main(&mut emu);
    for _ in 0..1000 {
        emu.run(64).unwrap();
        if emu.gpio_read(25) {
            break;
        }
    }
    assert!(emu.gpio_read(25), "GPIO 25 on the pad after gpio_init");
    assert_eq!(
        emu.bus.read32(0x4002_8000 + 25 * 8 + 4, 0) & 0x1F,
        5,
        "FUNCSEL SIO"
    );
    assert_eq!(
        emu.bus.read32(0x4003_8004 + 25 * 4, 0) & 0x1C0,
        0x40,
        "IE, no OD/ISO"
    );
    // GPIO25_STATUS: OUTTOPAD, OETOPAD, INFROMPAD
    let status = emu.bus.read32(0x4002_8000 + 25 * 8, 0);
    assert_eq!(status & 0x2_2200, 0x2_2200, "STATUS {status:#x}");
    // SIO GPIO_IN sees the pin back
    assert_ne!(emu.bus.read32(0xD000_0004, 0) & (1 << 25), 0);
    // GPIO 24 untouched: an external high reaches the pad but not GPIO_IN
    emu.bus.gpio_external_mask = 1 << 24;
    emu.bus
        .gpio_external_in
        .store(1 << 24, std::sync::atomic::Ordering::Relaxed);
    emu.run(64).unwrap();
    assert!(emu.gpio_read(24));
    assert_eq!(emu.bus.read32(0xD000_0004, 0) & (1 << 24), 0, "IE=0, ISO");
    // a stray SIO output on GPIO 24 does not drive it either
    emu.bus.gpio_external_mask = 0;
    emu.bus.write32(0xD000_0038, 1 << 24, 0); // GPIO_OE_SET
    emu.bus.write32(0xD000_0018, 1 << 24, 0); // GPIO_OUT_SET
    emu.run(64).unwrap();
    assert!(
        !emu.gpio_read(24),
        "FUNCSEL NULL: SIO does not reach the pin"
    );
}

#[test]
fn xip_windows_reach_flash_beyond_16k() {
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    let mut flash = vec![0u8; 64 * 1024];
    for (i, b) in flash.iter_mut().enumerate() {
        *b = (i * 7 + i / 256) as u8;
    }
    emu.load_flash(&flash);
    for off in [0x0000u32, 0x3FFC, 0x4000, 0x76B4, 0xFFFC] {
        let want = u32::from_le_bytes(flash[off as usize..off as usize + 4].try_into().unwrap());
        for base in [0x1000_0000u32, 0x1400_0000, 0x1C00_0000] {
            assert_eq!(emu.bus.read32(base + off, 0), want, "{:#010x}", base + off);
        }
        let h = emu.bus.read16(0x1C00_0000 + off, 0);
        assert_eq!(h, want as u16, "read16 {:#010x}", 0x1C00_0000 + off);
        let b = emu.bus.read8(0x1400_0000 + off + 1, 0);
        assert_eq!(
            b,
            (want >> 8) as u8,
            "read8 {:#010x}",
            0x1400_0000 + off + 1
        );
    }
}

#[test]
fn xip_sram_at_xip_sram_base() {
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    emu.load_flash(&[0u8; 4096]);
    for (i, a) in [0x13FF_C000u32, 0x13FF_E000, 0x13FF_FFFC]
        .into_iter()
        .enumerate()
    {
        emu.bus.write32(a, 0xA5A5_0000 | i as u32, 0);
        assert_eq!(emu.bus.read32(a, 0), 0xA5A5_0000 | i as u32, "{a:#010x}");
    }
    emu.bus.write8(0x13FF_C001, 0x5A, 0);
    assert_eq!(emu.bus.read8(0x13FF_C001, 0), 0x5A);
    emu.bus.write16(0x13FF_C002, 0x1234, 0);
    assert_eq!(emu.bus.read16(0x13FF_C002, 0), 0x1234);
    // no bus fault on either core
    assert!(!emu.bus.atomics.is_bus_fault(0));
}

#[test]
fn bootram_boot_locks() {
    const STAT: u32 = 0x400E_0808;
    const LOCK0: u32 = 0x400E_080C;
    const WRITE_ONCE0: u32 = 0x400E_0800;
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    assert_eq!(emu.bus.read32(STAT, 0), 0xFF, "all unclaimed after reset");
    let lock7 = LOCK0 + 7 * 4;
    assert_ne!(emu.bus.read32(lock7, 0), 0, "first read claims");
    assert_eq!(emu.bus.read32(lock7, 1), 0, "second read finds it taken");
    assert_eq!(emu.bus.read32(STAT, 0), 0x7F);
    emu.bus.write32(lock7, 0, 0);
    assert_eq!(emu.bus.read32(STAT, 0), 0xFF, "write releases");
    emu.bus.write32(WRITE_ONCE0, 0x0F, 0);
    emu.bus.write32(WRITE_ONCE0, 0xF0, 0);
    assert_eq!(emu.bus.read32(WRITE_ONCE0, 0), 0xFF, "WRITE_ONCE ORs");
}
