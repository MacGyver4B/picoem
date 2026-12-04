//! QSPI PSRAM on QMI chip select 1: the direct-mode sequence a driver uses
//! (NODISKEMU-pico `src/rp2350/psram.c`, after the RP2350 datasheet and
//! the APS6404L data sheet), then memory window 1 with the XIP_CTRL write
//! gate.  Drives the bus the way the firmware's MMIO accesses would.

use rp2350_emu::{Config, ConfigError, Emulator, EmulatorBuilder, ExecutionModel};

const QMI: u32 = 0x400D_0000;
const DIRECT_CSR: u32 = QMI;
const DIRECT_TX: u32 = QMI + 0x004;
const DIRECT_RX: u32 = QMI + 0x008;
const SET: u32 = 0x2000;
const CLR: u32 = 0x3000;
const EN: u32 = 1 << 0;
const BUSY: u32 = 1 << 1;
const ASSERT_CS1N: u32 = 1 << 3;
const TXEMPTY: u32 = 1 << 11;
const RXEMPTY: u32 = 1 << 16;
const XIP_CTRL: u32 = 0x400C_8000;
const WRITABLE_M1: u32 = 1 << 11;
const M1_CACHED: u32 = 0x1100_0000;
const M1_NOCACHE: u32 = 0x1500_0000;

fn emu(bytes: usize) -> Emulator {
    EmulatorBuilder::new(Config::default())
        .psram(bytes)
        .build()
        .unwrap()
}

fn cmd(e: &mut Emulator, byte: u32) {
    e.bus.write32(DIRECT_CSR + SET, ASSERT_CS1N, 0);
    e.bus.write32(DIRECT_TX, byte, 0);
    assert_eq!(e.bus.read32(DIRECT_CSR, 0) & BUSY, 0);
    let _ = e.bus.read32(DIRECT_RX, 0);
    e.bus.write32(DIRECT_CSR + CLR, ASSERT_CS1N, 0);
}

/// returns (KGD, EID)
fn read_id(e: &mut Emulator) -> (u8, u8) {
    let (mut kgd, mut eid) = (0, 0);
    e.bus.write32(DIRECT_CSR + SET, ASSERT_CS1N, 0);
    for i in 0..7 {
        e.bus
            .write32(DIRECT_TX, if i == 0 { 0x9f } else { 0xff }, 0);
        assert_ne!(e.bus.read32(DIRECT_CSR, 0) & TXEMPTY, 0);
        let b = e.bus.read32(DIRECT_RX, 0) as u8;
        match i {
            5 => kgd = b,
            6 => eid = b,
            _ => {}
        }
    }
    e.bus.write32(DIRECT_CSR + CLR, ASSERT_CS1N, 0);
    (kgd, eid)
}

#[test]
fn id_and_setup_sequence() {
    let mut e = emu(8 << 20);
    e.bus.write32(DIRECT_CSR, (30 << 22) | EN, 0);
    assert_ne!(e.bus.read32(DIRECT_CSR, 0) & RXEMPTY, 0);
    cmd(&mut e, 0xf5 | (1 << 19) | (2 << 16)); // leave QPI, quad
    assert_eq!(read_id(&mut e), (0x5d, 0x26));
    cmd(&mut e, 0x66);
    cmd(&mut e, 0x99);
    cmd(&mut e, 0x35); // enter QPI
    assert!(e.bus.psram().unwrap().qpi());
    // in QPI mode the chip does not answer the serial ID read
    assert_eq!(read_id(&mut e).0, 0xff);
    e.bus.write32(DIRECT_CSR, 0, 0);
}

#[test]
fn window_needs_writable_m1() {
    let mut e = emu(8 << 20);
    e.bus.write32(M1_NOCACHE + 0x100, 0xdead_beef, 0);
    assert_eq!(
        e.bus.read32(M1_NOCACHE + 0x100, 0),
        0,
        "write without WRITABLE_M1 must not land"
    );
    e.bus.write32(XIP_CTRL + SET, WRITABLE_M1, 0);
    e.bus.write32(M1_NOCACHE + 0x100, 0xdead_beef, 0);
    assert_eq!(e.bus.read32(M1_NOCACHE + 0x100, 0), 0xdead_beef);
    assert_eq!(
        e.bus.read32(M1_CACHED + 0x100, 0),
        0xdead_beef,
        "cached and uncached alias"
    );
    e.bus.write8(M1_CACHED + 0x7f_ffff, 0x5a, 0);
    e.bus.write16(M1_CACHED + 0x200, 0x1234, 0);
    assert_eq!(e.bus.read8(M1_NOCACHE + 0x7f_ffff, 0), 0x5a);
    assert_eq!(e.bus.read16(M1_NOCACHE + 0x200, 0), 0x1234);
    assert_eq!(
        e.bus.psram().unwrap().data()[0x100..0x104],
        [0xef, 0xbe, 0xad, 0xde]
    );
}

/// The size check of psram.c: markers at the end of each size, largest
/// first, then read back from the smallest.  An 8 MiB chip answers 8 MiB,
/// a 2 MiB chip claiming more shows its aliasing.
fn check_size(e: &mut Emulator, claimed: u32) -> u32 {
    let mut s = claimed;
    while s >= 1 << 20 {
        e.bus.write32(M1_NOCACHE + s - 4, 0x5053_4d00 ^ s, 0);
        s /= 2;
    }
    e.bus.write32(M1_NOCACHE, 0xa5c3_e17b, 0);
    let mut size = 0;
    let mut s = 1 << 20;
    while s <= claimed {
        if e.bus.read32(M1_NOCACHE + s - 4, 0) != 0x5053_4d00 ^ s
            || e.bus.read32(M1_NOCACHE, 0) != 0xa5c3_e17b
        {
            break;
        }
        size = s;
        s *= 2;
    }
    size
}

#[test]
fn size_check_finds_the_real_size() {
    for (chip, claimed) in [
        (8u32 << 20, 8u32 << 20),
        (2 << 20, 8 << 20),
        (4 << 20, 4 << 20),
    ] {
        let mut e = emu(chip as usize);
        e.bus.write32(XIP_CTRL + SET, WRITABLE_M1, 0);
        assert_eq!(
            check_size(&mut e, claimed),
            chip,
            "chip {chip:#x} claimed {claimed:#x}"
        );
    }
}

#[test]
fn without_psram_the_qmi_stub_is_unchanged() {
    let mut e = EmulatorBuilder::new(Config::default()).build().unwrap();
    e.bus.write32(DIRECT_CSR, EN, 0);
    // the stub forces bits 16 and 17 and keeps TXEMPTY clear: a driver's
    // bounded wait times out and finds no PSRAM
    assert_eq!(e.bus.read32(DIRECT_CSR, 0), EN | (1 << 16) | (1 << 17));
    assert!(e.bus.psram().is_none());
}

#[test]
fn builder_rejects_bad_sizes_and_threaded() {
    let err = EmulatorBuilder::new(Config::default())
        .psram(3 << 20)
        .build()
        .err();
    assert_eq!(err, Some(ConfigError::InvalidPsramSize(3 << 20)));
    let err = EmulatorBuilder::new(Config::default())
        .psram(8 << 20)
        .execution(ExecutionModel::Threaded)
        .build()
        .err();
    assert!(matches!(
        err,
        Some(ConfigError::PsramNeedsSerial) | Some(ConfigError::ThreadingUnavailable)
    ));
}
