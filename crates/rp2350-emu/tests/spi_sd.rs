//! SD card on SPI1 through `Emulator::spi_attach_device`, driven by a
//! pico-sdk image booted through the A4 bootrom.
//! `roms/rp2350/sdk_spi_sd.bin` (source in `roms/rp2350/sdk_spi_sd/`)
//! initialises the card like a FAT driver and moves blocks with the CPU
//! and with DMA (CS on GPIO 9 as a SIO pin, as on the petSD2); see the
//! scratch-register map in its `main.c`.

use std::sync::{Arc, Mutex};

use picoem_devices::sd::{BLOCK, BlockDevice, SdCard, SdKind};
use rp2350_emu::{BOOTROM_A4, Config, EmulatorBuilder, Package};

const SCRATCH0: u32 = 0x400D_800C;
const DONE: u32 = 0x5D0C_0DE0;

/// Blocks shared with the test, so writes can be checked afterwards.
struct Shared(Arc<Mutex<Vec<u8>>>);

impl BlockDevice for Shared {
    fn block_count(&self) -> u64 {
        (self.0.lock().unwrap().len() / BLOCK) as u64
    }
    fn read_block(&mut self, lba: u64, buf: &mut [u8; BLOCK]) -> std::io::Result<()> {
        let d = self.0.lock().unwrap();
        let o = lba as usize * BLOCK;
        buf.copy_from_slice(&d[o..o + BLOCK]);
        Ok(())
    }
    fn write_block(&mut self, lba: u64, buf: &[u8; BLOCK]) -> std::io::Result<()> {
        let mut d = self.0.lock().unwrap();
        let o = lba as usize * BLOCK;
        d[o..o + BLOCK].copy_from_slice(buf);
        Ok(())
    }
}

fn sum(b: &[u8]) -> u32 {
    b.iter()
        .fold(0u32, |s, &x| s.wrapping_mul(31).wrapping_add(x as u32))
}

fn run(kind: SdKind, pad_model: bool) {
    let blocks = 8192usize; // 4 MiB
    let mut img = vec![0u8; blocks * BLOCK];
    for (i, b) in img.iter_mut().enumerate() {
        *b = (i / BLOCK * 13 + i) as u8;
    }
    let data = Arc::new(Mutex::new(img.clone()));
    let mut emu = EmulatorBuilder::new(Config::default())
        .package(Package::Qfn80)
        .pad_model(pad_model)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../roms/rp2350/sdk_spi_sd.bin"),
        )
        .unwrap(),
    );
    emu.reset();
    let card = SdCard::new(kind, Box::new(Shared(data.clone())));
    assert!(emu.spi_attach_device(1, 9, Box::new(card)).is_none());
    let s = |e: &mut rp2350_emu::Emulator, n: u32| e.bus.read32(SCRATCH0 + 4 * n, 0);
    while emu.cycles() < 30_000_000 {
        emu.run(256).unwrap();
        let p = s(&mut emu, 0);
        assert_ne!(
            p >> 16,
            0x5D,
            "{kind:?}: firmware failed at step {}",
            p & 0xFFFF
        );
        if p == DONE {
            break;
        }
    }
    let ctx = format!("{kind:?}, pad model {pad_model}");
    assert_eq!(
        s(&mut emu, 0),
        DONE,
        "{ctx}: not finished, pc {:08x}",
        emu.core(0).regs.pc()
    );
    assert_eq!(
        s(&mut emu, 1) & 0x40 != 0,
        kind == SdKind::Sdhc,
        "{ctx}: CCS"
    );
    let blk = |n: usize, d: &[u8]| sum(&d[n * BLOCK..(n + 1) * BLOCK]);
    assert_eq!(s(&mut emu, 2), blk(0, &img), "{ctx}: block 0 (CPU)");
    assert_eq!(s(&mut emu, 3), blk(1, &img), "{ctx}: block 1 (DMA)");
    let written: Vec<u8> = (0..BLOCK).map(|i| (i * 7 + 3) as u8).collect();
    let now = data.lock().unwrap();
    assert_eq!(
        &now[2 * BLOCK..3 * BLOCK],
        &written[..],
        "{ctx}: block 2 written by DMA"
    );
    assert_eq!(
        s(&mut emu, 4),
        sum(&written),
        "{ctx}: block 2 read back (CMD18, DMA)"
    );
    assert_eq!(s(&mut emu, 5), blk(3, &img), "{ctx}: block 3 (CMD18)");
    assert_eq!(
        &now[3 * BLOCK..],
        &img[3 * BLOCK..],
        "{ctx}: nothing else written"
    );
}

#[test]
fn sdhc_cpu_and_dma() {
    run(SdKind::Sdhc, false);
}

#[test]
fn sdsc_byte_addresses() {
    run(SdKind::SdscV2, false);
    run(SdKind::SdV1, false);
}

#[test]
fn sdhc_with_pad_model() {
    run(SdKind::Sdhc, true);
}
