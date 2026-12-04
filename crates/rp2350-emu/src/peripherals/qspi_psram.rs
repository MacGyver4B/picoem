//! QSPI PSRAM on chip select 1 of the QMI (memory window M1).
//!
//! Models an APS6404L-style PSRAM as fitted to boards such as the Olimex
//! RP2350-PICO2-XXL (8 MiB, CS1 on GPIO 8).  Two ways in:
//!
//! - **Direct mode** (QMI `DIRECT_CSR` / `DIRECT_TX` / `DIRECT_RX`): while
//!   `ASSERT_CS1N` is set, every byte pushed into `DIRECT_TX` is clocked
//!   through the device and its answer lands in the RX FIFO.  The commands
//!   a driver uses to find and set up the chip are understood: `$F5` (leave
//!   QPI), `$66`/`$99` (reset enable / reset), `$35` (enter QPI) and `$9F`
//!   (read ID: 3 address bytes, then MFID `$0D`, KGD `$5D`, EID).
//! - **Memory window 1** (`0x1100_0000` cached, `0x1500_0000` uncached,
//!   `0x1D00_0000` untranslated): reads and writes go straight to the
//!   backing store.  The 16 MiB window aliases a smaller chip, as the real
//!   address lines do.  Writes need `XIP_CTRL.WRITABLE_M1`, otherwise the
//!   access faults like on silicon.
//!
//! Not modelled: QMI timing (window accesses cost the XIP latency), the
//! XIP cache, the RFMT/RCMD/WFMT/WCMD contents (the window works once the
//! device is attached), and execution from PSRAM through the decode cache.

/// Manufacturer ID of AP Memory.
const MFID: u8 = 0x0d;
/// "Known Good Die" byte of the read-ID answer.
const KGD: u8 = 0x5d;

#[derive(Clone, Debug)]
pub struct QspiPsram {
    mem: Vec<u8>,
    eid: u8,
    qpi: bool,
    /// Bytes clocked since chip select went active.
    count: u32,
    cmd: u8,
}

impl QspiPsram {
    /// A PSRAM of `size` bytes: 2, 4 or 8 MiB.  The EID byte follows the
    /// density coding of the AP Memory parts (8 MiB: `$26` as read from an
    /// APS6404L).
    pub fn new(size: usize) -> Option<Self> {
        let eid = match size {
            0x20_0000 => 0x06,
            0x40_0000 => 0x2e,
            0x80_0000 => 0x26,
            _ => return None,
        };
        Some(Self {
            mem: vec![0; size],
            eid,
            qpi: false,
            count: 0,
            cmd: 0,
        })
    }

    pub fn size(&self) -> usize {
        self.mem.len()
    }

    /// Whether the chip is in QPI mode (after `$35`).
    pub fn qpi(&self) -> bool {
        self.qpi
    }

    /// Chip select went active: a new command starts.
    pub fn select(&mut self) {
        self.count = 0;
    }

    /// One byte while selected; returns what the chip drives back (`$FF`
    /// where nothing is driven).
    pub fn transfer(&mut self, out: u8) -> u8 {
        let n = self.count;
        self.count = self.count.saturating_add(1);
        if n == 0 {
            self.cmd = out;
            match out {
                0xf5 => self.qpi = false,
                0x35 => self.qpi = true,
                0x99 => self.qpi = false,
                _ => {}
            }
            return 0xff;
        }
        // read ID: serial mode only, 3 address bytes, then MFID, KGD, EID
        if self.cmd == 0x9f && !self.qpi {
            return match n {
                1..=3 => 0xff,
                4 => MFID,
                5 => KGD,
                6 => self.eid,
                _ => 0x00,
            };
        }
        0xff
    }

    fn index(&self, offset: u32) -> usize {
        offset as usize & (self.mem.len() - 1)
    }

    pub fn read8(&self, offset: u32) -> u8 {
        self.mem[self.index(offset)]
    }

    pub fn write8(&mut self, offset: u32, val: u8) {
        let i = self.index(offset);
        self.mem[i] = val;
    }

    pub fn read16(&self, offset: u32) -> u16 {
        u16::from_le_bytes([self.read8(offset), self.read8(offset.wrapping_add(1))])
    }

    pub fn write16(&mut self, offset: u32, val: u16) {
        for (k, b) in val.to_le_bytes().into_iter().enumerate() {
            self.write8(offset.wrapping_add(k as u32), b);
        }
    }

    pub fn read32(&self, offset: u32) -> u32 {
        u32::from_le_bytes([
            self.read8(offset),
            self.read8(offset.wrapping_add(1)),
            self.read8(offset.wrapping_add(2)),
            self.read8(offset.wrapping_add(3)),
        ])
    }

    pub fn write32(&mut self, offset: u32, val: u32) {
        for (k, b) in val.to_le_bytes().into_iter().enumerate() {
            self.write8(offset.wrapping_add(k as u32), b);
        }
    }

    /// The backing store, e.g. to preload or inspect it from a harness.
    pub fn data(&self) -> &[u8] {
        &self.mem
    }

    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_id_answers_like_an_aps6404l() {
        let mut p = QspiPsram::new(8 << 20).unwrap();
        p.select();
        let rx: Vec<u8> = [0x9f, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]
            .iter()
            .map(|&b| p.transfer(b))
            .collect();
        assert_eq!(&rx[4..7], &[MFID, KGD, 0x26]);
    }

    #[test]
    fn no_id_in_qpi_mode() {
        let mut p = QspiPsram::new(8 << 20).unwrap();
        p.select();
        p.transfer(0x35);
        assert!(p.qpi());
        p.select();
        let kgd = (0..6)
            .map(|i| p.transfer(if i == 0 { 0x9f } else { 0xff }))
            .last();
        assert_eq!(kgd, Some(0xff));
        p.select();
        p.transfer(0xf5);
        assert!(!p.qpi());
    }

    #[test]
    fn window_aliases_a_smaller_chip() {
        let mut p = QspiPsram::new(2 << 20).unwrap();
        p.write32(0x10, 0x1234_5678);
        assert_eq!(p.read32(0x20_0010), 0x1234_5678);
    }

    #[test]
    fn only_known_sizes() {
        assert!(QspiPsram::new(3 << 20).is_none());
    }
}
