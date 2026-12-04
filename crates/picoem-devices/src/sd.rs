//! SD card in SPI mode, as an [`SpiDevice`] for the chip emulators.
//!
//! The card fetches its 512-byte blocks through [`BlockDevice`], so the
//! backing store can be memory ([`MemBlocks`]), an image file
//! ([`FileBlocks`]) or anything the application provides (a real USB
//! stick, a shared block layer). [`SdKind`] selects the addressing:
//! SDHC/SDXC uses block addresses (CCS = 1), the standard-capacity kinds
//! use byte addresses and honour CMD16.
//!
//! Modelled (SD Physical Layer Simplified Specification, SPI mode):
//! CMD0, CMD1, CMD8, CMD9 (CSD v1/v2), CMD10, CMD12, CMD13, CMD16, CMD17,
//! CMD18, CMD24, CMD25, CMD55, CMD58, CMD59, ACMD13, ACMD23, ACMD41,
//! ACMD51. CMD0/CMD8 need a valid CRC7, all other commands only after
//! CMD59 turned CRC checking on (then data CRC16 on writes is checked
//! too). Responses come after one fill byte (Ncr), read data after one
//! more (Nac); writes and CMD12 report a few busy bytes.
//!
//! The card switch and write protect stay with the application: a
//! [`BlockDevice`] that reports `present() == false` makes the card go
//! silent (MISO high) and power-cycles it, and a failing `write_block`
//! answers with a write-error data response.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;

pub use picoem_common::spi::SpiDevice;

/// Block size of the card (and of [`BlockDevice`]).
pub const BLOCK: usize = 512;

/// Backing store of an [`SdCard`].
pub trait BlockDevice: Send {
    /// Number of 512-byte blocks.
    fn block_count(&self) -> u64;
    fn read_block(&mut self, lba: u64, buf: &mut [u8; BLOCK]) -> std::io::Result<()>;
    fn write_block(&mut self, lba: u64, buf: &[u8; BLOCK]) -> std::io::Result<()>;
    /// Card in the slot. Default: always.
    fn present(&self) -> bool {
        true
    }
}

/// Blocks held in memory.
pub struct MemBlocks {
    pub data: Vec<u8>,
}

impl MemBlocks {
    /// `blocks` zeroed blocks.
    pub fn new(blocks: u64) -> Self {
        Self {
            data: vec![0; blocks as usize * BLOCK],
        }
    }
    /// From an image; a partial last block is padded with zeros.
    pub fn from_image(mut data: Vec<u8>) -> Self {
        let rem = data.len() % BLOCK;
        if rem != 0 {
            data.resize(data.len() + BLOCK - rem, 0);
        }
        Self { data }
    }
}

impl BlockDevice for MemBlocks {
    fn block_count(&self) -> u64 {
        (self.data.len() / BLOCK) as u64
    }
    fn read_block(&mut self, lba: u64, buf: &mut [u8; BLOCK]) -> std::io::Result<()> {
        let o = lba as usize * BLOCK;
        buf.copy_from_slice(&self.data[o..o + BLOCK]);
        Ok(())
    }
    fn write_block(&mut self, lba: u64, buf: &[u8; BLOCK]) -> std::io::Result<()> {
        let o = lba as usize * BLOCK;
        self.data[o..o + BLOCK].copy_from_slice(buf);
        Ok(())
    }
}

/// Blocks in an image file (read-write if opened writable).
pub struct FileBlocks {
    file: File,
    blocks: u64,
}

impl FileBlocks {
    pub fn open(path: impl AsRef<Path>, writable: bool) -> std::io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(writable)
            .open(path)?;
        let blocks = file.metadata()?.len() / BLOCK as u64;
        Ok(Self { file, blocks })
    }
}

impl BlockDevice for FileBlocks {
    fn block_count(&self) -> u64 {
        self.blocks
    }
    fn read_block(&mut self, lba: u64, buf: &mut [u8; BLOCK]) -> std::io::Result<()> {
        self.file.seek(SeekFrom::Start(lba * BLOCK as u64))?;
        self.file.read_exact(buf)
    }
    fn write_block(&mut self, lba: u64, buf: &[u8; BLOCK]) -> std::io::Result<()> {
        self.file.seek(SeekFrom::Start(lba * BLOCK as u64))?;
        self.file.write_all(buf)
    }
}

/// Card generation / capacity class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SdKind {
    /// SD version 1.x: CMD8 is illegal, byte addresses, CSD v1.
    SdV1,
    /// SD version 2 standard capacity: answers CMD8, CCS = 0, byte
    /// addresses, CSD v1.
    SdscV2,
    /// SDHC/SDXC: CCS = 1, block addresses, CSD v2. ACMD41 must set HCS.
    Sdhc,
}

// R1 bits
const R1_IDLE: u8 = 0x01;
const R1_ILLEGAL: u8 = 0x04;
const R1_CRC: u8 = 0x08;
const R1_ADDRESS: u8 = 0x20;
const R1_PARAM: u8 = 0x40;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Cmd,
    ReadMulti { next: u64 },
    WriteWait { multi: bool, lba: u64 },
    WriteData { multi: bool, lba: u64 },
}

/// One logged command (for diagnostics in the application).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdCommand {
    /// Command index; ACMDs have bit 7 set (ACMD41 = 0x80 | 41).
    pub cmd: u8,
    pub arg: u32,
    /// R1 the card answered.
    pub r1: u8,
}

/// SD card in SPI mode.
pub struct SdCard {
    kind: SdKind,
    dev: Box<dyn BlockDevice>,
    selected: bool,
    present: bool,
    cmd: [u8; 6],
    cmdlen: usize,
    app_cmd: bool,
    idle: bool,
    init_polls: u32,
    crc_on: bool,
    blocklen: u32,
    state: State,
    out: VecDeque<u8>,
    wbuf: Vec<u8>,
    /// ACMD41 polls answered "still idle" before the card is ready.
    pub init_delay: u32,
    /// Busy bytes (0x00) after a write or CMD12.
    pub busy_bytes: u32,
    history: VecDeque<SdCommand>,
    /// Commands received since creation.
    pub commands: u64,
}

const HISTORY: usize = 32;

impl SdCard {
    pub fn new(kind: SdKind, dev: Box<dyn BlockDevice>) -> Self {
        let present = dev.present();
        Self {
            kind,
            dev,
            selected: false,
            present,
            cmd: [0; 6],
            cmdlen: 0,
            app_cmd: false,
            idle: true,
            init_polls: 0,
            crc_on: false,
            blocklen: BLOCK as u32,
            state: State::Cmd,
            out: VecDeque::with_capacity(BLOCK + 8),
            wbuf: Vec::with_capacity(BLOCK + 2),
            init_delay: 1,
            busy_bytes: 2,
            history: VecDeque::with_capacity(HISTORY),
            commands: 0,
        }
    }

    pub fn kind(&self) -> SdKind {
        self.kind
    }

    /// The backing store (e.g. to flush or swap it).
    pub fn device_mut(&mut self) -> &mut dyn BlockDevice {
        self.dev.as_mut()
    }

    /// Last commands, oldest first.
    pub fn history(&self) -> impl Iterator<Item = &SdCommand> {
        self.history.iter()
    }

    /// Card initialised (left the idle state via ACMD41/CMD1).
    pub fn ready(&self) -> bool {
        !self.idle
    }

    fn power_cycle(&mut self) {
        self.cmdlen = 0;
        self.app_cmd = false;
        self.idle = true;
        self.init_polls = 0;
        self.crc_on = false;
        self.blocklen = BLOCK as u32;
        self.state = State::Cmd;
        self.out.clear();
    }

    fn r1(&self) -> u8 {
        if self.idle { R1_IDLE } else { 0 }
    }

    fn byte(&mut self, mosi: u8) -> u8 {
        let present = self.dev.present();
        if present != self.present {
            self.present = present;
            self.power_cycle();
        }
        if !present || !self.selected {
            return 0xFF;
        }
        if self.out.is_empty() {
            if let State::ReadMulti { next } = self.state {
                self.state = State::ReadMulti { next: next + 1 };
                self.queue_block(next); // falls back to State::Cmd on error
            }
        }
        let miso = self.out.pop_front().unwrap_or(0xFF);
        self.input(mosi);
        miso
    }

    fn input(&mut self, b: u8) {
        match self.state {
            State::Cmd | State::ReadMulti { .. } => self.cmd_byte(b),
            State::WriteWait { multi, lba } => {
                if b == 0xFE || (multi && b == 0xFC) {
                    self.wbuf.clear();
                    self.state = State::WriteData { multi, lba };
                } else if multi && b == 0xFD {
                    // Stop Tran: one byte, then busy
                    self.out.clear();
                    self.out.push_back(0xFF);
                    self.busy();
                    self.state = State::Cmd;
                } else if self.cmdlen == 0 && b & 0xC0 == 0x40 {
                    // a command instead of a data token
                    self.state = State::Cmd;
                    self.cmd_byte(b);
                }
            }
            State::WriteData { multi, lba } => {
                self.wbuf.push(b);
                if self.wbuf.len() == BLOCK + 2 {
                    let resp = self.write_block(lba);
                    self.out.clear();
                    self.out.push_back(resp);
                    self.busy();
                    self.state = if multi && resp == 0x05 {
                        State::WriteWait {
                            multi,
                            lba: lba + 1,
                        }
                    } else {
                        State::Cmd
                    };
                }
            }
        }
    }

    fn write_block(&mut self, lba: u64) -> u8 {
        if self.crc_on {
            let crc = u16::from_be_bytes([self.wbuf[BLOCK], self.wbuf[BLOCK + 1]]);
            if crc16(&self.wbuf[..BLOCK]) != crc {
                return 0x0B; // data rejected, CRC error
            }
        }
        if lba >= self.dev.block_count() {
            return 0x0D;
        }
        let mut blk = [0u8; BLOCK];
        blk.copy_from_slice(&self.wbuf[..BLOCK]);
        match self.dev.write_block(lba, &blk) {
            Ok(()) => 0x05,
            Err(_) => 0x0D, // write error (also: write protected)
        }
    }

    fn busy(&mut self) {
        for _ in 0..self.busy_bytes {
            self.out.push_back(0x00);
        }
        self.out.push_back(0xFF);
    }

    fn cmd_byte(&mut self, b: u8) {
        if self.cmdlen == 0 && b & 0xC0 != 0x40 {
            return;
        }
        self.cmd[self.cmdlen] = b;
        self.cmdlen += 1;
        if self.cmdlen == 6 {
            self.cmdlen = 0;
            let c = self.cmd[0] & 0x3F;
            if matches!(self.state, State::ReadMulti { .. }) && c != 12 {
                return; // only CMD12 is heard while streaming
            }
            self.command();
        }
    }

    /// Queue `[R1]` after the Ncr fill byte, dropping pending output.
    fn respond(&mut self, r1: u8) {
        self.out.clear();
        self.out.push_back(0xFF);
        self.out.push_back(r1);
    }

    fn command(&mut self) {
        let c = self.cmd[0] & 0x3F;
        let arg = u32::from_be_bytes([self.cmd[1], self.cmd[2], self.cmd[3], self.cmd[4]]);
        let app = std::mem::replace(&mut self.app_cmd, false);
        self.commands += 1;
        let crc_needed = self.crc_on || (!app && (c == 0 || c == 8));
        let r1 = if crc_needed && crc7(&self.cmd[..5]) != self.cmd[5] >> 1 {
            self.respond(self.r1() | R1_CRC);
            self.r1() | R1_CRC
        } else if app {
            self.app_command(c, arg)
        } else {
            self.std_command(c, arg)
        };
        if self.history.len() == HISTORY {
            self.history.pop_front();
        }
        self.history.push_back(SdCommand {
            cmd: c | if app { 0x80 } else { 0 },
            arg,
            r1,
        });
    }

    /// Commands the card accepts before initialisation.
    fn allowed_idle(c: u8) -> bool {
        matches!(c, 0 | 1 | 8 | 55 | 58 | 59)
    }

    fn std_command(&mut self, c: u8, arg: u32) -> u8 {
        if self.idle && !Self::allowed_idle(c) {
            let r = R1_IDLE | R1_ILLEGAL;
            self.respond(r);
            return r;
        }
        let r1 = self.r1();
        match c {
            0 => {
                self.power_cycle();
                self.respond(R1_IDLE);
                return R1_IDLE;
            }
            1 => return self.op_cond(true),
            8 => {
                if self.kind == SdKind::SdV1 {
                    let r = r1 | R1_ILLEGAL;
                    self.respond(r);
                    return r;
                }
                self.respond(r1);
                self.out
                    .extend([0x00, 0x00, ((arg >> 8) & 0xF) as u8, arg as u8]);
            }
            9 => {
                let csd = self.csd();
                self.respond(r1);
                self.queue_data(&csd);
            }
            10 => {
                let cid = [
                    0x03, b'P', b'E', b'P', b'I', b'C', b'O', b'S', 0x10, 0x00, 0x00, 0x00, 0x01,
                    0x01, 0x6C, 0x01,
                ];
                self.respond(r1);
                self.queue_data(&cid);
            }
            12 => {
                self.state = State::Cmd;
                self.respond(r1);
                self.busy();
            }
            13 => {
                self.respond(r1);
                self.out.push_back(0x00);
            }
            16 => {
                if self.kind != SdKind::Sdhc && arg != BLOCK as u32 {
                    // only 512-byte blocks (READ_BL_PARTIAL = 0)
                    let r = r1 | R1_PARAM;
                    self.respond(r);
                    return r;
                }
                if self.kind != SdKind::Sdhc {
                    self.blocklen = arg;
                }
                self.respond(r1);
            }
            17 | 18 => {
                let lba = match self.lba(arg) {
                    Ok(l) => l,
                    Err(r) => return r,
                };
                self.respond(r1);
                if lba >= self.dev.block_count() {
                    self.out.push_back(0xFF);
                    self.out.push_back(0x08); // data error token: out of range
                    return r1;
                }
                if c == 18 {
                    self.state = State::ReadMulti { next: lba + 1 };
                }
                self.queue_block(lba); // falls back to State::Cmd on error
            }
            24 | 25 => {
                let lba = match self.lba(arg) {
                    Ok(l) => l,
                    Err(r) => return r,
                };
                self.respond(r1);
                self.state = State::WriteWait {
                    multi: c == 25,
                    lba,
                };
            }
            55 => {
                self.app_cmd = true;
                self.respond(r1);
            }
            58 => {
                let ready = !self.idle;
                let ccs = ready && self.kind == SdKind::Sdhc;
                self.respond(r1);
                self.out
                    .extend([(ready as u8) << 7 | (ccs as u8) << 6, 0xFF, 0x80, 0x00]);
            }
            59 => {
                self.crc_on = arg & 1 != 0;
                self.respond(r1);
            }
            _ => {
                let r = r1 | R1_ILLEGAL;
                self.respond(r);
                return r;
            }
        }
        r1
    }

    fn app_command(&mut self, c: u8, arg: u32) -> u8 {
        match c {
            41 => {
                // SDHC stays idle unless the host announces HCS
                let hcs_ok = self.kind != SdKind::Sdhc || arg & (1 << 30) != 0;
                if !hcs_ok {
                    self.respond(R1_IDLE);
                    return R1_IDLE;
                }
                self.op_cond(false)
            }
            13 if !self.idle => {
                self.respond(0);
                self.out.push_back(0x00);
                self.queue_data(&[0u8; 64]);
                0
            }
            23 if !self.idle => {
                self.respond(0);
                0
            }
            51 if !self.idle => {
                // SCR: SD_SPEC 2 (v2.00/3.0), bus widths 1 and 4
                let spec = if self.kind == SdKind::SdV1 {
                    0x00
                } else {
                    0x02
                };
                self.respond(0);
                self.queue_data(&[spec, 0x35, 0x80, 0, 0, 0, 0, 0]);
                0
            }
            _ => {
                let r = self.r1() | R1_ILLEGAL;
                self.respond(r);
                r
            }
        }
    }

    fn op_cond(&mut self, _cmd1: bool) -> u8 {
        if self.idle {
            if self.init_polls >= self.init_delay {
                self.idle = false;
            } else {
                self.init_polls += 1;
            }
        }
        let r = self.r1();
        self.respond(r);
        r
    }

    /// Command argument → block address; SDSC uses byte addresses.
    fn lba(&mut self, arg: u32) -> Result<u64, u8> {
        if self.kind == SdKind::Sdhc {
            return Ok(arg as u64);
        }
        if arg % self.blocklen != 0 {
            let r = self.r1() | R1_ADDRESS;
            self.respond(r);
            return Err(r);
        }
        Ok((arg / BLOCK as u32) as u64)
    }

    /// Nac fill byte, start token, data, CRC16.
    fn queue_data(&mut self, d: &[u8]) {
        let crc = crc16(d);
        self.out.push_back(0xFF);
        self.out.push_back(0xFE);
        self.out.extend(d.iter().copied());
        self.out.extend(crc.to_be_bytes());
    }

    fn queue_block(&mut self, lba: u64) {
        let mut blk = [0u8; BLOCK];
        if lba >= self.dev.block_count() || self.dev.read_block(lba, &mut blk).is_err() {
            self.out.push_back(0xFF);
            self.out.push_back(if lba >= self.dev.block_count() {
                0x08
            } else {
                0x01
            });
            self.state = State::Cmd;
            return;
        }
        self.queue_data(&blk);
    }

    /// CSD register for the current capacity.
    fn csd(&self) -> [u8; 16] {
        let blocks = self.dev.block_count();
        let mut c = [0u8; 16];
        if self.kind == SdKind::Sdhc {
            // CSD v2: capacity = (C_SIZE + 1) * 512 KiB
            let cs = (blocks / 1024).saturating_sub(1).min(0x3F_FFFF) as u32;
            c = [
                0x40,
                0x0E,
                0x00,
                0x32,
                0x5B,
                0x59,
                0x00,
                (cs >> 16) as u8 & 0x3F,
                (cs >> 8) as u8,
                cs as u8,
                0x7F,
                0x80,
                0x0A,
                0x40,
                0x00,
                0x00,
            ];
        } else {
            // CSD v1: blocks of 2^READ_BL_LEN bytes,
            // capacity = (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) * 2^READ_BL_LEN
            let bytes = blocks * BLOCK as u64;
            let mut best = (9u32, 0u32, 0u32);
            'search: for bl in 9..=11u32 {
                for mult in 0..=7u32 {
                    let unit = 1u64 << (mult + 2 + bl);
                    let n = bytes / unit;
                    if n >= 1 && n <= 4096 {
                        best = (bl, mult, (n - 1) as u32);
                        break 'search;
                    }
                }
            }
            if bytes >> (7 + 2 + 11) > 4096 {
                best = (11, 7, 4095);
            }
            let (bl, mult, cs) = best;
            c[0] = 0x00;
            c[1] = 0x0E; // TAAC
            c[2] = 0x00; // NSAC
            c[3] = 0x32; // TRAN_SPEED 25 MHz
            c[4] = 0x5B; // CCC
            c[5] = 0x50 | bl as u8; // CCC low nibble, READ_BL_LEN
            // [6]: READ_BL_PARTIAL=1 WRITE_BLK_MISALIGN=0 READ_BLK_MISALIGN=0
            //      DSR_IMP=0, 2 reserved, C_SIZE[11:10]
            c[6] = 0x80 | ((cs >> 10) & 0x3) as u8;
            c[7] = (cs >> 2) as u8;
            // [8]: C_SIZE[1:0], VDD_R_CURR_MIN, VDD_R_CURR_MAX
            c[8] = ((cs & 0x3) << 6) as u8 | 0x3F;
            // [9]: VDD_W_CURR_MIN, VDD_W_CURR_MAX, C_SIZE_MULT[2:1]
            c[9] = 0xFC | ((mult >> 1) & 0x3) as u8;
            // [10]: C_SIZE_MULT[0], ERASE_BLK_EN, SECTOR_SIZE[6:1]
            c[10] = ((mult & 1) << 7) as u8 | 0x7F;
            c[11] = 0x80; // SECTOR_SIZE[0], WP_GRP_SIZE
            c[12] = 0x0A | ((9 >> 2) & 0x3) as u8; // R2W_FACTOR, WRITE_BL_LEN[3:2] (512)
            c[13] = ((9 & 0x3) << 6) as u8; // WRITE_BL_LEN[1:0]
            c[14] = 0x00;
        }
        c[15] = (crc7(&c[..15]) << 1) | 1;
        c
    }
}

impl SpiDevice for SdCard {
    fn select(&mut self, selected: bool) {
        if self.selected && !selected {
            self.cmdlen = 0;
        }
        self.selected = selected;
    }

    fn transfer(&mut self, mosi: u16, bits: u8) -> u16 {
        if bits > 8 {
            let hi = self.byte((mosi >> 8) as u8);
            let lo = self.byte(mosi as u8);
            (hi as u16) << 8 | lo as u16
        } else {
            self.byte(mosi as u8) as u16
        }
    }
}

/// CRC7 of SD commands and registers.
pub fn crc7(d: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in d {
        let mut b = b;
        for _ in 0..8 {
            crc <<= 1;
            if (b ^ crc) & 0x80 != 0 {
                crc ^= 0x09;
            }
            b <<= 1;
        }
    }
    crc & 0x7F
}

/// CRC16-CCITT of SD data blocks.
pub fn crc16(d: &[u8]) -> u16 {
    let mut c = 0u16;
    for &b in d {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Minimal host: the sequence a FAT driver uses in SPI mode.
    struct Host {
        card: SdCard,
    }

    impl Host {
        fn new(kind: SdKind, blocks: u64) -> Self {
            let mut m = MemBlocks::new(blocks);
            for (i, b) in m.data.iter_mut().enumerate() {
                *b = (i / BLOCK) as u8 ^ (i as u8);
            }
            let mut card = SdCard::new(kind, Box::new(m));
            card.select(true);
            Self { card }
        }
        fn x(&mut self, b: u8) -> u8 {
            self.card.transfer(b as u16, 8) as u8
        }
        fn cmd(&mut self, c: u8, arg: u32) -> u8 {
            let mut f = [
                0x40 | c,
                (arg >> 24) as u8,
                (arg >> 16) as u8,
                (arg >> 8) as u8,
                arg as u8,
                0,
            ];
            f[5] = crc7(&f[..5]) << 1 | 1;
            for b in f {
                self.x(b);
            }
            for _ in 0..8 {
                let r = self.x(0xFF);
                if r & 0x80 == 0 {
                    return r;
                }
            }
            0xFF
        }
        fn init(&mut self, hcs: bool) -> u8 {
            assert_eq!(self.cmd(0, 0), 0x01);
            let r = self.cmd(8, 0x1AA);
            if r & R1_ILLEGAL == 0 {
                let r7: Vec<u8> = (0..4).map(|_| self.x(0xFF)).collect();
                assert_eq!(&r7[2..], &[0x01, 0xAA]);
            }
            for _ in 0..10 {
                self.cmd(55, 0);
                if self.cmd(41, if hcs { 1 << 30 } else { 0 }) == 0 {
                    break;
                }
            }
            assert_eq!(self.cmd(58, 0), 0);
            self.x(0xFF)
        }
        fn data(&mut self, n: usize) -> Vec<u8> {
            let mut t = self.x(0xFF);
            for _ in 0..16 {
                if t != 0xFF {
                    break;
                }
                t = self.x(0xFF);
            }
            assert_eq!(t, 0xFE, "start token");
            let d: Vec<u8> = (0..n).map(|_| self.x(0xFF)).collect();
            let crc = u16::from_be_bytes([self.x(0xFF), self.x(0xFF)]);
            assert_eq!(crc, crc16(&d));
            d
        }
        fn write(&mut self, token: u8, d: &[u8]) -> u8 {
            self.x(0xFF);
            self.x(token);
            for &b in d {
                self.x(b);
            }
            let c = crc16(d);
            self.x((c >> 8) as u8);
            self.x(c as u8);
            let resp = self.x(0xFF);
            let mut busy = 0;
            while self.x(0xFF) == 0 {
                busy += 1;
            }
            assert!(busy > 0);
            resp & 0x1F
        }
    }

    fn expect_block(lba: u64) -> Vec<u8> {
        (0..BLOCK).map(|i| lba as u8 ^ i as u8).collect()
    }

    #[test]
    fn crc7_of_reference_commands() {
        assert_eq!(crc7(&[0x40, 0, 0, 0, 0]) << 1 | 1, 0x95); // CMD0
        assert_eq!(crc7(&[0x48, 0, 0, 1, 0xAA]) << 1 | 1, 0x87); // CMD8
    }

    #[test]
    fn sdhc_init_read_write() {
        let mut h = Host::new(SdKind::Sdhc, 4096);
        assert_eq!(h.init(true), 0xC0, "OCR: ready, CCS");
        assert!(h.card.ready());
        assert_eq!(h.cmd(17, 3), 0);
        assert_eq!(h.data(BLOCK), expect_block(3));
        // multi-block read, then CMD12
        assert_eq!(h.cmd(18, 10), 0);
        for lba in 10..13 {
            assert_eq!(h.data(BLOCK), expect_block(lba));
        }
        assert_eq!(h.cmd(12, 0), 0);
        while h.x(0xFF) != 0xFF {}
        // single write
        let d = vec![0x5A; BLOCK];
        assert_eq!(h.cmd(24, 7), 0);
        assert_eq!(h.write(0xFE, &d), 0x05);
        assert_eq!(h.cmd(17, 7), 0);
        assert_eq!(h.data(BLOCK), d);
        // multi write with stop token
        assert_eq!(h.cmd(25, 100), 0);
        assert_eq!(h.write(0xFC, &[1; BLOCK]), 0x05);
        assert_eq!(h.write(0xFC, &[2; BLOCK]), 0x05);
        h.x(0xFD);
        while h.x(0xFF) != 0xFF {}
        assert_eq!(h.cmd(17, 101), 0);
        assert_eq!(h.data(BLOCK), vec![2; BLOCK]);
        // CSD v2: C_SIZE = 4096 blocks / 1024 - 1 = 3
        assert_eq!(h.cmd(9, 0), 0);
        let csd = h.data(16);
        assert_eq!(csd[0] >> 6, 1);
        let cs = ((csd[7] as u32 & 0x3F) << 16) | (csd[8] as u32) << 8 | csd[9] as u32;
        assert_eq!(cs, 3);
    }

    #[test]
    fn sdhc_needs_hcs() {
        let mut h = Host::new(SdKind::Sdhc, 1024);
        assert_eq!(h.cmd(0, 0), 1);
        for _ in 0..5 {
            h.cmd(55, 0);
            assert_eq!(h.cmd(41, 0), 1, "stays idle without HCS");
        }
        assert_eq!(h.cmd(17, 0), R1_IDLE | R1_ILLEGAL);
    }

    #[test]
    fn sdsc_byte_addresses_and_cmd16() {
        for kind in [SdKind::SdscV2, SdKind::SdV1] {
            let mut h = Host::new(kind, 8192);
            assert_eq!(h.init(false), 0x80, "{kind:?}: OCR ready, CCS = 0");
            assert_eq!(h.cmd(16, 512), 0);
            assert_eq!(h.cmd(16, 1024), R1_PARAM);
            assert_eq!(h.cmd(17, 5 * 512), 0);
            assert_eq!(h.data(BLOCK), expect_block(5));
            assert_eq!(h.cmd(17, 5), R1_ADDRESS, "misaligned byte address");
            // CSD v1 capacity
            assert_eq!(h.cmd(9, 0), 0);
            let c = h.data(16);
            assert_eq!(c[0] >> 6, 0);
            let bl = c[5] & 0xF;
            let cs = ((c[6] as u32 & 3) << 10) | (c[7] as u32) << 2 | (c[8] as u32) >> 6;
            let mult = ((c[9] as u32 & 3) << 1) | (c[10] as u32) >> 7;
            assert_eq!((cs as u64 + 1) << (mult + 2 + bl as u32), 8192 * 512);
        }
    }

    #[test]
    fn v1_rejects_cmd8() {
        let mut h = Host::new(SdKind::SdV1, 64);
        h.cmd(0, 0);
        assert_eq!(h.cmd(8, 0x1AA), R1_IDLE | R1_ILLEGAL);
    }

    #[test]
    fn bad_crc_and_deselect() {
        let mut h = Host::new(SdKind::Sdhc, 64);
        for b in [0x40, 0, 0, 0, 0, 0x01] {
            h.x(b);
        }
        assert_eq!(h.x(0xFF), 0xFF, "Ncr fill byte");
        assert_eq!(h.x(0xFF), R1_IDLE | R1_CRC, "CMD0 with a bad CRC7");
        assert_eq!(h.card.history().last().unwrap().r1, R1_IDLE | R1_CRC);
        h.card.select(false);
        assert_eq!(h.x(0x40), 0xFF);
        assert_eq!(h.x(0xFF), 0xFF);
    }

    struct Removable(MemBlocks, std::sync::Arc<std::sync::atomic::AtomicBool>);
    impl BlockDevice for Removable {
        fn block_count(&self) -> u64 {
            self.0.block_count()
        }
        fn read_block(&mut self, l: u64, b: &mut [u8; BLOCK]) -> std::io::Result<()> {
            self.0.read_block(l, b)
        }
        fn write_block(&mut self, _: u64, _: &[u8; BLOCK]) -> std::io::Result<()> {
            Err(std::io::ErrorKind::PermissionDenied.into()) // write protected
        }
        fn present(&self) -> bool {
            self.1.load(std::sync::atomic::Ordering::Relaxed)
        }
    }

    #[test]
    fn removal_and_write_protect() {
        let flag = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
        let mut h = Host {
            card: SdCard::new(
                SdKind::Sdhc,
                Box::new(Removable(MemBlocks::new(64), flag.clone())),
            ),
        };
        h.card.select(true);
        h.init(true);
        assert_eq!(h.cmd(24, 1), 0);
        assert_eq!(h.write(0xFE, &[0; BLOCK]), 0x0D, "write error");
        flag.store(false, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(h.cmd(13, 0), 0xFF, "no answer without card");
        flag.store(true, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(h.cmd(17, 0), R1_IDLE | R1_ILLEGAL, "power-cycled");
    }
}
