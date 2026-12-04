//! RP2350 IO_BANK0 — GPIO pin-mux and interrupt registers (datasheet
//! §9.11, base `0x4002_8000`).
//!
//! Phase 2 of the RP2350 peripheral coverage plan (HLD V5 §5.8). 48
//! user GPIOs — each has:
//!
//! * `GPIOn_STATUS` at `0x00 + n*0x08` — OUTTOPAD (bit 9), OETOPAD
//!   (13), INFROMPAD (17) as last computed by the pad model
//!   (`EmulatorBuilder::pad_model`); 0 without it. Writes are ignored.
//! * `GPIOn_CTRL` at `0x04 + n*0x08` — FUNCSEL, OUTOVER, OEOVER, INOVER,
//!   IRQOVER (datasheet §9.11.2.1), reset FUNCSEL = 0x1F (NULL). With
//!   the pad model, FUNCSEL 5 (SIO) and 6/7/8 (PIO0/1/2) route outputs
//!   and the overrides apply; other functions do not drive pins.
//!
//! After the 48-pin CTRL/STATUS pairs, the per-proc interrupt registers:
//!
//! * `INTRn` (0x230..0x240) — interrupt raw status per 8 GPIOs.
//! * `PROC0_INTEn` / `PROC0_INTFn` / `PROC0_INTSn` — proc0 mask / force
//!   / status for 8-GPIO groups.
//! * `PROC1_INTEn` / `PROC1_INTFn` / `PROC1_INTSn` — ditto for proc1.
//! * `DORMANT_WAKE_INTEn` / `DORMANT_WAKE_INTFn` / `DORMANT_WAKE_INTSn`.
//!
//! GPIO interrupts (since 2026-12): `INTRn` holds 4 bits per GPIO —
//! LEVEL_LOW, LEVEL_HIGH (live from the input), EDGE_LOW, EDGE_HIGH
//! (latched, write 1 to clear). `PROCn_INTS = (INTR | PROCn_INTF) &
//! PROCn_INTE`; any set bit (after the per-pin `IRQOVER`) raises
//! `IO_IRQ_BANK0` on that processor. The input is what SIO reads
//! (after the pad model and INOVER), fed by `Emulator::update_gpio`
//! through [`IoBank0Regs::update_input`]. Not modelled: the 2-flop input
//! synchroniser, the Non-secure line `IO_IRQ_BANK0_NS`, dormant wake.

use super::apply_alias_rmw;

/// IO_BANK0 base (RP2350 datasheet §9.11).
pub const IO_BANK0_BASE: u32 = 0x4002_8000;

/// Number of user GPIOs on RP2350.
pub const GPIO_COUNT: usize = 48;

/// Stride between consecutive GPIO banks.
const GPIO_STRIDE: u32 = 0x08;
/// `GPIOn_STATUS` offset within a bank.
const GPIO_STATUS_OFFSET: u32 = 0x00;
/// `GPIOn_CTRL` offset within a bank.
const GPIO_CTRL_OFFSET: u32 = 0x04;

/// End of the per-GPIO bank region. `0x04 + 47*0x08 = 0x17C + 4 = 0x180`.
const GPIO_BANK_END: u32 = (GPIO_COUNT as u32) * GPIO_STRIDE;

/// Start of the interrupt-register block (INTR[0..5]). Datasheet §9.11.2
/// places it immediately after the 48-GPIO bank; each INTRn covers 8
/// GPIOs (4 bits per pin = 32 bits per group).
const INT_BLOCK_START: u32 = 0x230;
/// Number of 8-GPIO INT groups (48 ÷ 8).
const INT_GROUP_COUNT: usize = 6;
const INT_GROUP_BYTES: u32 = 4;

/// Offsets for each grouped IRQ register set. Six words per section.
const INTR_OFFSET: u32 = INT_BLOCK_START;
const PROC0_INTE_OFFSET: u32 = INT_BLOCK_START + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const PROC0_INTF_OFFSET: u32 = PROC0_INTE_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const PROC0_INTS_OFFSET: u32 = PROC0_INTF_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const PROC1_INTE_OFFSET: u32 = PROC0_INTS_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const PROC1_INTF_OFFSET: u32 = PROC1_INTE_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const PROC1_INTS_OFFSET: u32 = PROC1_INTF_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const DORMANT_WAKE_INTE_OFFSET: u32 = PROC1_INTS_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const DORMANT_WAKE_INTF_OFFSET: u32 =
    DORMANT_WAKE_INTE_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
const DORMANT_WAKE_INTS_OFFSET: u32 =
    DORMANT_WAKE_INTF_OFFSET + INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;

/// Plain-storage IO_BANK0 register set.
/// Writable GPIOn_CTRL bits: FUNCSEL 4:0, OUTOVER 13:12, OEOVER 15:14,
/// INOVER 17:16, IRQOVER 29:28.
const CTRL_MASK: u32 = 0x3003_F01F;
/// GPIOn_CTRL reset: FUNCSEL = 0x1F (NULL).
pub const CTRL_RESET: u32 = 0x1F;

pub struct IoBank0Regs {
    /// CTRL per GPIO.
    ctrl: [u32; GPIO_COUNT],
    /// Bumped on every CTRL write — the pad model's dirty check.
    pub(crate) generation: u32,
    /// Pin state for STATUS, written by the pad model (bit n = GPIO n).
    pub(crate) status_out: u64,
    pub(crate) status_oe: u64,
    pub(crate) status_in: u64,
    /// GPIO input as seen by the interrupt logic (bit n = GPIO n).
    input: u64,
    /// Latched EDGE_LOW / EDGE_HIGH events per GPIO.
    edge_lo: u64,
    edge_hi: u64,
    /// IRQOVER per GPIO: invert, force, forced value.
    irq_inv: u64,
    irq_force: u64,
    irq_val: u64,
    /// Per-proc / dormant enable and force words, 6 groups each (INTR and
    /// the INTS words are derived).
    proc0_inte: [u32; INT_GROUP_COUNT],
    proc0_intf: [u32; INT_GROUP_COUNT],
    proc1_inte: [u32; INT_GROUP_COUNT],
    proc1_intf: [u32; INT_GROUP_COUNT],
    dormant_wake_inte: [u32; INT_GROUP_COUNT],
    dormant_wake_intf: [u32; INT_GROUP_COUNT],
}

impl IoBank0Regs {
    pub fn new() -> Self {
        Self {
            ctrl: [CTRL_RESET; GPIO_COUNT],
            generation: 0,
            status_out: 0,
            status_oe: 0,
            status_in: 0,
            input: 0,
            edge_lo: 0,
            edge_hi: 0,
            irq_inv: 0,
            irq_force: 0,
            irq_val: 0,
            proc0_inte: [0; INT_GROUP_COUNT],
            proc0_intf: [0; INT_GROUP_COUNT],
            proc1_inte: [0; INT_GROUP_COUNT],
            proc1_intf: [0; INT_GROUP_COUNT],
            dormant_wake_inte: [0; INT_GROUP_COUNT],
            dormant_wake_intf: [0; INT_GROUP_COUNT],
        }
    }

    pub fn reset(&mut self) {
        let generation = self.generation.wrapping_add(1);
        *self = Self::new();
        self.generation = generation;
    }

    /// Stored GPIOn_CTRL word.
    pub fn ctrl(&self, pin: usize) -> u32 {
        self.ctrl[pin]
    }

    /// Decode an offset into `(gpio, field)` if it lands in the per-GPIO
    /// bank area. `field` is 0 for STATUS and 4 for CTRL.
    fn decode_gpio_offset(offset: u32) -> Option<(usize, u32)> {
        if offset >= GPIO_BANK_END {
            return None;
        }
        let gpio = (offset / GPIO_STRIDE) as usize;
        let field = offset % GPIO_STRIDE;
        Some((gpio, field))
    }

    /// Decode an interrupt-block offset into `(section, group)`. Section
    /// tells which array (INTR/PROC0_INTE/..); group indexes 0..6.
    fn decode_int_offset(offset: u32) -> Option<(u8, usize)> {
        let group_size = INT_GROUP_COUNT as u32 * INT_GROUP_BYTES;
        let table = [
            (0u8, INTR_OFFSET),
            (1, PROC0_INTE_OFFSET),
            (2, PROC0_INTF_OFFSET),
            (3, PROC0_INTS_OFFSET),
            (4, PROC1_INTE_OFFSET),
            (5, PROC1_INTF_OFFSET),
            (6, PROC1_INTS_OFFSET),
            (7, DORMANT_WAKE_INTE_OFFSET),
            (8, DORMANT_WAKE_INTF_OFFSET),
            (9, DORMANT_WAKE_INTS_OFFSET),
        ];
        for (section, start) in table {
            let end = start + group_size;
            if offset >= start && offset < end {
                let group = ((offset - start) / INT_GROUP_BYTES) as usize;
                return Some((section, group));
            }
        }
        None
    }

    /// Derive PROCn_INTS = (INTR | PROCn_INTF) & PROCn_INTE per group.
    fn proc_ints(&self, proc: usize, group: usize) -> u32 {
        let (inte, intf) = match proc {
            0 => (self.proc0_inte[group], self.proc0_intf[group]),
            _ => (self.proc1_inte[group], self.proc1_intf[group]),
        };
        (self.intr_word(group) | intf) & inte
    }

    fn dormant_wake_ints(&self, group: usize) -> u32 {
        (self.intr_word(group) | self.dormant_wake_intf[group]) & self.dormant_wake_inte[group]
    }

    /// INTR word for GPIOs `8*group .. 8*group+7`.
    fn intr_word(&self, group: usize) -> u32 {
        let sh = group * 8;
        let pick = |m: u64| ((m >> sh) & 0xFF) as u32;
        let (inp, lo, hi) = (pick(self.input), pick(self.edge_lo), pick(self.edge_hi));
        let mut w = 0u32;
        for i in 0..8 {
            let b = |m: u32| (m >> i) & 1;
            w |= ((b(inp) ^ 1) | b(inp) << 1 | b(lo) << 2 | b(hi) << 3) << (4 * i);
        }
        w
    }

    /// New input levels (bit n = GPIO n): latch the edges.
    #[inline]
    pub fn update_input(&mut self, input: u64) {
        let changed = input ^ self.input;
        if changed != 0 {
            self.edge_hi |= changed & input;
            self.edge_lo |= changed & !input;
            self.input = input;
        }
    }

    /// Interrupt line per processor (`IO_IRQ_BANK0` to core 0 / core 1).
    pub fn irq_lines(&self) -> [bool; 2] {
        let mut out = [false; 2];
        let any_enable = self
            .proc0_inte
            .iter()
            .chain(&self.proc0_intf)
            .chain(&self.proc1_inte)
            .chain(&self.proc1_intf)
            .any(|&w| w != 0);
        if !any_enable && self.irq_val == 0 && self.irq_inv == 0 {
            return out;
        }
        for (proc, line) in out.iter_mut().enumerate() {
            let mut pins = 0u64;
            for g in 0..INT_GROUP_COUNT {
                let ints = self.proc_ints(proc, g);
                if ints == 0 {
                    continue;
                }
                for i in 0..8 {
                    if (ints >> (4 * i)) & 0xF != 0 {
                        pins |= 1u64 << (g * 8 + i);
                    }
                }
            }
            let pins = ((pins ^ self.irq_inv) & !self.irq_force) | self.irq_val;
            *line = pins & ((1u64 << GPIO_COUNT) - 1) != 0;
        }
        out
    }

    pub fn read32(&mut self, offset: u32) -> u32 {
        if let Some((gpio, field)) = Self::decode_gpio_offset(offset) {
            return match field {
                GPIO_STATUS_OFFSET => {
                    let bit = |m: u64| ((m >> gpio) & 1) as u32;
                    (bit(self.status_out) << 9)
                        | (bit(self.status_oe) << 13)
                        | (bit(self.status_in) << 17)
                }
                GPIO_CTRL_OFFSET => self.ctrl[gpio],
                _ => 0,
            };
        }
        if let Some((section, group)) = Self::decode_int_offset(offset) {
            return match section {
                0 => self.intr_word(group),
                1 => self.proc0_inte[group],
                2 => self.proc0_intf[group],
                3 => self.proc_ints(0, group),
                4 => self.proc1_inte[group],
                5 => self.proc1_intf[group],
                6 => self.proc_ints(1, group),
                7 => self.dormant_wake_inte[group],
                8 => self.dormant_wake_intf[group],
                9 => self.dormant_wake_ints(group),
                _ => 0,
            };
        }
        0
    }

    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        if let Some((gpio, field)) = Self::decode_gpio_offset(offset) {
            match field {
                GPIO_STATUS_OFFSET => {} // read-only
                GPIO_CTRL_OFFSET => {
                    let mut stored = self.ctrl[gpio];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.ctrl[gpio] = stored & CTRL_MASK;
                    self.generation = self.generation.wrapping_add(1);
                    let bit = 1u64 << gpio;
                    self.irq_inv &= !bit;
                    self.irq_force &= !bit;
                    self.irq_val &= !bit;
                    match (self.ctrl[gpio] >> 28) & 3 {
                        1 => self.irq_inv |= bit,
                        2 => self.irq_force |= bit,
                        3 => {
                            self.irq_force |= bit;
                            self.irq_val |= bit;
                        }
                        _ => {}
                    }
                }
                _ => {}
            }
            return;
        }
        if let Some((section, group)) = Self::decode_int_offset(offset) {
            match section {
                0 => {
                    // INTR: the EDGE bits are write-1-to-clear (also via the
                    // XOR/SET aliases, which write the given ones), LEVEL
                    // bits are read-only.
                    if alias != 3 {
                        for i in 0..8 {
                            let pin = 1u64 << (group * 8 + i);
                            if value & (4 << (4 * i)) != 0 {
                                self.edge_lo &= !pin;
                            }
                            if value & (8 << (4 * i)) != 0 {
                                self.edge_hi &= !pin;
                            }
                        }
                    }
                }
                1 => {
                    let mut stored = self.proc0_inte[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.proc0_inte[group] = stored;
                }
                2 => {
                    let mut stored = self.proc0_intf[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.proc0_intf[group] = stored;
                }
                3 => {} // INTS is read-only (derived)
                4 => {
                    let mut stored = self.proc1_inte[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.proc1_inte[group] = stored;
                }
                5 => {
                    let mut stored = self.proc1_intf[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.proc1_intf[group] = stored;
                }
                6 => {} // read-only
                7 => {
                    let mut stored = self.dormant_wake_inte[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.dormant_wake_inte[group] = stored;
                }
                8 => {
                    let mut stored = self.dormant_wake_intf[group];
                    apply_alias_rmw(&mut stored, value, alias);
                    self.dormant_wake_intf[group] = stored;
                }
                9 => {} // read-only
                _ => {}
            }
        }
    }
}

impl Default for IoBank0Regs {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gpio_ctrl_offset(pin: u32) -> u32 {
        pin * GPIO_STRIDE + GPIO_CTRL_OFFSET
    }

    fn gpio_status_offset(pin: u32) -> u32 {
        pin * GPIO_STRIDE + GPIO_STATUS_OFFSET
    }

    #[test]
    fn reset_defaults_funcsel_null() {
        let b = IoBank0Regs::new();
        assert!(b.ctrl.iter().all(|&c| c == CTRL_RESET));
    }

    #[test]
    fn gpio_ctrl_roundtrips_for_pin_0() {
        let mut b = IoBank0Regs::new();
        // FUNCSEL=2 (UART0) in the low 5 bits.
        b.write32(gpio_ctrl_offset(0), 0x0000_0002, 0);
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x0000_0002);
    }

    #[test]
    fn gpio_ctrl_roundtrips_for_last_pin() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(47), 0xDEAD_BEEF, 0);
        assert_eq!(b.read32(gpio_ctrl_offset(47)), 0xDEAD_BEEF & CTRL_MASK);
    }

    #[test]
    fn status_reports_pad_model_state() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(5), 0x0000_1234, 0);
        assert_eq!(b.read32(gpio_status_offset(5)), 0, "not CTRL");
        b.status_out = 1 << 5;
        b.status_oe = 1 << 5;
        b.status_in = 1 << 6;
        assert_eq!(b.read32(gpio_status_offset(5)), (1 << 9) | (1 << 13));
        assert_eq!(b.read32(gpio_status_offset(6)), 1 << 17);
    }

    #[test]
    fn status_writes_dropped() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_status_offset(0), 0xFFFF_FFFF, 0);
        assert_eq!(b.read32(gpio_status_offset(0)), 0);
    }

    #[test]
    fn ctrl_bitset_alias() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(0), 0x1, 0);
        b.write32(gpio_ctrl_offset(0), 0x6, 2); // BITSET
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x7);
    }

    #[test]
    fn ctrl_bitclr_alias() {
        let mut b = IoBank0Regs::new();
        b.write32(gpio_ctrl_offset(0), 0x0000_000F, 0);
        b.write32(gpio_ctrl_offset(0), 0x0000_0006, 3); // BITCLR
        assert_eq!(b.read32(gpio_ctrl_offset(0)), 0x0000_0009);
    }

    #[test]
    fn int_registers_plain_storage_roundtrip() {
        let mut b = IoBank0Regs::new();
        b.write32(PROC0_INTE_OFFSET, 0x1234, 0);
        assert_eq!(b.read32(PROC0_INTE_OFFSET), 0x1234);
        b.write32(DORMANT_WAKE_INTF_OFFSET + 4, 0x5678, 0);
        assert_eq!(b.read32(DORMANT_WAKE_INTF_OFFSET + 4), 0x5678);
    }

    #[test]
    fn proc0_ints_is_derived_read_only() {
        let mut b = IoBank0Regs::new();
        b.update_input(0b10); // GPIO 1 rises: LEVEL_HIGH + EDGE_HIGH
        // GPIO 0: LEVEL_LOW (0x1), GPIO 1: LEVEL_HIGH|EDGE_HIGH (0xA0)
        assert_eq!(b.read32(INTR_OFFSET) & 0xFF, 0xA1);
        b.write32(PROC0_INTE_OFFSET, 0xC0, 0);
        // INTS = (INTR | INTF) & INTE = EDGE_HIGH of GPIO 1.
        assert_eq!(b.read32(PROC0_INTS_OFFSET), 0x80);
        assert_eq!(b.irq_lines(), [true, false]);
        // Write to INTS is ignored.
        b.write32(PROC0_INTS_OFFSET, 0xFFFF_FFFF, 0);
        assert_eq!(b.read32(PROC0_INTS_OFFSET), 0x80);
        // W1C on the edge bit clears it; the line drops.
        b.write32(INTR_OFFSET, 0x80, 0);
        assert_eq!(b.read32(PROC0_INTS_OFFSET), 0);
        assert_eq!(b.irq_lines(), [false, false]);
    }

    #[test]
    fn edges_latch_levels_follow_and_irqover() {
        let mut b = IoBank0Regs::new();
        b.update_input(1 << 40);
        b.update_input(0);
        // group 5 holds GPIO 40..47: GPIO 40 saw both edges, is low now
        assert_eq!(b.read32(INTR_OFFSET + 5 * 4) & 0xF, 0x1 | 0x4 | 0x8);
        b.write32(PROC1_INTE_OFFSET + 5 * 4, 0x2, 0); // LEVEL_HIGH GPIO 40
        assert_eq!(b.irq_lines(), [false, false]);
        b.update_input(1 << 40);
        assert_eq!(b.irq_lines(), [false, true]);
        // IRQOVER = invert on GPIO 40: proc1 sees it masked, proc0 (no
        // interrupt from that pin) sees the inverted idle level
        b.write32(gpio_ctrl_offset(40), 0x1F | (1 << 28), 0);
        assert_eq!(b.irq_lines(), [true, false]);
        // IRQOVER = high on any pin forces both lines
        b.write32(gpio_ctrl_offset(40), 0x1F, 0);
        b.write32(gpio_ctrl_offset(3), 0x1F | (3 << 28), 0);
        assert_eq!(b.irq_lines(), [true, true]);
    }
}
