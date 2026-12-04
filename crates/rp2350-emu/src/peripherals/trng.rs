//! RP2350 TRNG — true-random-number generator model, HLD V5 §7.D.5.
//!
//! Models the Synopsys TRNG block as a **32-bit counter**. Each read
//! of the `RNG_OUT` register returns the current counter value, then
//! increments (wrapping). `STATUS` always reports "ready". All other
//! registers round-trip plain storage.
//!
//! # Intentional simplifications
//!
//! - **Counter, not entropy.** A linear counter passes the trivial
//!   "consecutive reads differ" check but fails any statistical test
//!   of randomness. No current pico-sdk path checks randomness
//!   properties; accepted risk (HLD V5 §7.D.5).
//! - **Ready-always.** `STATUS.EHR_VALID` (and any analogue) read as
//!   1 so firmware poll loops complete immediately.
//! - **No RNG_CTRL interpretation.** RNG_CTRL / RNG_ISR / IMR etc.
//!   are plain storage.
//! - **EHR_DATA0..5 are read-only** and all return the counter (the
//!   bootrom drains all six words per sample block with `ldmia`).
//! - **TRNG_SW_RESET is self-clearing.** Writing bit 0 resets the
//!   block's registers; the register itself reads back 0. The A4
//!   bootrom relies on this: it reads TRNG_SW_RESET right after the
//!   write to seed its sample-loop counter with 0, and an RCP assertion
//!   on the loop count (step 3, `varm_boot_path.c`) raises NMI if the
//!   read returns 1.
//! - **TRNG_BUSY reads 0** (sampling completes instantly).
//! - **RNG_ISR.EHR_VALID** is set whenever a collection completes,
//!   i.e. on any EHR/BUSY/VALID/ISR access while `RND_SOURCE_ENABLE`
//!   bit 0 is set; `RNG_ICR` clears ISR bits written as 1 and reads 0.
//!   The A4 bootrom asserts `RNG_ISR == EHR_VALID` after its sampling
//!   loop (step 5, `varm_boot_path.c`).
//! - **Counter preserved across [`Emulator::reset`](crate::Emulator::reset).**
//!   Rationale: simplicity, and a post-reset firmware that reads a
//!   different value than pre-reset still sees monotonic behaviour.
//!
//! # Base address
//!
//! `TRNG_BASE = 0x400F_0000` — RP2350 datasheet §6 (ARM TrustZone
//! TRNG). The aperture fits in a single 4 KB window. Datasheet
//! warn-once catches mismatch.

/// TRNG base. Datasheet §6. See module doc.
pub const TRNG_BASE: u32 = 0x400F_0000;

/// Synopsys DesignWare TRNG register offsets (datasheet §6 Table).
/// Only the ones with modelled behaviour are named; the rest fall into
/// the plain-storage `regs` HashMap.
const RNG_IMR_OFFSET: u32 = 0x100;
const TRNG_ISR_OFFSET: u32 = 0x104;
const TRNG_ICR_OFFSET: u32 = 0x108;
const TRNG_CONFIG_OFFSET: u32 = 0x10C;
const TRNG_VALID_OFFSET: u32 = 0x110;
const EHR_DATA0_OFFSET: u32 = 0x114;
const EHR_DATA5_OFFSET: u32 = 0x128;
const RND_SOURCE_ENABLE_OFFSET: u32 = 0x12C;
const TRNG_SW_RESET_OFFSET: u32 = 0x140;
const TRNG_BUSY_OFFSET: u32 = 0x1B8;

/// Bit indicating a 192-bit random value is ready to read
/// (datasheet §6 — `TRNG_VALID.EHR_VALID`). We report always-ready.
const EHR_VALID_BIT: u32 = 1 << 0;

/// `RNG_ISR` / `RNG_ICR` bit: a 192-bit collection completed.
const ISR_EHR_VALID: u32 = 1 << 0;

/// TRNG register block.
pub struct Trng {
    /// Counter source — advances on every `EHR_DATA0` read.
    counter: u32,
    /// `RNG_ISR` (read-only; cleared via `RNG_ICR`).
    isr: u32,
    /// Plain-storage fallback for unmodelled registers (IMR, ISR,
    /// CONFIG, RND_SOURCE_ENABLE, …).
    regs: std::collections::HashMap<u32, u32>,
}

impl Trng {
    pub fn new() -> Self {
        Self {
            counter: 0,
            isr: 0,
            regs: std::collections::HashMap::new(),
        }
    }

    /// Read a word. `EHR_DATA0` returns and advances the counter;
    /// `TRNG_VALID` reports ready. Other offsets return stored value
    /// (or 0 if unwritten).
    /// Sampling completes instantly: with the entropy source on, every
    /// observation of the block sees a finished collection.
    fn collect(&mut self) {
        if self
            .regs
            .get(&RND_SOURCE_ENABLE_OFFSET)
            .copied()
            .unwrap_or(0)
            & 1
            != 0
        {
            self.isr |= ISR_EHR_VALID;
        }
    }

    pub fn read32(&mut self, offset: u32) -> u32 {
        if matches!(
            offset,
            TRNG_ISR_OFFSET | TRNG_VALID_OFFSET | TRNG_BUSY_OFFSET
        ) || (EHR_DATA0_OFFSET..=EHR_DATA5_OFFSET).contains(&offset)
        {
            self.collect();
        }
        match offset {
            TRNG_ISR_OFFSET => self.isr,
            TRNG_ICR_OFFSET => 0,
            EHR_DATA0_OFFSET..=EHR_DATA5_OFFSET => {
                let v = self.counter;
                self.counter = self.counter.wrapping_add(1);
                v
            }
            TRNG_VALID_OFFSET => EHR_VALID_BIT,
            TRNG_SW_RESET_OFFSET | TRNG_BUSY_OFFSET => 0,
            _ => *self.regs.get(&offset).unwrap_or(&0),
        }
    }

    /// Write a word. All registers except `EHR_DATA0` / `TRNG_VALID`
    /// round-trip through the HashMap under canonical alias semantics.
    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        match offset {
            EHR_DATA0_OFFSET..=EHR_DATA5_OFFSET | TRNG_VALID_OFFSET | TRNG_BUSY_OFFSET => {
                // RO — ignore.
            }
            TRNG_ISR_OFFSET => {
                // RO — cleared through RNG_ICR.
            }
            TRNG_ICR_OFFSET => {
                let mut clr = 0u32;
                super::apply_alias_rmw(&mut clr, value, alias);
                self.isr &= !clr;
            }
            TRNG_SW_RESET_OFFSET => {
                // Self-clearing reset: bit 0 set (by a plain or SET-alias
                // write) resets the block's registers to 0. The counter
                // stays, as across `Emulator::reset`.
                let mut probe = 0u32;
                super::apply_alias_rmw(&mut probe, value, alias);
                if probe & 1 != 0 {
                    self.regs.clear();
                    self.isr = 0;
                }
            }
            RNG_IMR_OFFSET | TRNG_CONFIG_OFFSET | RND_SOURCE_ENABLE_OFFSET => {
                let stored = self.regs.entry(offset).or_insert(0);
                super::apply_alias_rmw(stored, value, alias);
            }
            _ => {
                let stored = self.regs.entry(offset).or_insert(0);
                super::apply_alias_rmw(stored, value, alias);
            }
        }
    }
}

impl Default for Trng {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_out_reads_are_monotonically_increasing() {
        let mut t = Trng::new();
        let a = t.read32(EHR_DATA0_OFFSET);
        let b = t.read32(EHR_DATA0_OFFSET);
        let c = t.read32(EHR_DATA0_OFFSET);
        assert_eq!(a, 0);
        assert_eq!(b, 1);
        assert_eq!(c, 2);
        // Continues across many reads.
        for expected in 3..20u32 {
            assert_eq!(t.read32(EHR_DATA0_OFFSET), expected);
        }
    }

    #[test]
    fn status_is_always_ready() {
        let mut t = Trng::new();
        // TRNG_VALID.EHR_VALID == 1 immediately.
        assert_eq!(t.read32(TRNG_VALID_OFFSET) & EHR_VALID_BIT, EHR_VALID_BIT);
        // After draining several words, still ready.
        for _ in 0..8 {
            let _ = t.read32(EHR_DATA0_OFFSET);
        }
        assert_eq!(t.read32(TRNG_VALID_OFFSET) & EHR_VALID_BIT, EHR_VALID_BIT);
        // Write to TRNG_VALID is ignored (RO).
        t.write32(TRNG_VALID_OFFSET, 0, 0);
        assert_eq!(t.read32(TRNG_VALID_OFFSET) & EHR_VALID_BIT, EHR_VALID_BIT);
    }

    #[test]
    fn sw_reset_reads_zero_and_clears_registers() {
        let mut t = Trng::new();
        t.write32(RND_SOURCE_ENABLE_OFFSET, 1, 0);
        t.write32(TRNG_CONFIG_OFFSET, 3, 0);
        // The A4 bootrom writes 1 and reads it straight back as its
        // loop counter seed; silicon returns 0.
        t.write32(TRNG_SW_RESET_OFFSET, 1, 0);
        assert_eq!(t.read32(TRNG_SW_RESET_OFFSET), 0);
        assert_eq!(t.read32(RND_SOURCE_ENABLE_OFFSET), 0);
        assert_eq!(t.read32(TRNG_CONFIG_OFFSET), 0);
        // Writing 0 is not a reset.
        t.write32(TRNG_CONFIG_OFFSET, 2, 0);
        t.write32(TRNG_SW_RESET_OFFSET, 0, 0);
        assert_eq!(t.read32(TRNG_CONFIG_OFFSET), 2);
    }

    #[test]
    fn isr_ehr_valid_follows_source_and_icr() {
        let mut t = Trng::new();
        // Source off: nothing collected.
        assert_eq!(t.read32(TRNG_ISR_OFFSET), 0);
        // Bootrom loop body: enable, clear ICR, poll BUSY, read EHR.
        t.write32(RND_SOURCE_ENABLE_OFFSET, 0xff, 0);
        t.write32(TRNG_ICR_OFFSET, 0xff, 0);
        assert_eq!(t.read32(TRNG_BUSY_OFFSET), 0);
        let _ = t.read32(EHR_DATA0_OFFSET);
        // Loop exit: source off, then the bootrom's assertion.
        t.write32(RND_SOURCE_ENABLE_OFFSET, 0, 0);
        assert_eq!(t.read32(TRNG_ISR_OFFSET), ISR_EHR_VALID);
        // ICR is write-1-to-clear and reads 0; ISR ignores writes.
        t.write32(TRNG_ISR_OFFSET, 0, 0);
        assert_eq!(t.read32(TRNG_ISR_OFFSET), ISR_EHR_VALID);
        t.write32(TRNG_ICR_OFFSET, ISR_EHR_VALID, 0);
        assert_eq!(t.read32(TRNG_ISR_OFFSET), 0);
        assert_eq!(t.read32(TRNG_ICR_OFFSET), 0);
        // SW reset clears it too.
        t.write32(RND_SOURCE_ENABLE_OFFSET, 1, 0);
        assert_eq!(t.read32(TRNG_ISR_OFFSET), ISR_EHR_VALID);
        t.write32(TRNG_SW_RESET_OFFSET, 1, 0);
        assert_eq!(t.read32(TRNG_ISR_OFFSET), 0);
    }

    #[test]
    fn all_ehr_words_are_read_only_data() {
        let mut t = Trng::new();
        for off in (EHR_DATA0_OFFSET..=EHR_DATA5_OFFSET).step_by(4) {
            t.write32(off, 0xdead_beef, 0);
        }
        let words: Vec<u32> = (EHR_DATA0_OFFSET..=EHR_DATA5_OFFSET)
            .step_by(4)
            .map(|off| t.read32(off))
            .collect();
        assert_eq!(words, vec![0, 1, 2, 3, 4, 5]);
        assert_eq!(t.read32(TRNG_BUSY_OFFSET), 0);
    }
}
