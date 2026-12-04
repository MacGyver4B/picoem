//! Debug interface: breakpoints, watchpoints and ARM semihosting for the
//! Serial runtime, observed without spending emulated time.
//!
//! * **Breakpoints** ([`Emulator::debug_break_add`]) per core and address.
//!   Before the core executes the instruction at that address the host's
//!   [`DebugHost::breakpoint`] runs; it answers [`BreakAction::Continue`],
//!   [`BreakAction::Remove`] (continue and delete it) or
//!   [`BreakAction::Halt`]: `run()`/`step()` return at once with the core
//!   still in front of that instruction; the next `run()` executes it
//!   without hitting the breakpoint again.
//! * **Watchpoints** ([`Emulator::debug_watch_add`]) on address ranges for
//!   reads, writes or both, including peripheral and PPB registers. Every
//!   data access by a core in range calls [`DebugHost::watchpoint`] after
//!   the instruction that made it (address, width, value — the new value
//!   for writes —, core, PC); [`WatchAction::Halt`] stops after that
//!   instruction. Instruction fetches and DMA are not watched.
//! * **Semihosting** ([`EmulatorBuilder::semihosting`]): `BKPT 0xAB` with
//!   SYS_WRITEC / SYS_WRITE0 / SYS_WRITE (handles 1 and 2) hands text to
//!   [`DebugHost::semihost_output`] (or [`Emulator::semihost_take_output`]
//!   without a host) and continues; SYS_ISTTY, SYS_CLOCK, SYS_TIME,
//!   SYS_ERRNO, SYS_HEAPINFO and SYS_EXIT(_EXTENDED) are answered by
//!   picoem; every other operation (files) goes to
//!   [`DebugHost::semihost_call`]. Without semihosting, `BKPT` halts the
//!   core as before.
//!
//! * **Pin capture** ([`Emulator::debug_pin_trace`]): a logic analyser
//!   on a GPIO mask. Every level change reaches [`DebugHost::pin_change`]
//!   (or [`Emulator::debug_take_pin_changes`] without a host) with the
//!   cycle, the masked levels before/after and the cause (SIO, PIOn/SMm,
//!   external stimulus, pad). PIO-driven changes are timed to the PIO
//!   cycle; SIO and external changes to the update point of the pins
//!   (each quantum, as in the model). Capturing changes nothing: the PIO
//!   still steps cycle by cycle, pins are evaluated read-only in between.
//!
//! Callbacks run synchronously between instructions: no emulated cycle
//! passes, peripherals do not tick. Through [`DebugCtx`] the host reads
//! and writes registers and memory without side effects on peripherals
//! (FIFO data registers are peeked, registers whose read has side effects
//! answer `None`).
//!
//! Cost: with no breakpoint, watchpoint or host the quantum loop is the
//! unchanged fast path; data accesses check one flag per core.
//!
//! [`Emulator::debug_pin_trace`]: crate::Emulator::debug_pin_trace
//! [`Emulator::debug_take_pin_changes`]: crate::Emulator::debug_take_pin_changes
//! [`Emulator::debug_break_add`]: crate::Emulator::debug_break_add
//! [`Emulator::debug_watch_add`]: crate::Emulator::debug_watch_add
//! [`Emulator::semihost_take_output`]: crate::Emulator::semihost_take_output
//! [`EmulatorBuilder::semihosting`]: crate::EmulatorBuilder::semihosting

use crate::bus::Bus;
use crate::core::CortexM33;

/// Answer of [`DebugHost::breakpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BreakAction {
    /// Execute the instruction and go on.
    Continue,
    /// Stop: `run()` returns, the core stays in front of the instruction.
    Halt,
    /// Delete this breakpoint and go on.
    Remove,
}

/// Answer of [`DebugHost::watchpoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WatchAction {
    Continue,
    /// Stop after the instruction that made the access.
    Halt,
}

/// Which accesses a watchpoint reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WatchKind {
    Read,
    Write,
    ReadWrite,
}

/// One watched access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WatchHit {
    pub core: usize,
    /// Address of the instruction that made the access.
    pub pc: u32,
    pub addr: u32,
    /// 1, 2 or 4 bytes.
    pub width: u8,
    /// Value read, or the value written.
    pub value: u32,
    pub write: bool,
}

/// Who changed a pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PinCause {
    /// SIO GPIO output / output enable (CPU).
    Sio,
    /// A PIO state machine (block 0..2, SM 0..3): SET/OUT/MOV or side-set.
    Pio { block: u8, sm: u8 },
    /// External stimulus (`gpio_external_*`, e.g. psd2sim's inputs).
    External,
    /// No driver: pull-up/-down, bus keeper, isolation, function change.
    Pad,
}

/// One pin-level change (all pins changed by the same cause at the same
/// cycle).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinChange {
    /// Master cycle at which the new level applies.
    pub cycle: u64,
    /// The pins that changed (bit n = GPIO n).
    pub pins: u64,
    /// Levels of the traced pins before and after (bit n = GPIO n).
    pub before: u64,
    pub after: u64,
    pub cause: PinCause,
}

/// Why the last `run()`/`step()` stopped early.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopReason {
    Breakpoint {
        core: usize,
        pc: u32,
    },
    Watchpoint(WatchHit),
    /// SYS_EXIT / SYS_EXIT_EXTENDED (the core is halted).
    SemihostExit {
        core: usize,
        code: u32,
    },
    /// [`DebugHost::semihost_call`] asked to stop.
    Semihost {
        core: usize,
        op: u32,
    },
}

/// Host side of the debug interface. All methods have defaults, so a
/// host implements only what it needs.
pub trait DebugHost {
    fn breakpoint(&mut self, _ctx: &mut DebugCtx<'_>, _core: usize, _pc: u32) -> BreakAction {
        BreakAction::Halt
    }
    fn watchpoint(&mut self, _ctx: &mut DebugCtx<'_>, _hit: &WatchHit) -> WatchAction {
        WatchAction::Continue
    }
    /// Text from SYS_WRITEC / SYS_WRITE0 / SYS_WRITE (fd 1 or 2).
    fn semihost_output(&mut self, _core: usize, _text: &[u8]) {}
    /// A traced pin changed (see [`crate::Emulator::debug_pin_trace`]).
    fn pin_change(&mut self, _change: &PinChange) {}
    /// Any other semihosting operation (`op` = r0, `arg` = r1, a pointer
    /// to the parameter block for most operations). Return the value for
    /// r0; `None` answers -1 (unsupported). `ctx.halt()` stops `run()`.
    fn semihost_call(
        &mut self,
        _ctx: &mut DebugCtx<'_>,
        _core: usize,
        _op: u32,
        _arg: u32,
    ) -> Option<u32> {
        None
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct WatchRange {
    pub start: u32,
    pub end: u32, // inclusive
    pub kind: WatchKind,
}

impl WatchRange {
    #[inline]
    pub fn matches(&self, addr: u32, width: u8, write: bool) -> bool {
        let last = addr.wrapping_add(width as u32 - 1);
        let kind_ok = match self.kind {
            WatchKind::Read => !write,
            WatchKind::Write => write,
            WatchKind::ReadWrite => true,
        };
        kind_ok && addr <= self.end && last >= self.start
    }
}

/// Breakpoints, watchpoints, host and stop state of an `Emulator`.
#[derive(Default)]
pub(crate) struct DebugState {
    pub breaks: [Vec<u32>; 2],
    pub watches: Vec<(u32, WatchRange)>,
    pub next_watch_id: u32,
    pub host: Option<Box<dyn DebugHost>>,
    /// Core may execute the instruction at this PC once without hitting
    /// its breakpoint (after Continue, or resuming after Halt).
    pub skip: [Option<u32>; 2],
    pub stop: Option<StopReason>,
    pub halt_now: bool,
    /// Target of a quantum cut short by a stop; the next step resumes it.
    pub resume_target: Option<u64>,
    /// Semihosting output collected without a host.
    pub semihost_out: Vec<u8>,
    /// Pin capture: traced GPIOs (0 = off), last reported levels, and the
    /// SIO drive applied at the last pin update (mid-quantum previews use
    /// it, since SIO writes reach the pins only at that update).
    pub pin_mask: u64,
    pub pin_last: u64,
    pub pin_sio: (u64, u64),
    /// Pin changes collected without a host.
    pub pin_changes: Vec<PinChange>,
}

impl DebugState {
    /// Breakpoints (or a host for semihosting calls) need the
    /// per-instruction debug loop.
    #[inline]
    pub fn needs_slow_path(&self) -> bool {
        !self.breaks[0].is_empty() || !self.breaks[1].is_empty() || !self.watches.is_empty()
    }
}

/// Access to the emulator state inside a callback. No emulated time
/// passes while it exists.
pub struct DebugCtx<'a> {
    pub(crate) cores: &'a mut [CortexM33; 2],
    pub(crate) bus: &'a mut Bus,
    pub(crate) breaks: &'a mut [Vec<u32>; 2],
    pub(crate) halt: &'a mut bool,
    /// Master cycle count (start of the current quantum).
    pub cycles: u64,
}

impl<'a> DebugCtx<'a> {
    /// A core's full state (registers via `.regs`).
    pub fn core(&mut self, core: usize) -> &mut CortexM33 {
        &mut self.cores[core & 1]
    }
    /// That core's own cycle count (exact, unlike [`DebugCtx::cycles`]).
    pub fn core_cycles(&self, core: usize) -> u64 {
        self.cores[core & 1].cycles
    }
    /// r0..r15.
    pub fn reg(&self, core: usize, n: usize) -> u32 {
        let c = &self.cores[core & 1];
        if n == 15 {
            c.regs.pc()
        } else if n == 13 {
            c.regs.sp()
        } else {
            c.regs.r[n & 15]
        }
    }
    pub fn set_reg(&mut self, core: usize, n: usize, v: u32) {
        let c = &mut self.cores[core & 1];
        match n {
            15 => c.regs.set_pc(v & !1),
            13 => c.regs.set_sp(v),
            _ => c.regs.r[n & 15] = v,
        }
    }
    /// Stop `run()` once the callback returns (in addition to any Halt
    /// answer).
    pub fn halt(&mut self) {
        *self.halt = true;
    }
    pub fn break_add(&mut self, core: usize, addr: u32) {
        let b = &mut self.breaks[core & 1];
        if !b.contains(&(addr & !1)) {
            b.push(addr & !1);
        }
    }
    pub fn break_remove(&mut self, core: usize, addr: u32) {
        self.breaks[core & 1].retain(|&a| a != addr & !1);
    }
    /// Side-effect-free 32-bit read as seen by `core` (its own PPB and SIO
    /// registers). `None` for registers whose read changes state
    /// (spinlocks, interpolator POP, I2C clear registers, TRNG data, ...).
    pub fn read32(&mut self, core: usize, addr: u32) -> Option<u32> {
        debug_read32(&mut self.cores[core & 1], self.bus, addr & !3)
    }
    pub fn read8(&mut self, core: usize, addr: u32) -> Option<u8> {
        self.read32(core, addr & !3)
            .map(|w| (w >> ((addr & 3) * 8)) as u8)
    }
    /// Bytes from memory (side-effect free; unreadable bytes read 0).
    pub fn read_bytes(&mut self, core: usize, addr: u32, len: usize) -> Vec<u8> {
        (0..len as u32)
            .map(|i| self.read8(core, addr.wrapping_add(i)).unwrap_or(0))
            .collect()
    }
    /// NUL-terminated string (at most `max` bytes).
    pub fn read_cstr(&mut self, core: usize, addr: u32, max: usize) -> Vec<u8> {
        let mut v = Vec::new();
        for i in 0..max as u32 {
            match self.read8(core, addr.wrapping_add(i)) {
                Some(0) | None => break,
                Some(b) => v.push(b),
            }
        }
        v
    }
    /// 32-bit write. Memory is written directly (decode caches are kept
    /// coherent); a peripheral register write has its normal effect.
    /// No emulated time passes.
    pub fn write32(&mut self, core: usize, addr: u32, val: u32) {
        debug_write(&mut self.cores[core & 1], self.bus, addr, val, 4);
    }
    pub fn write8(&mut self, core: usize, addr: u32, val: u8) {
        debug_write(&mut self.cores[core & 1], self.bus, addr, val as u32, 1);
    }
    pub fn write_bytes(&mut self, core: usize, addr: u32, data: &[u8]) {
        for (i, &b) in data.iter().enumerate() {
            self.write8(core, addr.wrapping_add(i as u32), b);
        }
    }
}

/// Is `addr` a register whose read has side effects (reported as `None`
/// unless it can be peeked)?
fn read_has_side_effects(addr: u32) -> bool {
    let a = if addr >> 28 == 0x4 {
        addr & !0x3000
    } else {
        addr
    }; // strip atomic alias
    let base = a & !0xFFF;
    let off = a & 0xFFF;
    match base {
        // SIO spinlocks
        0xD000_0000 => (0x100..0x180).contains(&off),
        // I2C0/1: DATA_CMD and the CLR_* registers
        0x4009_0000 | 0x4009_8000 => off == 0x10 || (0x40..=0x6C).contains(&off) || off == 0xA8,
        // TRNG EHR data
        0x400F_0000 => (0x114..=0x128).contains(&off),
        // TIMER0/1 TIMELR latches TIMEHR
        0x400B_0000 | 0x400B_8000 => off == 0x0C,
        // ADC FIFO pops
        0x400A_0000 => off == 0x0C,
        _ => false,
    }
}

pub(crate) fn debug_read32(core: &mut CortexM33, bus: &mut Bus, addr: u32) -> Option<u32> {
    if addr >> 28 == 0xE && !Bus::is_boot_ram(addr) {
        // SYST_CSR clears COUNTFLAG when read
        if addr & 0xFFFF == 0xE010 {
            return None;
        }
        return Some(core.ppb.read32(addr));
    }
    if addr >> 28 == 0xD {
        if let Some(v) = core.sio_local_debug_read32(addr) {
            return v;
        }
    }
    if read_has_side_effects(addr) {
        return None;
    }
    if let Some(v) = bus.debug_peek_fifo32(addr, core.core_id() as usize) {
        return Some(v);
    }
    Some(bus.debug_read32(addr))
}

fn debug_write(core: &mut CortexM33, bus: &mut Bus, addr: u32, val: u32, width: u8) {
    if addr >> 28 == 0xE && !Bus::is_boot_ram(addr) {
        if width == 4 {
            core.ppb.write32(addr & !3, val);
        }
        return;
    }
    bus.debug_write(addr, val, width);
}
