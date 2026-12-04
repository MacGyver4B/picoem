//! Opt-in GPIO pad model (`EmulatorBuilder::pad_model(true)`).
//!
//! Without it, SIO and PIO outputs reach the pins unconditionally (the
//! historical picoem behaviour). With it, each pin follows the RP2350
//! datapath (datasheet §9.4, §9.11):
//!
//! 1. `IO_BANK0 GPIOn_CTRL.FUNCSEL` picks the driver: 5 = SIO, 6/7/8 =
//!    PIO0/1/2. Other functions (UART, SPI, …) and NULL (0x1F, reset)
//!    drive nothing — those peripherals have no pin model.
//! 2. `OUTOVER` / `OEOVER` (normal / invert / low / high) apply.
//! 3. The pad: `OD` disables the output driver; `ISO` (set at reset)
//!    latches output and output enable at their last value and blocks
//!    the input; `IE` (0 at reset) gates the input; `PUE`/`PDE` pull an
//!    undriven pin up/down, both set = bus keeper.
//! 4. The input to SIO/PIO is the pad level AND IE AND NOT ISO, then
//!    `INOVER`.
//!
//! External stimulus (`gpio_external_*`) still wins over the chip's own
//! driver on the pad level, as before. The masks are rebuilt only when an
//! IO_BANK0 CTRL or PADS_BANK0 register was written.

use super::io_bank0::IoBank0Regs;
use super::pads_bank0::{PAD_IE, PAD_ISO, PAD_OD, PAD_PDE, PAD_PUE, PadsBank0Regs};

/// FUNCSEL values that route a pin driver.
const FUNC_SIO: u32 = 5;
const FUNC_PIO0: u32 = 6;

/// Bit masks over GPIO 0..47 derived from IO_BANK0 / PADS_BANK0.
#[derive(Clone, Copy, Default, Debug)]
pub struct PadMasks {
    /// Pins whose FUNCSEL selects SIO, PIO0, PIO1, PIO2.
    pub sel: [u64; 4],
    pub out_xor: u64,
    pub out_force: u64,
    pub out_val: u64,
    pub oe_xor: u64,
    pub oe_force: u64,
    pub oe_val: u64,
    pub in_xor: u64,
    pub in_force: u64,
    pub in_val: u64,
    pub od: u64,
    pub iso: u64,
    pub ie: u64,
    pub pue: u64,
    pub pde: u64,
    /// Generations the masks were built from.
    gen_io: u32,
    gen_pads: u32,
    valid: bool,
}

/// Override field (2 bits) → (xor, force, value) contribution.
#[inline]
fn apply_over(field: u32, bit: u64, xor: &mut u64, force: &mut u64, val: &mut u64) {
    match field {
        1 => *xor |= bit,
        2 => *force |= bit,
        3 => {
            *force |= bit;
            *val |= bit;
        }
        _ => {}
    }
}

impl PadMasks {
    /// Rebuild if IO_BANK0 or PADS_BANK0 changed since the last build.
    #[inline]
    pub fn refresh(&mut self, io: &IoBank0Regs, pads: &PadsBank0Regs) {
        if self.valid && self.gen_io == io.generation && self.gen_pads == pads.generation {
            return;
        }
        *self = Self::build(io, pads);
    }

    pub fn build(io: &IoBank0Regs, pads: &PadsBank0Regs) -> Self {
        let mut m = Self::default();
        for pin in 0..super::io_bank0::GPIO_COUNT {
            let bit = 1u64 << pin;
            let ctrl = io.ctrl(pin);
            let func = ctrl & 0x1F;
            if (FUNC_SIO..=FUNC_PIO0 + 2).contains(&func) {
                m.sel[(func - FUNC_SIO) as usize] |= bit;
            }
            apply_over(
                (ctrl >> 12) & 3,
                bit,
                &mut m.out_xor,
                &mut m.out_force,
                &mut m.out_val,
            );
            apply_over(
                (ctrl >> 14) & 3,
                bit,
                &mut m.oe_xor,
                &mut m.oe_force,
                &mut m.oe_val,
            );
            apply_over(
                (ctrl >> 16) & 3,
                bit,
                &mut m.in_xor,
                &mut m.in_force,
                &mut m.in_val,
            );
            let pad = pads.pad(pin);
            let flag = |b: u32| if pad & b != 0 { bit } else { 0 };
            m.od |= flag(PAD_OD);
            m.iso |= flag(PAD_ISO);
            m.ie |= flag(PAD_IE);
            m.pue |= flag(PAD_PUE);
            m.pde |= flag(PAD_PDE);
        }
        m.gen_io = io.generation;
        m.gen_pads = pads.generation;
        m.valid = true;
        m
    }
}

/// Pin state carried between updates (ISO latch, bus keeper).
#[derive(Clone, Copy, Default, Debug)]
pub struct PadState {
    /// Last pad level (what an external observer sees).
    pub level: u64,
    /// Latched output / output-enable for isolated pads.
    pub held_out: u64,
    pub held_drive: u64,
}

/// Inputs to one pad-model evaluation (bit n = GPIO n).
pub struct PadInputs {
    /// Per driver (SIO, PIO0, PIO1, PIO2): output value and enable.
    pub out: [u64; 4],
    pub oe: [u64; 4],
    pub ext_mask: u64,
    pub ext_val: u64,
}

/// Result: `input` goes to SIO GPIO_IN / PIO; `level` is the pad.
pub struct PadOutputs {
    pub input: u64,
    pub to_pad_out: u64,
    pub to_pad_oe: u64,
    pub from_pad: u64,
}

/// Evaluate the pad datapath for all pins.
#[inline]
pub fn evaluate(m: &PadMasks, st: &mut PadState, i: &PadInputs) -> PadOutputs {
    let mut out = 0;
    let mut oe = 0;
    for k in 0..4 {
        out |= i.out[k] & m.sel[k];
        oe |= i.oe[k] & m.sel[k];
    }
    let out = ((out ^ m.out_xor) & !m.out_force) | m.out_val;
    let oe = ((oe ^ m.oe_xor) & !m.oe_force) | m.oe_val;
    // ISO latches what the pad last saw from the core.
    let pad_out = (out & !m.iso) | (st.held_out & m.iso);
    let drive = ((oe & !m.od) & !m.iso) | (st.held_drive & m.iso);
    st.held_out = pad_out;
    st.held_drive = drive;
    let keeper = m.pue & m.pde & st.level;
    let pull = (m.pue & !m.pde) | keeper;
    let own = (drive & pad_out) | (!drive & pull);
    let level = (i.ext_val & i.ext_mask) | (own & !i.ext_mask);
    st.level = level;
    let from_pad = level & m.ie & !m.iso;
    let input = ((from_pad ^ m.in_xor) & !m.in_force) | m.in_val;
    PadOutputs {
        input,
        to_pad_out: out,
        to_pad_oe: oe,
        from_pad,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn regs() -> (IoBank0Regs, PadsBank0Regs) {
        (IoBank0Regs::new(), PadsBank0Regs::new())
    }
    fn ctrl(pin: u32) -> u32 {
        pin * 8 + 4
    }
    fn pad(pin: u32) -> u32 {
        4 + pin * 4
    }
    fn eval(
        io: &IoBank0Regs,
        pads: &PadsBank0Regs,
        st: &mut PadState,
        sio_out: u64,
        sio_oe: u64,
    ) -> PadOutputs {
        let m = PadMasks::build(io, pads);
        evaluate(
            &m,
            st,
            &PadInputs {
                out: [sio_out, 0, 0, 0],
                oe: [sio_oe, 0, 0, 0],
                ext_mask: 0,
                ext_val: 0,
            },
        )
    }

    #[test]
    fn reset_state_drives_nothing() {
        let (io, pads) = regs();
        let mut st = PadState::default();
        let o = eval(&io, &pads, &mut st, !0, !0);
        assert_eq!(st.level, 0, "FUNCSEL NULL + ISO: no pin driven");
        assert_eq!(o.input, 0);
    }

    #[test]
    fn sdk_gpio_init_sequence_drives_pin() {
        // gpio_set_function(3, SIO): IE=1, OD=0, FUNCSEL=5, then ISO=0.
        let (mut io, mut pads) = regs();
        let mut st = PadState::default();
        pads.write32(pad(3), 0x40, 2);
        io.write32(ctrl(3), 5, 0);
        // still isolated: output latched at reset (undriven, pull-down)
        let o = eval(&io, &pads, &mut st, 1 << 3, 1 << 3);
        assert_eq!(st.level & (1 << 3), 0);
        assert_eq!(o.to_pad_out & (1 << 3), 1 << 3, "OUTTOPAD sees SIO");
        pads.write32(pad(3), 0x100, 3); // BITCLR ISO
        let o = eval(&io, &pads, &mut st, 1 << 3, 1 << 3);
        assert_eq!(st.level & (1 << 3), 1 << 3);
        assert_eq!(o.input & (1 << 3), 1 << 3, "IE=1 reads the pin back");
    }

    #[test]
    fn wrong_funcsel_does_not_drive() {
        let (mut io, mut pads) = regs();
        let mut st = PadState::default();
        pads.write32(pad(0), 0x40, 0); // IE, no ISO, no pulls
        io.write32(ctrl(0), 2, 0); // UART
        eval(&io, &pads, &mut st, 1, 1);
        assert_eq!(st.level & 1, 0);
    }

    #[test]
    fn iso_latches_last_output() {
        let (mut io, mut pads) = regs();
        let mut st = PadState::default();
        pads.write32(pad(1), 0x40, 0);
        io.write32(ctrl(1), 5, 0);
        eval(&io, &pads, &mut st, 2, 2);
        assert_eq!(st.level & 2, 2);
        pads.write32(pad(1), 0x100, 2); // set ISO
        eval(&io, &pads, &mut st, 0, 2);
        assert_eq!(st.level & 2, 2, "pad holds the latched high");
    }

    #[test]
    fn pulls_od_and_overrides() {
        let (mut io, mut pads) = regs();
        let mut st = PadState::default();
        // pin 2: pull-up, SIO, OD set → undriven, pulled high
        pads.write32(pad(2), 0x40 | 0x80 | 0x08, 0);
        io.write32(ctrl(2), 5, 0);
        // pin 4: OUTOVER = invert
        pads.write32(pad(4), 0x40, 0);
        io.write32(ctrl(4), 5 | (1 << 12), 0);
        // pin 5: INOVER = high, pad driven low
        pads.write32(pad(5), 0x40, 0);
        io.write32(ctrl(5), 5 | (3 << 16), 0);
        let o = eval(&io, &pads, &mut st, 0, (1 << 2) | (1 << 4) | (1 << 5));
        assert_eq!(st.level & (1 << 2), 1 << 2);
        assert_eq!(st.level & (1 << 4), 1 << 4);
        assert_eq!(st.level & (1 << 5), 0);
        assert_eq!(o.input & (1 << 5), 1 << 5);
        // pin 6: both pulls = keeper; IE=0 → input 0 even when high
        pads.write32(pad(6), 0x0C, 0);
        st.level |= 1 << 6;
        let o = eval(&io, &pads, &mut st, 0, 0);
        assert_eq!(st.level & (1 << 6), 1 << 6);
        assert_eq!(o.input & (1 << 6), 0);
    }
}
