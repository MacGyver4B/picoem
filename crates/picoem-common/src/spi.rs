//! Off-chip SPI device interface, shared by the chip crates (which drive
//! it from their PL022 model) and `picoem-devices` (which implements it,
//! e.g. the SD card).
//!
//! The chip calls [`SpiDevice::select`] whenever the level of the device's
//! chip-select pin changes (CS is active low; firmware usually drives it
//! as a plain GPIO), and [`SpiDevice::transfer`] once per frame shifted
//! while the device is selected — at the programmed baud rate, whether
//! the data register is fed by the CPU or by DMA. While deselected the
//! chip sees MISO high (all ones).

/// An SPI target on one PL022 (master mode).
pub trait SpiDevice: Send {
    /// Chip select changed: `true` = selected (CS pin low).
    fn select(&mut self, selected: bool);
    /// One frame while selected: `mosi` is the frame the master shifts
    /// out (low `bits` bits, 4..=16), the return value is MISO.
    fn transfer(&mut self, mosi: u16, bits: u8) -> u16;
}
