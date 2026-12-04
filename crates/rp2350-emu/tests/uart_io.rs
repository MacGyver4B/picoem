//! UART output and input for the host (`Emulator::uart_take_output`,
//! `Emulator::uart_send`) with a pico-sdk image booted via the A4 bootrom.
//! `roms/rp2350/sdk_uart.bin` (source in `roms/rp2350/sdk_uart/`): stdio on
//! UART0 with a polling echo, UART1 received by interrupt (RX + receive
//! timeout).

use rp2350_emu::{BOOTROM_A4, Config, Emulator, EmulatorBuilder};

fn wait_for(emu: &mut Emulator, out: &mut String, want: &str, limit: u64) {
    let end = emu.cycles() + limit;
    while !out.contains(want) {
        assert!(emu.cycles() < end, "no {want:?} in {out:?}");
        emu.run(1024).unwrap();
        out.push_str(&String::from_utf8_lossy(&emu.uart_take_output(0)));
    }
}

fn run(pad_model: bool) {
    let mut emu = EmulatorBuilder::new(Config::default())
        .pad_model(pad_model)
        .peripheral_quantum(64)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../roms/rp2350/sdk_uart.bin"),
        )
        .unwrap(),
    );
    emu.reset();
    let mut out = String::new();
    wait_for(&mut emu, &mut out, "sdk_uart ready\r\n", 30_000_000);
    // 115200 baud: 10 bits ≈ 87 µs ≈ 13 000 cycles per byte at 150 MHz
    let start = emu.cycles();
    emu.uart_send(0, b"hello, pet");
    wait_for(&mut emu, &mut out, "HELLO, PET", 5_000_000);
    let cycles = emu.cycles() - start;
    assert!(
        cycles > 10 * 13_000,
        "echo faster than the line allows: {cycles} cycles"
    );
    // UART1 by interrupt: 3 bytes stay below the RX level, only the
    // receive timeout reports them
    emu.uart_send(1, b"abc");
    wait_for(&mut emu, &mut out, "[abc]", 5_000_000);
    // 20 bytes: RX level interrupts plus the timeout for the rest
    emu.uart_send(1, b"0123456789ABCDEFGHIJ");
    wait_for(&mut emu, &mut out, "J]", 10_000_000);
    let tail = &out[out.find("[abc]").unwrap() + 5..];
    let joined: String = tail.chars().filter(|c| *c != '[' && *c != ']').collect();
    assert_eq!(
        joined, "0123456789ABCDEFGHIJ",
        "pad model {pad_model}: {out:?}"
    );
}

#[test]
fn sdk_uart_stdio_echo_and_rx_interrupts() {
    run(false);
}

#[test]
fn sdk_uart_with_pad_model() {
    run(true);
}
