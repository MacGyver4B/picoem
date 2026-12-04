//! Debug interface (breakpoints, watchpoints, semihosting) with a
//! pico-sdk image booted via the A4 bootrom.
//! `roms/rp2350/sdk_debug.bin` (source in `roms/rp2350/sdk_debug/`)
//! prints through `pico_stdio_semihosting`, calls `marker(1..5)` (adds to
//! `counter`, toggles GPIO 25 through SIO GPIO_OUT_XOR) and leaves with
//! SYS_EXIT_EXTENDED(0x2A). Observing must not change the run: the exit
//! happens at exactly the same core cycle with or without debug points.

use std::cell::RefCell;
use std::rc::Rc;

use rp2350_emu::debug::{
    BreakAction, DebugCtx, DebugHost, StopReason, WatchAction, WatchHit, WatchKind,
};
use rp2350_emu::{BOOTROM_A4, Config, Emulator, EmulatorBuilder};

const SCRATCH0: u32 = 0x400D_800C;
const SIO_GPIO_OUT_XOR: u32 = 0xD000_0028;

fn boot() -> (Emulator, u32, u32) {
    let mut emu = EmulatorBuilder::new(Config::default())
        .semihosting(true)
        .build()
        .unwrap();
    emu.load_bootrom(BOOTROM_A4);
    emu.load_flash(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../roms/rp2350/sdk_debug.bin"),
        )
        .unwrap(),
    );
    emu.reset();
    while emu.bus.read32(SCRATCH0 + 4, 0) == 0 {
        assert!(emu.cycles() < 30_000_000, "main() not reached");
        emu.run(1024).unwrap();
    }
    let marker = emu.bus.read32(SCRATCH0, 0) & !1;
    let counter = emu.bus.read32(SCRATCH0 + 4, 0);
    emu.bus.write32(SCRATCH0 + 8, 1, 0);
    (emu, marker, counter)
}

/// Run to SYS_EXIT; returns (core 0 cycle at exit, number of early stops).
fn run_to_exit(
    emu: &mut Emulator,
    on_stop: &mut dyn FnMut(&mut Emulator, StopReason),
) -> (u64, u32) {
    let mut stops = 0;
    loop {
        assert!(
            emu.cycles() < 60_000_000,
            "no SYS_EXIT: pc {:08x} halted {} out {:?} scratch2 {}",
            emu.debug_ctx().reg(0, 15),
            emu.core(0).is_halted(),
            String::from_utf8_lossy(&emu.semihost_take_output()),
            emu.bus.read32(SCRATCH0 + 8, 0)
        );
        emu.run(4096).unwrap();
        match emu.debug_take_stop() {
            None => {}
            Some(StopReason::SemihostExit { core, code }) => {
                assert_eq!((core, code), (0, 0x2A));
                return (emu.debug_ctx().core_cycles(0), stops);
            }
            Some(s) => {
                stops += 1;
                on_stop(emu, s);
            }
        }
    }
}

#[derive(Default)]
struct Log {
    text: Vec<u8>,
    marker_args: Vec<u32>,
    marker_cycles: Vec<u64>,
    counter_writes: Vec<u32>,
    gpio_xor_writes: Vec<(u32, u8)>,
    halt_at: Option<u32>,
}

struct Host(Rc<RefCell<Log>>, u32);

impl DebugHost for Host {
    fn breakpoint(&mut self, ctx: &mut DebugCtx<'_>, core: usize, pc: u32) -> BreakAction {
        assert_eq!(pc, self.1);
        let mut l = self.0.borrow_mut();
        let arg = ctx.reg(core, 0);
        // reading memory and registers must not disturb anything
        assert!(ctx.read32(core, 0x2000_0000).is_some());
        l.marker_args.push(arg);
        l.marker_cycles.push(ctx.core_cycles(core));
        if l.halt_at == Some(arg) {
            l.halt_at = None;
            BreakAction::Halt
        } else {
            BreakAction::Continue
        }
    }
    fn watchpoint(&mut self, _ctx: &mut DebugCtx<'_>, hit: &WatchHit) -> WatchAction {
        assert!(hit.write);
        let mut l = self.0.borrow_mut();
        if hit.addr == SIO_GPIO_OUT_XOR {
            l.gpio_xor_writes.push((hit.value, hit.width));
        } else {
            l.counter_writes.push(hit.value);
        }
        WatchAction::Continue
    }
    fn semihost_output(&mut self, _core: usize, text: &[u8]) {
        self.0.borrow_mut().text.extend_from_slice(text);
    }
}

#[test]
fn observing_costs_no_emulated_time() {
    // reference: semihosting only, output collected without a host
    let (mut emu, _, _) = boot();
    let (ref_cycles, stops) = run_to_exit(&mut emu, &mut |_, s| panic!("{s:?}"));
    assert_eq!(stops, 0);
    let text = String::from_utf8(emu.semihost_take_output()).unwrap();
    assert_eq!(text, "sdk_debug ready\r\nsum 15\r\n");

    // breakpoint + two watchpoints, all answered with Continue
    let (mut emu, marker, counter) = boot();
    let log = Rc::new(RefCell::new(Log::default()));
    emu.debug_set_host(Box::new(Host(log.clone(), marker)));
    emu.debug_break_add(0, marker);
    emu.debug_watch_add(counter, 4, WatchKind::Write);
    emu.debug_watch_add(SIO_GPIO_OUT_XOR, 4, WatchKind::Write);
    let (cycles, stops) = run_to_exit(&mut emu, &mut |_, s| panic!("{s:?}"));
    assert_eq!(stops, 0);
    assert_eq!(
        cycles, ref_cycles,
        "breakpoints/watchpoints changed the timing"
    );
    let l = log.borrow();
    assert_eq!(String::from_utf8_lossy(&l.text), text);
    assert_eq!(l.marker_args, [1, 2, 3, 4, 5]);
    assert_eq!(l.counter_writes, [1, 3, 6, 10, 15]);
    assert_eq!(l.gpio_xor_writes, vec![(1 << 25, 4); 5]);
    assert!(l.marker_cycles.windows(2).all(|w| w[0] < w[1]));
}

#[test]
fn breakpoint_halt_and_resume() {
    let (mut emu, _, _) = boot();
    let (ref_cycles, _) = run_to_exit(&mut emu, &mut |_, s| panic!("{s:?}"));

    let (mut emu, marker, counter) = boot();
    let log = Rc::new(RefCell::new(Log {
        halt_at: Some(3),
        ..Default::default()
    }));
    emu.debug_set_host(Box::new(Host(log.clone(), marker)));
    emu.debug_break_add(0, marker);
    let mut halted_at = None;
    let (cycles, stops) = run_to_exit(&mut emu, &mut |emu, s| {
        assert_eq!(
            s,
            StopReason::Breakpoint {
                core: 0,
                pc: marker
            }
        );
        let mut ctx = emu.debug_ctx();
        assert_eq!(ctx.reg(0, 15), marker, "stopped in front of marker()");
        assert_eq!(ctx.reg(0, 0), 3);
        assert_eq!(ctx.read32(0, counter), Some(1 + 2), "marker(3) not run yet");
        halted_at = Some(ctx.core_cycles(0));
    });
    assert_eq!(stops, 1);
    assert_eq!(halted_at, Some(log.borrow().marker_cycles[2]));
    assert_eq!(
        log.borrow().marker_args,
        [1, 2, 3, 4, 5],
        "resumed without a second hit"
    );
    assert_eq!(cycles, ref_cycles, "halting changed the timing");
}

#[test]
fn watchpoint_without_host_halts_after_the_access() {
    let (mut emu, _, counter) = boot();
    emu.debug_watch_add(counter, 4, WatchKind::ReadWrite);
    let mut seen = Vec::new();
    run_to_exit(&mut emu, &mut |emu, s| {
        let StopReason::Watchpoint(hit) = s else {
            panic!("{s:?}")
        };
        assert_eq!(hit.addr, counter);
        let now = emu.debug_ctx().read32(0, counter).unwrap();
        if hit.write {
            assert_eq!(now, hit.value, "write already done when halted");
        }
        seen.push((hit.write, hit.value));
    });
    // marker: read counter, write counter+n; printf reads it once more
    let writes: Vec<u32> = seen.iter().filter(|h| h.0).map(|h| h.1).collect();
    assert_eq!(writes, [1, 3, 6, 10, 15]);
    assert_eq!(seen.iter().filter(|h| !h.0).count(), 6);
}

#[test]
fn debug_reads_have_no_side_effects() {
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    // core 1 → core 0 FIFO: FIFO_WR as core 1, FIFO_ST.VLD seen by core 0
    emu.bus.write32(0xD000_0054, 0xCAFE_F00D, 1);
    let mut ctx = emu.debug_ctx();
    for _ in 0..3 {
        assert_eq!(
            ctx.read32(0, 0xD000_0058),
            Some(0xCAFE_F00D),
            "FIFO_RD peeked"
        );
    }
    // spinlock 0: reading it would claim it
    assert_eq!(ctx.read32(0, 0xD000_0100), None);
    assert_eq!(
        ctx.read32(0, 0xD000_005C).unwrap() & 1,
        0,
        "SPINLOCK_ST untouched"
    );
    // SYST_CSR clears COUNTFLAG on read
    assert_eq!(ctx.read32(0, 0xE000_E010), None);
    // memory round trip without bus timing
    ctx.write32(0, 0x2000_1000, 0x1234_5678);
    assert_eq!(ctx.read32(0, 0x2000_1000), Some(0x1234_5678));
    assert_eq!(ctx.read8(0, 0x2000_1001), Some(0x56));
    drop(ctx);
    assert_eq!(
        emu.bus.read32(0xD000_0050, 0) & 1,
        1,
        "FIFO_ST.VLD still set"
    );
    assert_eq!(
        emu.bus.read32(0xD000_0058, 0),
        0xCAFE_F00D,
        "value still there"
    );
}
