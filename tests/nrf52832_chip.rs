//! A board driving the nRF52832's nRESET and P0, with UARTE0 on a link.

#![cfg(feature = "machine-nrf52832")]

mod common;

use std::sync::Arc;

use crate::common::catalog;
use rsemu_bus::uart::{LinkEnd, Side, links};
use rsemu_core::clock::GlobalTime;
use rsemu_core::host::chardev::CharDevice;
use rsemu_core::machine::{Machine, build};
use rsemu_core::space::MemAttrs;
use rsemu_core::value::Width;

const BOARD: &str = r#"
include "nrf52832-chip.machine"

machine "ble-board" {
  space ctl { width = 32 }
  object pins "nrf.gpio" { id = 6 }
  map ctl 0x50000500 size 0x300 = pins.p0

  instance ble = nrf52832(firmware = "ble-fw", link = "board-uart", spi0 = "board-spi")
  # nRESET
  wire pins.p0_7 -> ble.gpio.in0_4
  wire ble.gpio.p0_5 -> pins.in0_8
}
"#;

const BOOTS: u64 = 0x2000_0100;
const OUT: u64 = 0x5000_0504;
const IN: u64 = 0x5000_0510;
const DIR: u64 = 0x5000_0514;
const PIN_CNF: u64 = 0x5000_0700;
const RESETREAS: u64 = 0x4000_0400;
const UART: u64 = 0x4000_2000;
const MEM: &str = "ble.mem";

fn board() -> (Machine, Arc<LinkEnd>) {
    board_with_reset(r#"wire pins.p0_6 -> ble.power.nreset { pull = "up" }"#)
}

fn board_with_reset(wire: &str) -> (Machine, Arc<LinkEnd>) {
    // Count each boot in RAM, then wait for an interrupt.
    let mut image = vec![0xff; 0x100];
    image[..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x101u32.to_le_bytes());
    image.extend_from_slice(&[
        0x02, 0x48, // ldr r0, [pc, #8]
        0x01, 0x68, // ldr r1, [r0]
        0x01, 0x31, // adds r1, #1
        0x01, 0x60, // str r1, [r0]
        0x30, 0xbf, // wfi
        0xfe, 0xe7, // b .
    ]);
    image.extend_from_slice(&(BOOTS as u32).to_le_bytes());
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("ble-fw", image);
    let peer = links::open(&options.realize.hosts, "board-uart")
        .unwrap()
        .end(Side::A);
    let machine = build(
        "ble-board.machine",
        &BOARD.replace("# nRESET", wire),
        &catalog::registry().unwrap(),
        &options,
    )
    .unwrap();
    (machine, peer)
}

fn peek(m: &Machine, space: &str, at: u64) -> u64 {
    m.space(space)
        .unwrap()
        .read(at, Width::U32, MemAttrs::DEBUG)
        .unwrap()
}

fn poke(m: &Machine, space: &str, at: u64, value: u64) {
    m.space(space)
        .unwrap()
        .write(at, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap();
}

fn run(m: &mut Machine) {
    m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
}

fn release(m: &mut Machine) {
    poke(m, "ctl", OUT, (1 << 6) | (1 << 7));
    poke(m, "ctl", DIR, (1 << 6) | (1 << 7));
    run(m);
}

#[test]
fn nreset_low_at_power_on_holds_the_core_across_a_snapshot() {
    // With no pull the wire starts low. Enabling the output with OUT = 0
    // sends no edge, so the first notification comes from loading the wire.
    let wire = "wire pins.p0_6 -> ble.power.nreset";
    let (mut original, _) = board_with_reset(wire);
    poke(&original, "ctl", DIR, 1 << 6);
    run(&mut original);
    assert_eq!(peek(&original, MEM, BOOTS), 0);

    let (mut restored, _) = board_with_reset(wire);
    restored.load(&original.save().unwrap()).unwrap();
    for m in [&mut original, &mut restored] {
        run(m);
        assert_eq!(peek(m, MEM, BOOTS), 0);
        release(m);
        assert_eq!(peek(m, MEM, BOOTS), 1);
        assert_eq!(peek(m, MEM, RESETREAS), 0, "no falling edge");
    }
    assert_eq!(
        original.state_hash().unwrap(),
        restored.state_hash().unwrap()
    );
}

#[test]
fn unwired_and_high_nreset_boot_without_a_reset_reason() {
    for wire in ["", r#"wire vcc -> ble.power.nreset { pull = "up" }"#] {
        let (mut m, _) = board_with_reset(wire);
        run(&mut m);
        assert_eq!(peek(&m, MEM, BOOTS), 1);
        assert_eq!(peek(&m, MEM, RESETREAS), 0);
    }
}

#[test]
fn reset_holds_only_the_chip_and_gpio_crosses_the_board() {
    let (mut m, _) = board();
    release(&mut m);
    assert_eq!(peek(&m, MEM, BOOTS), 1);
    assert_eq!(peek(&m, MEM, 0x1000_0130), 6);
    assert_eq!(peek(&m, MEM, 0x1000_0134), 6);
    assert_eq!(peek(&m, MEM, 0xf000_0fe0), 6);
    assert_eq!(peek(&m, MEM, 0xf000_0fe8) & 0xf0, 0x50);
    poke(&m, MEM, PIN_CNF + 4 * 4, 0);
    assert_eq!(peek(&m, MEM, IN), 1 << 4);
    poke(&m, "ctl", PIN_CNF + 4 * 8, 0);
    poke(&m, MEM, DIR, 1 << 5);
    poke(&m, MEM, OUT, 1 << 5);
    assert_eq!(peek(&m, "ctl", IN), 1 << 8);

    poke(&m, MEM, RESETREAS, 1); // clear RESETPIN
    poke(&m, MEM, 0x4000_051c, 0xb1); // GPREGRET
    poke(&m, "ctl", OUT, 1 << 7); // nRESET low
    run(&mut m);
    assert_eq!(peek(&m, MEM, BOOTS), 1);
    assert_eq!(peek(&m, MEM, DIR), 0);
    assert_eq!(peek(&m, "ctl", DIR), (1 << 6) | (1 << 7));
    assert_eq!(peek(&m, "ctl", IN), 0);
    assert_eq!(peek(&m, MEM, RESETREAS), 1);
    assert_eq!(peek(&m, MEM, 0x4000_051c), 0xb1);

    let (mut restored, _) = board();
    restored.load(&m.save().unwrap()).unwrap();
    assert_eq!(m.state_hash().unwrap(), restored.state_hash().unwrap());
    for machine in [&mut m, &mut restored] {
        run(machine);
        assert_eq!(peek(machine, MEM, BOOTS), 1);
        release(machine);
        assert_eq!(peek(machine, MEM, BOOTS), 2);
    }
    assert_eq!(m.state_hash().unwrap(), restored.state_hash().unwrap());
}

#[test]
fn a_wire_that_starts_low_overrides_a_pull_up_across_load() {
    let (mut original, _) = board();
    release(&mut original);
    // Drive P0.05 low from reset, without an edge. The board has pull-ups
    // on both its wired P0.08 and the floating P0.09 next to it.
    poke(&original, MEM, DIR, 1 << 5);
    for pin in [8, 9] {
        poke(&original, "ctl", PIN_CNF + pin * 4, 0xc);
    }
    run(&mut original);
    let (mut restored, _) = board();
    restored.load(&original.save().unwrap()).unwrap();
    for m in [&original, &restored] {
        assert_eq!(peek(m, "ctl", IN) & (3 << 8), 1 << 9);
    }
    assert_eq!(
        original.state_hash().unwrap(),
        restored.state_hash().unwrap()
    );
}

#[test]
fn reset_after_load_rewinds_the_rng_to_the_same_chip_seed() {
    fn draw(m: &mut Machine) -> u64 {
        const RNG: u64 = 0x4000_d000;
        poke(m, MEM, RNG + 0x200, 1); // VALRDY_STOP
        poke(m, MEM, RNG + 0x100, 0);
        poke(m, MEM, RNG, 1); // START
        run(m);
        assert_eq!(peek(m, MEM, RNG + 0x100), 1); // VALRDY
        peek(m, MEM, RNG + 0x508)
    }

    let (mut original, _) = board();
    release(&mut original);
    let first = draw(&mut original);
    let (mut restored, _) = board();
    restored.load(&original.save().unwrap()).unwrap();
    assert_eq!(
        original.state_hash().unwrap(),
        restored.state_hash().unwrap()
    );
    assert_eq!(draw(&mut original), draw(&mut restored));
    assert_eq!(
        original.state_hash().unwrap(),
        restored.state_hash().unwrap()
    );
    for m in [&mut original, &mut restored] {
        poke(m, "ctl", OUT, 1 << 7); // assert nRESET
        run(m);
        release(m);
        assert_eq!(draw(m), first);
    }
    assert_eq!(
        original.state_hash().unwrap(),
        restored.state_hash().unwrap()
    );
}

#[test]
fn uarte_meets_a_board_peer_at_one_mbaud() {
    let (mut m, peer) = board();
    release(&mut m);
    let buf = 0x2000_0800;
    let reg = |offset, value| poke(&m, MEM, UART + offset, value);
    reg(0x500, 8); // ENABLE.UARTE
    reg(0x524, 0x1000_0000); // BAUDRATE
    reg(0x56c, 1); // CONFIG.HWFC
    reg(0x534, buf);
    reg(0x538, 4);
    reg(0, 1); // STARTRX
    assert_eq!(peer.write(b"ping"), 4);
    run(&mut m);
    assert_eq!(peek(&m, MEM, buf), u64::from(u32::from_le_bytes(*b"ping")));
    assert_eq!(peek(&m, MEM, UART + 0x110), 1); // ENDRX
    poke(&m, MEM, UART + 0x544, buf);
    poke(&m, MEM, UART + 0x548, 4);
    poke(&m, MEM, UART + 8, 1); // STARTTX
    run(&mut m);
    let mut reply = [0; 4];
    assert_eq!(peer.read(&mut reply), 4);
    assert_eq!(&reply, b"ping");
    assert_eq!(peek(&m, MEM, UART + 0x120), 1); // ENDTX
}
