# rsemu-dev-nrf52

[![CI](https://github.com/rsemu/rsemu-dev-nrf52/actions/workflows/ci.yml/badge.svg)](https://github.com/rsemu/rsemu-dev-nrf52/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/rsemu-dev-nrf52.svg)](https://crates.io/crates/rsemu-dev-nrf52)
[![docs.rs](https://img.shields.io/docsrs/rsemu-dev-nrf52)](https://docs.rs/rsemu-dev-nrf52)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Nordic nRF52 peripherals and boards for the rsemu emulator.

Part of [rsemu](https://github.com/rsemu/rsemu), a multiplatform emulator in
pure Rust built bottom-up on a generic framework. rsemu is split into one
crate per family (CPU cores, device families, buses, host frontends), each in
its own repository under [github.com/rsemu](https://github.com/rsemu), so a
program can depend on exactly the parts it runs. `rsemu` itself is the CLI and
browser frontend over all of them.

## Using it

```toml
[dependencies]
rsemu-core = { version = "0.2", features = ["std"] }
rsemu-dev-nrf52 = { version = "0.2", features = ["std"] }
```

A device family is used through `rsemu_core::machine::Catalog`:

```rust,ignore
let mut catalog = rsemu_core::machine::Catalog::new();
rsemu_dev_nrf52::register(&mut catalog)?;
```

Every component is a Cargo feature, with the same name as in `rsemu`. This
crate's own: `dev-nrf52`, `machine-nrf52832`, `machine-nrf52840`. A feature that names a component of another rsemu
crate turns that crate on with it. `std` is a default feature;
`--no-default-features` is the `no_std + alloc` build.

Depends on: `rsemu-core`, `rsemu-bus`, `rsemu-cpu-arm`.

## Using an nRF52832 as a second chip

The `machine-nrf52832` feature also registers the `nrf52832-chip.machine`
template. A board can wire a main MCU to its reset pad and GPIO pins.

```text
include "nrf52832-chip.machine"

machine "board" {
  # Declare the main chip here.
  instance ble = nrf52832(firmware = "ble-fw", link = "ble-uart", spi0 = "ble-spi")
  wire main.gpioe.p6 -> ble.power.nreset { pull = "up" }
  wire main.gpioe.p7 -> ble.gpio.in0_4
  wire ble.gpio.p0_5 -> main.gpioe.in8
}
```

Provide a flash image in the `ble-fw` media slot. Driving nRESET low resets
the nRF52832 peripherals and holds its CPU until release. Configure the main
UART with `link = "ble-uart", side = "a"` to meet UARTE0 on side `"b"`.
UARTE models hardware flow control as back pressure on the link queue.
SPIM0 drives chip select 0 on the named SPI bus and exchanges one byte per
eight clock periods so a slave can service DMA between bytes.

## Developing

The rsemu crates are developed side by side, without a Cargo workspace. Clone
[rsemu-dev](https://github.com/rsemu/rsemu-dev) and run its `clone-all.sh` and
`gen-patch.py`: they check out every crate next to each other and write a
`.cargo/config.toml` in the parent directory whose `[patch.crates-io]` points
each `rsemu-*` dependency at its local checkout.

Design rules, provenance rules and commit conventions are rsemu's:
[CLAUDE.md](https://github.com/rsemu/rsemu/blob/master/CLAUDE.md).

## License

MIT. See [LICENSE](LICENSE).
