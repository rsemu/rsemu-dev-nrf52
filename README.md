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

Add these dependencies to `Cargo.toml`.

```toml
[dependencies]
rsemu-core = "0.2"
rsemu-dev-nrf52 = { version = "0.2", features = ["dev-nrf52"] }
```

Put this in `src/main.rs` and run `cargo run` to check the registered classes.

```rust
use rsemu_core::machine::Catalog;

fn main() -> rsemu_core::Result<()> {
    let mut catalog = Catalog::new();
    rsemu_dev_nrf52::register(&mut catalog)?;
    assert!(catalog.registry().get("nrf.gpio").is_some());
    Ok(())
}
```

Component features include `dev-nrf52`, `machine-nrf52832`, `machine-nrf52840`.
The default features are `std` and `dev-nrf52`. See [Cargo.toml](Cargo.toml)
for the full feature list. For a `no_std` build with `alloc`, set
`default-features = false` on both dependencies and keep the component features
you need.

The rsemu dependencies declared by this crate are `rsemu-core`, `rsemu-bus`,
`rsemu-cpu-arm`.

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

Clone [rsemu-dev](https://github.com/rsemu/rsemu-dev) and run these commands
from its root.

```sh
./clone-all.sh
cd crates/rsemu-dev-nrf52
cargo test --all-features
```

The script checks out the crates side by side and writes
`crates/.cargo/config.toml`. Run Cargo inside the crate directory to use
the local dependencies. Each checkout has its own Git history.

See [the project guidelines](https://github.com/rsemu/rsemu/blob/master/CLAUDE.md)
for design rules, source provenance and commit conventions.

## License

MIT. See [LICENSE](LICENSE).
