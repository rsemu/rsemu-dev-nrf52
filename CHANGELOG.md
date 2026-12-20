# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

`rsemu-dev-nrf52` was split out of [`rsemu`](https://github.com/rsemu/rsemu) after
rsemu 0.0.29. For the history of this code before 0.1.0, see
[rsemu's changelog](https://github.com/rsemu/rsemu/blob/master/CHANGELOG.md).

## [Unreleased]
## [0.2.7](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.6...v0.2.7) - 2026-12-20

### Fixed

- *(nrf52)* sample an initially low nRESET before the first boot
## [0.2.6](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.5...v0.2.6) - 2026-12-14

### Fixed

- *(dev-nrf52)* recognize GPIO inputs wired low before the first edge
- *(dev-nrf52)* map the Nordic ROM table IDs for errata checks
- *(dev-nrf52)* retain the RNG reset seed across snapshot loads
## [0.2.5](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.4...v0.2.5) - 2026-12-13

### Other

- build sibling crates only for components that need them
- publish releases using crates.io trusted publishing
- point the nRF52832 board to the split radio API
- point source references at the extracted modules
- import split crates directly in nRF52
- align contributor guidance with the split repositories
- show a runnable catalog example and the local checkout layout
## [0.2.4](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.3...v0.2.4) - 2026-12-13

### Added

- *(machine)* register the family version with the catalog
- expose the crate version for snapshot metadata
- *(dev-nrf52)* compose the nrf52832 as a board coprocessor

### Other

- require rsemu-core 0.2.3 for versioned registration
- *(machine)* format the nRF52832 template registration
## [0.2.3](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.2...v0.2.3) - 2026-12-13

### Other

- move to rsemu-cpu-arm 0.4 and rsemu-cpu-x86 0.4
## [0.2.2](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.1...v0.2.2) - 2026-12-12

### Other

- move to rsemu-cpu-arm 0.3 and rsemu-cpu-x86 0.3
## [0.2.1](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.2.0...v0.2.1) - 2026-12-12

### Other

- move the nRF52 board and radio tests from rsemu
- point the usage snippet at the 0.2 series
## [0.2.0](https://github.com/rsemu/rsemu-dev-nrf52/compare/v0.1.0...v0.2.0) - 2026-12-11

### Other

- start the 0.2 series with rsemu-core 0.2
- ask for every rsemu crate at 0.2
## [0.1.0](https://github.com/rsemu/rsemu-dev-nrf52/releases/tag/v0.1.0) - 2026-12-09

### Added

- First release as a crate of its own, split out of [rsemu](https://github.com/rsemu/rsemu) (`docs/split/design.md`, Phase B). The code's history is rsemu's: see its changelog.
