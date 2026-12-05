# osc-servo-drivers

osc-servo-drivers holds the chip-independent drivers of the OpenServoCore servo firmware: the osc-native bus driver (the framer, the reply chain, the transmit engine and the clock discipline that trims the chip's clock against the host), the telemetry lane and the status LED. Each driver works over small traits (the bus line, a digital output, a monotonic clock) that a chip crate such as [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32) implements.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

The crate is `no_std` and builds on nightly Rust (`rust-toolchain.toml`). It is not on crates.io yet:

```toml
[dependencies]
osc-servo-drivers = { git = "https://github.com/OpenServoCore/osc-servo-drivers", branch = "main" }
```

## Features

- `mocks`: mockall mocks of the driver traits, for tests of code that uses them.
- `bench`: the hot-path probe counters, in `no_mangle` statics a debug link reads by symbol. The call sites are the same with and without it.
- `bench-telcost`: the telemetry step stamps, for a measurement image only.
- `log`, `defmt`: the log backends of osc-servo-core.

## Documentation

- [docs/driver-pattern.md](docs/driver-pattern.md): the driver pattern the firmware follows, the split between drivers, providers and the runtime.
- [docs/osc-servo-transport.md](docs/osc-servo-transport.md): the servo's side of the bus: framing by the break, the reply timing, the telemetry burst and the clock discipline.

The wire protocol is specified in [osc-protocol](https://github.com/OpenServoCore/osc-protocol).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
