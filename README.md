# osc-servo-drivers

[![CI](https://github.com/OpenServoCore/osc-servo-drivers/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-servo-drivers/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

osc-servo-drivers holds the chip-independent drivers of the [OpenServoCore](https://github.com/OpenServoCore) smart servo firmware. These are the bus driver, the telemetry lane and the status LED. OpenServoCore is an open smart servo project.

A servo on a shared half-duplex bus has to find each frame in the byte stream and answer within tens of microseconds. It also has to stream rows of telemetry while its control loop runs, and keep its clock in step with the host's clock. It does all of this without a crystal. The drivers here do that work as state machines over small traits. A chip crate such as [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32) implements the traits over its peripherals, so no driver names a chip.

## Highlights

- The servo side of the [OSC protocol](https://github.com/OpenServoCore/osc-protocol): break framing, replies, status chains and telemetry bursts.
- The CPU never moves a received or sent byte. DMA fills the receive ring, sends the replies and feeds the CRC engine.
- A clock discipline that trims the chip's internal oscillator against the host's timing frames.
- `no_std` and no chip code, with a test double for every trait (the `mocks` feature).
- The crate speaks the OSC protocol only. It is not a general UART driver.

## Getting started

A chip crate takes the drivers as a git dependency. osc-servo-drivers is not on crates.io yet:

```toml
[dependencies]
osc-servo-drivers = { git = "https://github.com/OpenServoCore/osc-servo-drivers", branch = "main" }
```

The crate builds on nightly Rust (`rust-toolchain.toml`).

The chip crate implements the six bus traits in `traits::bus`. The traits name what the chip provides:

- a receive ring that DMA fills (`RxRing`)
- a one-shot timer compare (`Deadline`)
- a CRC engine (`CrcEngine`)
- the transmit path (`TxWire`)
- the baud rate (`UsartBaud`)
- break time stamps (`BreakStamps`)

The chip crate bundles them in a type that implements `traits::bus::Providers` and builds a `bus::ServoBus` from that type. Its interrupt handlers call the `ServoBus` ([Concepts](#concepts)). The status LED driver takes a `DigitalOut` pin and a `Monotonic` clock. [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32) is the complete example.

## Feature flags

No feature is on by default.

| Feature | What it turns on |
| --- | --- |
| `mocks` | Mocks and fakes of the driver traits, for tests of code that uses them. |
| `bench` | The hot-path probe counters, in `no_mangle` statics that a debug link reads by symbol. The call sites are the same with and without it. |
| `bench-telcost` | The telemetry step stamps, for a measurement image only. Turns on `bench`. |
| `log` | The log backend of osc-servo-core's `log` module. |
| `defmt` | The defmt backend of osc-servo-core's `log` module. |

## Concepts

**Interrupts drive the bus.** `ServoBus` does nothing on its own. The chip's interrupt handlers call `on_break` when the line held low for a break, `on_deadline` when the timer compare fires, and `on_tx_complete` when a send ends. The transport arms only one compare. All three handlers run at the same interrupt priority, which is below the kernel tick.

**The driver finds frames in the received data.** DMA writes every received byte into a ring, and the driver reads the frame positions from the ring itself. The driver loses no frame when a break wake comes late, or when two breaks cause only one wake.

**Requests go to a dispatcher.** The bus decodes a request and gives it to the dispatcher. The dispatcher is a `Dispatch` from osc-servo-core, and it reads or writes the control table. The bus sends the reply that the dispatcher builds, on the reply timing of the protocol.

**The kernel owns the line during a telemetry burst.** While a burst streams, the kernel tick sends the telemetry rows itself through the `tel` lane. The bus takes the line back after the last frame.

**The main loop polls the slow work.** `ServoBus::poll_clock_trim` returns a new oscillator trim, which the chip applies between frames. `ServoBus::sample_rescue` samples the line for the rescue signal. `led::Led::poll` steps the LED pattern.

## Further reading

- [docs/osc-servo-transport.md](docs/osc-servo-transport.md): the servo's side of the bus in detail. It covers the hardware ledger, one exchange tick by tick, framing by the break, the DMA priority ladder, the clock discipline and the measured turnarounds.
- [docs/driver-pattern.md](docs/driver-pattern.md): the driver pattern that the firmware follows, with the split between drivers, providers and the runtime of the chip crate.
- [osc-protocol](https://github.com/OpenServoCore/osc-protocol): the wire protocol specification.
- [osc-servo-core](https://github.com/OpenServoCore/osc-servo-core): the kernel, and its document on how the kernel tick and the bus share the core.
- [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller): the bus controller at the other end of the bus, which runs on the USB adapter or on a robot's own controller.

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-servo-drivers). CI runs these commands on every pull request:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo build
cargo test
cargo check --features mocks
cargo check --features bench
cargo check --features bench-telcost
```

## License

osc-servo-drivers is licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT) at your option.
