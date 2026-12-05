# Changelog

## 0.1.0 - unreleased

The first release.

- `bus::ServoBus`, the osc-native bus driver, over the traits in `traits::bus`. It has the framer, the reply chain, the transmit engine and the clock discipline.
- `tel`, the telemetry burst lane, and `led`, the status LED driver.
- The `DigitalOut` and `Monotonic` traits, and test doubles of every trait behind the `mocks` feature.
- The features `mocks`, `bench`, `bench-telcost`, `log` and `defmt`.
- The driver pattern and servo transport documents, in the `docs` folder.
