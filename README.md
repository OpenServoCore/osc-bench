# osc-bench

The bench tools for OpenServoCore: the hardware-in-the-loop test suites that run against a flashed servo through an osc-adapter, and the `tool-*` instruments that drive the adapter's wire instrument.

## Getting started

The unit tests need no hardware:

```sh
cargo test --lib
```

The hardware suites need an osc-adapter and a flashed servo on the bus:

```sh
cargo test --test hardware -- --test-threads=1
cargo test --test usb_session -- --test-threads=1
```

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
