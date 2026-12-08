# osc-bench

[![CI](https://github.com/OpenServoCore/osc-bench/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-bench/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

osc-bench holds the hardware tests and the wire measurement tools for [OpenServoCore](https://github.com/OpenServoCore) servo firmware. They run through the osc-adapter. The osc-adapter is the USB adapter that drives the servo bus.

A simulation of the servo firmware checks its logic and the order of its frames at every bus rate, but it cannot see interrupt latency, real turnaround times or clock drift. osc-bench runs on a bench rig against a real servo. The adapter captures the time of every edge on the servo bus, its own transmissions included. The tests decode those edges and check what happened on the wire.

## Highlights

- Hardware tests of every bus instruction, discovery, rescue, clock trim and the zero-gap hot loop, at all four bus rates (0.5 to 3 Mbit/s). The hot loop is held writes, COMMIT and a group read, back to back.
- A budget test that reads the firmware's timing probes through a debug probe and checks each one against the firmware's own budget table.
- `tool-*` programs that measure turnaround, flood the bus, and record every byte on the wire with its timing.
- Four `tool-*` programs that use the osc-client calls in place of the wire instrument. `tool-smoke` pings and lists the fleet. `tool-provision` runs the first-boot steps of a fleet one at a time. `tool-cycle-soak` checks the echo of every cyclic step. `tool-mute` measures how long each servo stays silent after a bus rate change.
- The burst tests fail on a single stale read-back or missed reply, with no retries and no tolerance.
- osc-bench needs a bench rig. [osc-bus](https://github.com/OpenServoCore/osc-bus) is the tool to operate servos.

## Getting started

The unit tests need no hardware. The repository builds with nightly Rust:

```sh
cargo +nightly test --lib
```

The hardware suites need a bench rig:

- An osc-adapter on a USB port: a WCH-LinkE with the [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) firmware in its default build.
- One servo on the adapter's bus: an [OSC Dev V006](https://github.com/OpenServoCore/osc-dev-v006) board with the servo image flashed as its README describes, at id 1 and 1 Mbit/s (the rate the servo boots at).

```sh
cargo +nightly test --test hardware -- --test-threads=1      # the servo on the wire
cargo +nightly test --test usb_session -- --test-threads=1   # the adapter's USB sessions
cargo +nightly run --release --bin tool-ping -- --id 1 --count 100
```

## Concepts

**Settings come from the environment.** `BENCH_ID` and `BENCH_BAUD` select another servo id or bus rate for the suites. `BENCH_BURST_CYCLES` changes the number of hot loop cycles per bus rate, for a longer soak. The wire measurement `tool-*` programs take `--id` and `--baud`. The osc-client tools take the servo ids as arguments. The `--help` of each tool lists its arguments.

**One adapter, one test at a time.** Every test claims the same adapter, so the tests run one after the other. A suite with no rig attached fails at its first test. The tests that change the id or the bus rate put it back before they end. The `hardware` suite also runs FACTORY, which erases the saved calibration and constants of the servo: the servo needs identifying again after a run.

**Ignored tests need more of the rig.** The tests marked `#[ignore]` run only with `--ignored`. The `budgets` test needs the bench image of the servo (`scripts/build-image.sh --bench` in [osc-servo-firmware](https://github.com/OpenServoCore/osc-servo-firmware)), `BENCH_ELF` set to its ELF file, and [wlink](https://github.com/ch32-rs/wlink) on the `PATH`. It also needs a second WCH-LinkE as the debug probe on the programming header of the servo board. The `budgets` test drives the motor. Some `usb_session` tests need the adapter at high speed, or its `instrument` feature, and a servo at `BENCH_ID`.

**The suites check the wire.** They check the decoded edge capture. They do not read counters inside the chip. Only `budgets` reads the chip, through the debug probe and between its windows.

**Goal writes do not move a servo.** The `hardware` suite, `tool-burst`, `tool-fleet` and `tool-cycle-soak` turn torque off before they write a goal position, keep each goal inside the travel limits of the servo, and put the goal back at the end. Two tests drive the motor: the drive check gives one short open-loop pulse, and `budgets` runs the control loops.

## Further reading

- [Testing a change](https://openservocore.dev/tests.html) in the OpenServoCore book: where the bench sits among the test levels and what a hardware run leaves on the servo.
- [Testing](https://github.com/OpenServoCore/osc-integration/blob/main/docs/testing.md): the three levels of tests (unit, simulation and bench) and the details of each hardware test.
- [The OSC adapter protocol specification](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md): the instrument requests behind the edge capture and the raw transmissions.
- [The OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md): the frames, the timing rules and the management plane that the tests check.
- [OSC Dev V006](https://github.com/OpenServoCore/osc-dev-v006): the board, its servo image and the build script for the bench images.

## Contributing

There is no separate contributing guide. CI runs these checks on every pull request, with nightly Rust:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo test --lib
```

CI runs only the unit tests. A change to a hardware test or a `tool-*` program is checked only on a bench rig.

## License

osc-bench is licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT) at your option.
